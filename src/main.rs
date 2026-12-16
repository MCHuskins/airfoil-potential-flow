#![windows_subsystem = "windows"]
//! The app window. All the flow maths is in solver.rs.
mod field;
mod platform;

use airfoil_flow::{airfoil::Airfoil, equations, solver::*};
use eframe::egui::*;
use egui_plot::{Corner, Legend, Line, Plot, PlotPoints, Points};
use field::{Field, FieldKey, build_field, speed_colour};
use std::path::{Path, PathBuf};
use std::sync::{Arc, mpsc};

const SOURCE: Color32 = Color32::from_rgb(0xf4, 0x72, 0x30);
const SINK: Color32 = Color32::from_rgb(0x25, 0x7d, 0xe0);
const VORTEX: Color32 = Color32::from_rgb(0x00, 0x8a, 0x17);
const PSI: Color32 = Color32::from_rgb(0x2b, 0x3a, 0x4a);
const PHI: Color32 = Color32::from_rgb(0x8a, 0x6f, 0xe8);
const BODY: Color32 = Color32::from_rgb(0xd0, 0x1c, 0x6a);
const INK: Color32 = Color32::from_rgb(0x19, 0x19, 0x19);

#[derive(Clone, Copy, PartialEq)]
enum Tab {
    Flow,
    Surface,
    Lift,
    Study,
    Equations,
}

#[derive(Clone)]
struct StudyRow {
    n: usize,
    rms: f64,
    max_s: f64,
    cond: f64,
    cl: Vec<f64>,
}

enum Job {
    Optimized(Setup),
    Study(Vec<StudyRow>),
}

/// A picture waiting to be taken.
struct Shot {
    tab: Tab,
    alpha: f64,
    path: PathBuf,
    /// Include the controls, not just the page.
    whole: bool,
}

struct App {
    foil: Airfoil,
    setup: Setup,
    alpha: f64,
    v: f64,
    sys: System,
    cond: f64,
    sol: Option<Solution>,
    solved: Option<(Setup, f64)>,
    id: u64,
    tab: Tab,
    tilt_foil: bool,
    show_psi: bool,
    show_phi: bool,
    show_speed: bool,
    show_elements: bool,
    show_body: bool,
    show_points: bool,
    gap: f64,
    centre: [f64; 2],
    /// Width of the view in chords.
    span: f64,
    field: Option<(FieldKey, Field)>,
    study: Vec<StudyRow>,
    study_optimize: bool,
    job: Option<mpsc::Receiver<Job>>,
    /// A browser page has one thread, so slow work waits until the spinner has been drawn.
    #[cfg(target_arch = "wasm32")]
    waiting: Option<(u32, Box<dyn FnOnce() -> Job>)>,
    picked: Option<platform::Picked>,
    /// On a narrow screen the controls and the page take turns.
    narrow: bool,
    show_controls: bool,
    cfd: String,
    exp: String,
    message: String,
    eq_cache: Option<((u64, u64, bool), String)>,
    main_rect: Rect,
    shots: Vec<Shot>,
    shot_wait: u32,
    quit_after_shots: bool,
}

impl App {
    fn new(cc: &eframe::CreationContext) -> Self {
        cc.egui_ctx.set_theme(Theme::Light);
        let foil = Airfoil::parse("NACA 4412", include_str!("../assets/naca4412.txt")).expect("built-in airfoil");
        let setup = Setup::default();
        let sys = System::new(&foil, setup);
        let mut app = App {
            cond: sys.condition(),
            sys,
            foil,
            setup,
            alpha: 0.0,
            v: 43.82204,
            sol: None,
            solved: None,
            id: 0,
            tab: Tab::Flow,
            tilt_foil: true,
            show_psi: true,
            show_phi: false,
            show_speed: true,
            show_elements: true,
            show_body: true,
            show_points: false,
            gap: 0.05,
            centre: [0.5, 0.0],
            span: 2.0,
            field: None,
            study: vec![],
            study_optimize: false,
            job: None,
            #[cfg(target_arch = "wasm32")]
            waiting: None,
            picked: None,
            narrow: false,
            show_controls: false,
            cfd: String::new(),
            exp: String::new(),
            message: String::new(),
            eq_cache: None,
            main_rect: Rect::NOTHING,
            shots: vec![],
            shot_wait: 0,
            quit_after_shots: false,
        };
        // airfoil_flow.exe --pictures <folder>  saves every page and closes.
        let args: Vec<String> = std::env::args().collect();
        if let Some(i) = args.iter().position(|a| a == "--pictures") {
            let dir = PathBuf::from(args.get(i + 1).cloned().unwrap_or(".".into()));
            app.show_phi = args.iter().any(|a| a == "--phi");
            app.queue_angles(&dir);
            for (tab, n) in [(Tab::Surface, "surface"), (Tab::Lift, "lift"), (Tab::Study, "element_count"), (Tab::Equations, "equations")] {
                app.shots.push(Shot { tab, alpha: 9.7, path: dir.join(format!("{n}.png")), whole: false });
            }
            app.shots.push(Shot { tab: Tab::Flow, alpha: 0.0, path: dir.join("window.png"), whole: true });
            app.study = study(&app.foil, app.setup, false);
            app.quit_after_shots = true;
        }
        // A file dropped on the .exe is opened.
        if let Some(p) = args.get(1).filter(|a| !a.starts_with("--")) {
            app.import(Path::new(p));
        }
        app
    }

    fn queue_angles(&mut self, dir: &Path) {
        for a in ANGLES {
            self.shots.push(Shot { tab: Tab::Flow, alpha: a, path: dir.join(format!("flow_{a}deg.png")), whole: false });
        }
    }

    fn refresh(&mut self) {
        if self.solved == Some((self.setup, self.alpha)) {
            return;
        }
        if self.solved.map(|s| s.0) != Some(self.setup) {
            self.sys = System::new(&self.foil, self.setup);
            self.cond = self.sys.condition();
        }
        self.sol = self.sys.solve(self.alpha);
        self.solved = Some((self.setup, self.alpha));
        self.id += 1;
    }

    fn import(&mut self, path: &Path) {
        let name = path.file_name().map_or("airfoil".into(), |s| s.to_string_lossy().to_string());
        let text = std::fs::read_to_string(path).map(|t| (name, t)).map_err(|e| e.to_string());
        self.import_text(text);
    }

    fn import_text(&mut self, file: Result<(String, String), String>) {
        let parsed = file.and_then(|(file, text)| {
            let name = Path::new(&file).file_stem().map_or(file.clone(), |s| s.to_string_lossy().to_string());
            Airfoil::parse(&name, &text).map_err(|e| format!("{name}: {e}"))
        });
        match parsed {
            Ok(f) => {
                self.message = if (f.chord_in_file - 1.0).abs() > 1e-6 {
                    format!("Imported {}. Its chord was {:.4}, scaled to 1.", f.name, f.chord_in_file)
                } else {
                    format!("Imported {}.", f.name)
                };
                self.foil = f;
                self.solved = None;
                self.field = None;
                self.study.clear();
            }
            Err(e) => self.message = format!("Could not import {e}"),
        }
    }

    fn save_text(&mut self, name: &str, text: &str) {
        if let Some(m) = platform::save(name, text.as_bytes()) {
            self.message = m;
        }
    }

    /// Runs a slow calculation without freezing the window.
    #[cfg(not(target_arch = "wasm32"))]
    fn start(&mut self, ctx: &Context, f: impl FnOnce() -> Job + Send + 'static) {
        let (tx, rx) = mpsc::channel();
        let ctx = ctx.clone();
        std::thread::spawn(move || {
            let _ = tx.send(f());
            ctx.request_repaint();
        });
        self.job = Some(rx);
    }

    #[cfg(target_arch = "wasm32")]
    fn start(&mut self, ctx: &Context, f: impl FnOnce() -> Job + 'static) {
        // The sender is dropped here; `poll` replaces the receiver once the work is done.
        self.job = Some(mpsc::channel().1);
        self.waiting = Some((3, Box::new(f)));
        ctx.request_repaint();
    }

    fn poll(&mut self, _ctx: &Context) {
        if let Some(Ok(f)) = self.picked.as_ref().map(|r| r.try_recv()) {
            self.picked = None;
            self.import_text(f);
        }
        #[cfg(target_arch = "wasm32")]
        if let Some((frames, f)) = self.waiting.take() {
            _ctx.request_repaint();
            if frames > 0 {
                self.waiting = Some((frames - 1, f));
                return;
            }
            let (tx, rx) = mpsc::channel();
            let _ = tx.send(f());
            self.job = Some(rx);
        }
        match self.job.as_ref().map(|r| r.try_recv()) {
            Some(Ok(Job::Optimized(s))) => {
                let before = score(&self.foil, self.setup);
                // Keep anything else that was changed while the search ran.
                self.setup = Setup { x_first: s.x_first, x_last: s.x_last, x_split: s.x_split, ..self.setup };
                let after = score(&self.foil, self.setup);
                self.message = format!("Average error over 0, 9.7, 15 and 18°: {:.2}% before, {:.2}% after.", 100. * before, 100. * after);
                self.job = None;
            }
            Some(Ok(Job::Study(r))) => {
                self.study = r;
                self.job = None;
            }
            Some(Err(mpsc::TryRecvError::Disconnected)) => {
                self.message = "The calculation stopped unexpectedly.".into();
                self.job = None;
            }
            _ => {}
        }
    }

    fn controls(&mut self, ui: &mut Ui) {
        ui.add_space(6.0);
        ui.horizontal(|ui| {
            if ui.button("Import airfoil…").clicked() {
                self.picked = platform::pick_text(ui.ctx());
            }
            ui.add(Label::new(RichText::new(&self.foil.name).strong()).truncate());
        });
        ui.separator();

        ui.strong("Angle of attack");
        ui.horizontal(|ui| {
            for a in ANGLES {
                if ui.selectable_label(self.alpha == a, format!("{a}°")).clicked() {
                    self.alpha = a;
                }
            }
        });
        ui.add(Slider::new(&mut self.alpha, -15.0..=25.0).suffix("°").step_by(0.1));
        ui.horizontal(|ui| {
            ui.label("Freestream speed V");
            ui.add(DragValue::new(&mut self.v).range(0.01..=1000.0).speed(0.1).suffix(" m/s"));
        });
        ui.separator();

        ui.strong("Number of elements");
        let names = if self.setup.fix_signs { ["Sources (front)", "Sinks (rear)"] } else { ["Front (mostly sources)", "Rear (mostly sinks)"] };
        ui.add(Slider::new(&mut self.setup.sources, 1..=60).text(names[0]));
        ui.add(Slider::new(&mut self.setup.sinks, 1..=120).text(names[1]));
        ui.add(Slider::new(&mut self.setup.vortices, 1..=80).text("Vortices"));
        ui.checkbox(&mut self.setup.fix_signs, "Exact counts: front = sources, rear = sinks").on_hover_text(
            "Off: each strength can take either sign, which fits the foil better.\n\
             On: front elements are never sinks and rear elements are never sources. The error is larger at \
             high angles, and elements that would need the other sign get zero strength.",
        );
        if let Some(s) = &self.sol {
            let c = s.counts();
            ui.label(format!("Solved as {} sources, {} sinks, {} vortices", c.0, c.1, c.2));
            let off = s.elements.iter().filter(|e| e.s == 0.0).count();
            if off > 0 {
                ui.label(format!("{off} elements have zero strength"));
            }
        }
        ui.collapsing("Element positions", |ui| {
            ui.add(Slider::new(&mut self.setup.x_first, 0.001..=0.04).logarithmic(true).text("First source x/c"));
            ui.add(Slider::new(&mut self.setup.x_split, 0.1..=0.6).text("Sources end x/c"));
            ui.add(Slider::new(&mut self.setup.x_last, 0.92..=0.9998).text("Last sink x/c"));
            ui.add(Slider::new(&mut self.setup.lambda, 1e-8..=0.1).logarithmic(true).text("Smoothing").custom_formatter(|v, _| format!("{v:.0e}")))
                .on_hover_text("Larger values keep the strengths small, at the cost of accuracy.");
        });
        ui.horizontal(|ui| {
            if ui
                .add_enabled(self.job.is_none(), Button::new("Optimize positions"))
                .on_hover_text("Searches for the element positions with the lowest average error over 0, 9.7, 15 and 18°.")
                .clicked()
            {
                let (f, s) = (self.foil.clone(), self.setup);
                self.start(ui.ctx(), move || Job::Optimized(optimize_positions(&f, s).0));
            }
            if ui.button("Reset").clicked() {
                self.setup = Setup::default();
            }
            if self.job.is_some() {
                ui.spinner();
            }
        });
        ui.separator();

        ui.strong("Results");
        if let Some(s) = &self.sol {
            Grid::new("results").num_columns(2).spacing([10.0, 4.0]).show(ui, |ui| {
                let mut r = |a: &str, b: String, tip: &str| {
                    ui.label(a).on_hover_text(tip);
                    ui.label(RichText::new(b).monospace()).on_hover_text(tip);
                    ui.end_row();
                };
                r("Lift coefficient Cl", format!("{:.4}", s.cl), "Kutta-Joukowski: Cl = -2Γ/(V c)");
                r("Circulation Γ", format!("{:.3} m²/s", s.circulation() * self.v), "Counter-clockwise is positive, so lift needs a negative value.");
                r("Surface leak, average", format!("{:.2}% of V", 100. * s.rms_vn), "RMS velocity normal to the surface, at points not used in the fit. A perfect body gives 0.");
                r("Surface leak, worst", format!("{:.1}% of V", 100. * s.max_vn), "Largest velocity normal to the surface.");
                r("ψ spread on surface", format!("{:.1e} V c", s.psi_spread), "Standard deviation of ψ around the outline. A perfect streamline gives 0.");
                r("Net source strength", format!("{:.0e} V c", s.net_source), "Must be 0 for a closed body.");
                let inside = s.elements.iter().filter(|e| self.foil.contains([e.z.re, e.z.im])).count();
                r("Elements inside the foil", format!("{inside} of {}", s.elements.len()), "Every element must be inside the airfoil outline.");
                r("Kutta angle at tail", format!("{:.4}°", s.kutta_deg.abs()), "Angle between the flow and the trailing edge direction.");
                r("Condition number", format!("{:.1e}", self.cond), "How sensitive the strengths are. Very large means too many elements.");
            });
        } else {
            ui.colored_label(BODY, "No solution for this setup. Change the number of elements.");
        }
        if !self.message.is_empty() {
            ui.separator();
            ui.label(&self.message);
        }
    }

    fn flow_page(&mut self, ui: &mut Ui) {
        ui.horizontal_wrapped(|ui| {
            ui.checkbox(&mut self.show_psi, "Streamlines ψ");
            ui.checkbox(&mut self.show_phi, "Potential lines φ");
            ui.checkbox(&mut self.show_speed, "Speed");
            ui.checkbox(&mut self.show_elements, "Elements");
            ui.checkbox(&mut self.show_body, "Model's body shape")
                .on_hover_text("The streamline that forms the body in the model. Compare it with the black outline from the file.");
            ui.checkbox(&mut self.show_points, "File points");
        });
        ui.horizontal_wrapped(|ui| {
            ui.selectable_value(&mut self.tilt_foil, true, "Tilt foil");
            ui.selectable_value(&mut self.tilt_foil, false, "Tilt flow");
            ui.separator();
            if ui.button("Whole foil").clicked() {
                self.centre = [0.5, 0.0];
                self.span = 2.0;
            }
            if ui.button("Nose").clicked() {
                self.look_at(0.03, 0.15);
            }
            if ui.button("Tail").clicked() {
                self.look_at(0.97, 0.15);
            }
            if !self.narrow {
                ui.separator();
                ui.add(Slider::new(&mut self.gap, 0.01..=0.2).text("line spacing (V c)"));
            }
        });
        let (rect, resp) = ui.allocate_exact_size(ui.available_size(), Sense::click_and_drag());
        let Some(sol) = self.sol.clone() else { return };
        let per_px = self.span / rect.width() as f64;
        if resp.dragged() {
            self.centre[0] -= resp.drag_delta().x as f64 * per_px;
            self.centre[1] += resp.drag_delta().y as f64 * per_px;
        }
        if let Some(p) = resp.hover_pos() {
            let z = ui.input(|i| i.zoom_delta() as f64 * (i.smooth_scroll_delta().y as f64 * 0.003).exp());
            if z != 1.0 {
                let d = [(p.x - rect.center().x) as f64 * per_px, -(p.y - rect.center().y) as f64 * per_px];
                let new = (self.span / z).clamp(0.02, 12.0);
                let f = 1.0 - new / self.span;
                self.centre = [self.centre[0] + d[0] * f, self.centre[1] + d[1] * f];
                self.span = new;
            }
        }
        let (c, k) = (self.centre, rect.width() as f64 / self.span);
        let rot = C::from_polar(1.0, if self.tilt_foil { -sol.alpha } else { 0.0 });
        let to_screen = move |z: C| {
            let w = z * rot;
            pos2(rect.center().x + ((w.re - c[0]) * k) as f32, rect.center().y - ((w.im - c[1]) * k) as f32)
        };
        let to_foil = move |p: Pos2| {
            C::new(c[0] + (p.x - rect.center().x) as f64 / k, c[1] - (p.y - rect.center().y) as f64 / k) * rot.conj()
        };

        let key = FieldKey {
            id: self.id,
            rect,
            centre: c,
            scale: k,
            tilt: self.tilt_foil,
            psi: self.show_psi,
            phi: self.show_phi,
            speed: self.show_speed,
            gap: self.gap,
            // In a browser, draw a coarser picture while dragging so it keeps up.
            cell: if cfg!(target_arch = "wasm32") && ui.input(|i| i.pointer.any_down()) { 7.0 } else { 3.0 },
        };
        if self.field.as_ref().map(|f| f.0) != Some(key) {
            self.field = Some((key, build_field(ui.ctx(), &self.foil, &sol, key, &to_foil)));
        }
        let field = &self.field.as_ref().unwrap().1;
        let p = ui.painter_at(rect);
        p.rect_filled(rect, 0.0, Color32::WHITE);
        if let Some(t) = &field.speed {
            p.image(t.id(), rect, Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0)), Color32::WHITE);
        }
        for s in &field.phi {
            p.line_segment(*s, Stroke::new(1.0, PHI));
        }
        for s in &field.psi {
            p.line_segment(*s, Stroke::new(1.2, PSI));
        }
        for (at, dir) in &field.arrows {
            let n = vec2(-dir.y, dir.x);
            let tri = vec![*at + *dir * 6.0, *at - *dir * 4.0 + n * 4.0, *at - *dir * 4.0 - n * 4.0];
            p.add(Shape::convex_polygon(tri, PSI, Stroke::NONE));
        }

        // Airfoil from the file, filled as a strip between the two surfaces.
        let mut mesh = Mesh::default();
        let (n, fill) = (160, Color32::from_rgb(0xec, 0xec, 0xe8));
        let xs: Vec<f64> = (0..=n).map(|i| 0.5 * (1.0 - (std::f64::consts::PI * i as f64 / n as f64).cos())).collect();
        for (i, &x) in xs.iter().enumerate() {
            mesh.colored_vertex(to_screen(C::new(x, self.foil.upper(x))), fill);
            mesh.colored_vertex(to_screen(C::new(x, self.foil.lower(x))), fill);
            if i > 0 {
                let j = 2 * i as u32;
                mesh.add_triangle(j - 2, j - 1, j);
                mesh.add_triangle(j - 1, j, j + 1);
            }
        }
        p.add(mesh);
        let mut outline: Vec<Pos2> = xs.iter().rev().map(|&x| to_screen(C::new(x, self.foil.upper(x)))).collect();
        outline.extend(xs.iter().skip(1).map(|&x| to_screen(C::new(x, self.foil.lower(x)))));
        p.add(Shape::closed_line(outline, Stroke::new(2.0, INK)));
        if self.show_body {
            for s in &field.body {
                p.line_segment(*s, Stroke::new(1.8, BODY));
            }
        }
        if self.show_points {
            for q in &self.foil.points {
                p.circle_filled(to_screen(C::new(q[0], q[1])), 2.2, INK);
            }
        }
        if self.show_elements {
            draw_elements(&p, &sol, &to_screen);
        }
        axes(&p, rect, c, k);
        self.legend(&p, rect);
        let title = format!("{}, α = {:.1}°, Cl = {:.3}", self.foil.name, self.alpha, sol.cl);
        label(&p, rect.left_top() + vec2(12.0, 10.0), Align2::LEFT_TOP, &title, 15.0);
        if let Some(q) = resp.hover_pos().filter(|_| self.shots.is_empty()) {
            let z = to_foil(q);
            let t = if self.foil.contains([z.re, z.im]) {
                "inside the foil".into()
            } else {
                let (w, s) = (sol.velocity(z) * rot.conj(), z * rot);
                format!(
                    "x {:.3}  y {:.3} m    u {:.2}  v {:.2} m/s    Cp {:.3}    φ {:.3}  ψ {:.3} m²/s",
                    s.re,
                    s.im,
                    w.re * self.v,
                    -w.im * self.v,
                    1.0 - w.norm_sqr(),
                    sol.phi(z) * self.v,
                    sol.psi(z) * self.v
                )
            };
            label(&p, rect.right_top() + vec2(-12.0, 10.0), Align2::RIGHT_TOP, &t, 13.0);
        }
    }

    fn look_at(&mut self, x: f64, span: f64) {
        let turn = if self.tilt_foil { -self.alpha.to_radians() } else { 0.0 };
        let z = C::new(x, self.foil.camber(x)) * C::from_polar(1.0, turn);
        self.centre = [z.re, z.im];
        self.span = span;
    }

    fn legend(&self, p: &Painter, rect: Rect) {
        let mut items: Vec<(&str, Color32, u8)> = vec![("Airfoil from file", INK, 0)];
        if self.show_body {
            items.push(("Model's body shape", BODY, 0));
        }
        if self.show_psi {
            items.push(("Streamline, ψ constant", PSI, 0));
        }
        if self.show_phi {
            items.push(("Potential line, φ constant", PHI, 0));
        }
        if self.show_elements {
            items.extend([("Source", SOURCE, 1), ("Sink", SINK, 1), ("Vortex", VORTEX, 2)]);
        }
        let size = vec2(190.0, 10.0 + 18.0 * items.len() as f32 + if self.show_speed { 34.0 } else { 0.0 });
        let r = Rect::from_min_size(rect.right_bottom() - size - vec2(12.0, 30.0), size);
        p.rect(r, 4.0, Color32::from_white_alpha(235), Stroke::new(1.0, Color32::LIGHT_GRAY), StrokeKind::Inside);
        for (i, (t, c, kind)) in items.iter().enumerate() {
            let at = pos2(r.left() + 18.0, r.top() + 14.0 + 18.0 * i as f32);
            match kind {
                0 => drop(p.line_segment([at - vec2(10.0, 0.0), at + vec2(10.0, 0.0)], Stroke::new(2.0, *c))),
                1 => drop(p.circle_filled(at, 5.0, *c)),
                _ => drop(p.circle_stroke(at, 5.0, Stroke::new(1.8, *c))),
            }
            p.text(at + vec2(18.0, 0.0), Align2::LEFT_CENTER, t, FontId::proportional(12.0), INK);
        }
        if self.show_speed {
            let (x0, y, w) = (r.left() + 10.0, r.bottom() - 30.0, size.x - 20.0);
            for i in 0..60 {
                let bar = Rect::from_min_size(pos2(x0 + w * i as f32 / 60.0, y), vec2(w / 60.0 + 0.5, 9.0));
                p.rect_filled(bar, 0.0, speed_colour((i as f64 + 0.5) / 30.0));
            }
            for (t, a, al) in [("0", 0.0, Align2::LEFT_TOP), ("speed / V = 1", 0.5, Align2::CENTER_TOP), ("2+", 1.0, Align2::RIGHT_TOP)] {
                p.text(pos2(x0 + w * a, y + 11.0), al, t, FontId::proportional(11.0), INK);
            }
        }
    }

    fn surface_page(&mut self, ui: &mut Ui) {
        let Some(sol) = self.sol.clone() else { return };
        let series = |upper: bool, f: &dyn Fn(&SurfacePoint) -> f64| -> PlotPoints<'static> {
            sol.surface.iter().filter(|q| q.upper == upper).map(|q| [q.x, f(q)]).collect()
        };
        ui.horizontal(|ui| {
            ui.strong(format!("Pressure coefficient at α = {:.1}° (suction upward)", self.alpha));
            if ui.button("Save as CSV…").clicked() {
                let mut t = String::from("x/c,surface,normal velocity / V,Cp\n");
                for q in &sol.surface {
                    t += &format!("{:.6},{},{:.6},{:.6}\n", q.x, if q.upper { "upper" } else { "lower" }, q.vn, q.cp);
                }
                self.save_text(&format!("surface_{}deg.csv", self.alpha), &t);
            }
        });
        let h = (ui.available_height() - 40.0) / 2.0;
        Plot::new("cp").show_crosshair(self.shots.is_empty()).height(h).invert_y(true).legend(Legend::default()).x_axis_label("x/c").y_axis_label("Cp").show(ui, |p| {
            p.line(Line::new("Upper surface", series(true, &|q| q.cp)).color(SINK).width(2.0).allow_band(false));
            p.line(Line::new("Lower surface", series(false, &|q| q.cp)).color(SOURCE).width(2.0).allow_band(false));
        });
        ui.strong("Flow leaking through the surface, % of V (a perfect body gives 0)");
        Plot::new("vn").show_crosshair(self.shots.is_empty()).height(h).legend(Legend::default()).x_axis_label("x/c").y_axis_label("normal velocity, %").show(ui, |p| {
            p.line(Line::new("Upper surface", series(true, &|q| 100. * q.vn)).color(SINK).width(2.0).allow_band(false));
            p.line(Line::new("Lower surface", series(false, &|q| 100. * q.vn)).color(SOURCE).width(2.0).allow_band(false));
        });
    }

    fn lift_page(&mut self, ui: &mut Ui) {
        let model: Vec<[f64; 2]> = ANGLES.iter().filter_map(|&a| self.sys.solve(a).map(|s| [a, s.cl])).collect();
        let (cfd, exp) = (parse_pairs(&self.cfd), parse_pairs(&self.exp));
        let panel = if self.narrow { Panel::bottom("lift_data_low").default_size(240.0) } else { Panel::right("lift_data").default_size(230.0) };
        panel.show(ui, |ui| ScrollArea::vertical().id_salt("lift_scroll").show(ui, |ui| {
            ui.strong("Potential flow");
            Grid::new("cl").striped(true).spacing([24.0, 3.0]).show(ui, |ui| {
                ui.label("α");
                ui.label("Cl");
                ui.end_row();
                for q in &model {
                    ui.monospace(format!("{}°", q[0]));
                    ui.monospace(format!("{:.4}", q[1]));
                    ui.end_row();
                }
            });
            for (t, s) in [("CFD", &mut self.cfd), ("NACA 824 experiment", &mut self.exp)] {
                ui.add_space(8.0);
                ui.strong(t);
                ui.label("One point per line: angle, Cl");
                ScrollArea::vertical().id_salt(t).max_height(130.0).show(ui, |ui| {
                    ui.add(TextEdit::multiline(s).desired_rows(5).hint_text("type or paste here"));
                });
            }
            ui.add_space(8.0);
            if ui.button("Save as CSV…").clicked() {
                let mut t = String::from("data,alpha (deg),Cl\n");
                for (n, d) in [("potential flow", &model), ("CFD", &cfd), ("experiment", &exp)] {
                    for q in d {
                        t += &format!("{n},{},{:.5}\n", q[0], q[1]);
                    }
                }
                self.save_text("lift.csv", &t);
            }
        }));
        ui.strong("Lift coefficient vs angle of attack");
        Plot::new("lift").show_crosshair(self.shots.is_empty())
            .legend(Legend::default().position(Corner::LeftTop))
            .x_axis_label("angle of attack α (degrees)")
            .y_axis_label("Cl")
            .include_y(0.0)
            .show(ui, |p| {
                for (n, d, c) in [("Potential flow", model, SINK), ("CFD", cfd, SOURCE), ("Experiment (NACA 824)", exp, VORTEX)] {
                    if !d.is_empty() {
                        p.line(Line::new(n, d.clone()).color(c).width(2.0).allow_band(false));
                        p.points(Points::new(n, d).color(c).radius(5.0));
                    }
                }
            });
    }

    fn study_page(&mut self, ui: &mut Ui) {
        ui.label("Does adding elements always help? This solves the flow with more and more elements, in the same proportion as your sliders.");
        ui.horizontal(|ui| {
            if ui.add_enabled(self.job.is_none(), Button::new("Run")).clicked() {
                let (f, s, o) = (self.foil.clone(), self.setup, self.study_optimize);
                self.start(ui.ctx(), move || Job::Study(study(&f, s, o)));
            }
            ui.checkbox(&mut self.study_optimize, if cfg!(target_arch = "wasm32") { "Optimize positions at each count (the page pauses for 10 s or more)" } else { "Optimize positions at each count (slower)" });
            if self.job.is_some() {
                ui.spinner();
            }
            if !self.study.is_empty() && ui.button("Save as CSV…").clicked() {
                let mut t = String::from("elements,average error over 4 angles (% of V),largest strength / (V c),condition number,Cl 0,Cl 9.7,Cl 15,Cl 18\n");
                for r in &self.study {
                    let cl: Vec<String> = r.cl.iter().map(|c| format!("{c:.4}")).collect();
                    t += &format!("{},{:.4},{:.5},{:.3e},{}\n", r.n, 100. * r.rms, r.max_s, r.cond, cl.join(","));
                }
                self.save_text("element_count.csv", &t);
            }
        });
        if self.study.is_empty() {
            return;
        }
        let h = ((ui.available_height() - 330.0) / 2.0).max(120.0);
        type Pick = fn(&StudyRow) -> f64;
        let plots: [(&str, Pick); 2] = [("Average flow leaking through the surface, % of V", |r| 100. * r.rms), ("Largest element strength ÷ (V c)", |r| r.max_s)];
        for (title, f) in plots {
            ui.strong(title);
            let d: Vec<[f64; 2]> = self.study.iter().map(|r| [r.n as f64, f(r)]).collect();
            Plot::new(title).show_crosshair(self.shots.is_empty()).height(h).x_axis_label("total number of elements").include_y(0.0).show(ui, |p| {
                p.line(Line::new(title, d.clone()).color(SINK).width(2.0).allow_band(false));
                p.points(Points::new(title, d).color(SINK).radius(4.0));
            });
        }
        ScrollArea::vertical().show(ui, |ui| {
            Grid::new("study").striped(true).spacing([22.0, 3.0]).show(ui, |ui| {
                for t in ["Elements", "Leak", "Largest strength", "Condition number", "Cl 0°", "Cl 9.7°", "Cl 15°", "Cl 18°"] {
                    ui.strong(t);
                }
                ui.end_row();
                for r in &self.study {
                    for t in [r.n.to_string(), format!("{:.2}%", 100. * r.rms), format!("{:.3}", r.max_s), format!("{:.1e}", r.cond)] {
                        ui.monospace(t);
                    }
                    for c in &r.cl {
                        ui.monospace(format!("{c:.3}"));
                    }
                    ui.end_row();
                }
            });
        });
    }

    fn equations_page(&mut self, ui: &mut Ui) {
        let Some(sol) = self.sol.clone() else { return };
        let key = (self.id, self.v.to_bits(), self.tilt_foil);
        if self.eq_cache.as_ref().map(|c| c.0) != Some(key) {
            self.eq_cache = Some((key, equations::text(&sol, self.v, self.tilt_foil, &self.foil.name)));
        }
        let text = self.eq_cache.as_ref().unwrap().1.clone();
        ui.horizontal(|ui| {
            if ui.button("Copy all").clicked() {
                ui.ctx().copy_text(text.clone());
                self.message = "Equations copied.".into();
            }
            if ui.button("Save as text…").clicked() {
                self.save_text(&format!("equations_{}deg.txt", self.alpha), &text);
            }
            if ui.button("Save elements as CSV…").clicked() {
                let mut t = String::from("type,x (m),y (m),strength (m^2/s)\n");
                for e in &sol.elements {
                    let z = equations::position(&sol, e.z, self.tilt_foil);
                    let kind = if e.vortex { "vortex" } else if e.s >= 0.0 { "source" } else { "sink" };
                    t += &format!("{kind},{:.7},{:.7},{:.7}\n", z.re, z.im, e.s * self.v);
                }
                self.save_text(&format!("elements_{}deg.csv", self.alpha), &t);
            }
            ui.separator();
            ui.label("Coordinates:");
            ui.selectable_value(&mut self.tilt_foil, true, "x along the flow");
            ui.selectable_value(&mut self.tilt_foil, false, "x along the chord");
        });
        ScrollArea::both().auto_shrink(false).show(ui, |ui| {
            ui.add(TextEdit::multiline(&mut text.as_str()).font(TextStyle::Monospace).desired_width(f32::INFINITY));
        });
    }

    /// Takes the queued pictures one at a time, after the page has had time to redraw.
    fn run_shots(&mut self, ctx: &Context) {
        if self.shots.is_empty() {
            if self.quit_after_shots {
                ctx.send_viewport_cmd(ViewportCommand::Close);
            }
            return;
        }
        (self.tab, self.alpha) = (self.shots[0].tab, self.shots[0].alpha);
        self.shot_wait += 1;
        if self.shot_wait == 4 {
            let area = if self.shots[0].whole { ctx.content_rect() } else { self.main_rect.expand(6.0) };
            let (rect, ppp, path) = (area, ctx.pixels_per_point(), self.shots[0].path.clone());
            let save = move |img: Arc<ColorImage>| {
                let [w, h] = img.resolution();
                let px = |v: f32, max: usize| ((v * ppp).max(0.0) as usize).min(max);
                let (x0, y0, x1, y1) = (px(rect.left(), w), px(rect.top(), h), px(rect.right(), w), px(rect.bottom(), h));
                let out = image::RgbImage::from_fn((x1 - x0) as u32, (y1 - y0) as u32, |x, y| {
                    let c = img.pixels()[(y0 + y as usize) * w + x0 + x as usize];
                    image::Rgb([c.r(), c.g(), c.b()])
                });
                #[cfg(not(target_arch = "wasm32"))]
                if let Err(e) = out.save(&path) {
                    rfd::MessageDialog::new().set_title("Could not save picture").set_description(e.to_string()).show();
                }
                #[cfg(target_arch = "wasm32")]
                {
                    let mut png = std::io::Cursor::new(Vec::new());
                    if out.write_to(&mut png, image::ImageFormat::Png).is_ok() {
                        platform::save(&path.to_string_lossy(), png.get_ref());
                    }
                }
            };
            ctx.send_viewport_cmd(ViewportCommand::Screenshot(ScreenshotCallback::new(save)));
        } else if self.shot_wait >= 8 {
            self.shot_wait = 0;
            let s = self.shots.remove(0);
            self.message = if cfg!(target_arch = "wasm32") {
                format!("Downloaded {}", s.path.display())
            } else if s.path.exists() { format!("Saved {}", s.path.display()) } else { format!("Could not save {}", s.path.display()) };
        }
        ctx.request_repaint();
    }
}

fn draw_elements(p: &Painter, sol: &Solution, to_screen: &dyn Fn(C) -> Pos2) {
    let big = |v: bool| sol.elements.iter().filter(|e| e.vortex == v).map(|e| e.s.abs()).fold(1e-12, f64::max);
    let (bs, bv) = (big(false), big(true));
    for e in &sol.elements {
        let r = 2.5 + 6.5 * (e.s.abs() / if e.vortex { bv } else { bs }).sqrt() as f32;
        let at = to_screen(e.z);
        if e.vortex {
            p.circle_stroke(at, r, Stroke::new(1.8, VORTEX));
        } else if e.s == 0.0 {
            p.circle_stroke(at, 2.5, Stroke::new(1.0, Color32::GRAY));
        } else {
            p.circle(at, r, if e.s > 0.0 { SOURCE } else { SINK }, Stroke::new(1.0, Color32::WHITE));
            if r > 5.0 {
                let w = Stroke::new(1.5, Color32::WHITE);
                p.line_segment([at - vec2(r * 0.5, 0.0), at + vec2(r * 0.5, 0.0)], w);
                if e.s > 0.0 {
                    p.line_segment([at - vec2(0.0, r * 0.5), at + vec2(0.0, r * 0.5)], w);
                }
            }
        }
    }
}

fn axes(p: &Painter, rect: Rect, c: [f64; 2], k: f64) {
    let raw = 90.0 / k;
    let mag = 10f64.powf(raw.log10().floor());
    let step = [1.0, 2.0, 5.0, 10.0].iter().map(|m| m * mag).find(|s| *s >= raw).unwrap_or(raw);
    let dec = (-(step * 1.0001).log10().floor()).max(0.0) as usize;
    let half = [rect.width() as f64 / 2.0 / k, rect.height() as f64 / 2.0 / k];
    let tick = Stroke::new(1.0, Color32::DARK_GRAY);
    for axis in 0..2 {
        let first = ((c[axis] - half[axis]) / step).ceil() as i64;
        let last = ((c[axis] + half[axis]) / step).floor() as i64;
        for i in first..=last {
            let v = i as f64 * step;
            let t = format!("{v:.dec$}");
            if axis == 0 {
                let x = rect.center().x + ((v - c[0]) * k) as f32;
                if x > rect.left() + 50.0 && x < rect.right() - 30.0 {
                    p.line_segment([pos2(x, rect.bottom()), pos2(x, rect.bottom() - 6.0)], tick);
                    label(p, pos2(x, rect.bottom() - 8.0), Align2::CENTER_BOTTOM, &t, 11.0);
                }
            } else {
                let y = rect.center().y - ((v - c[1]) * k) as f32;
                if y > rect.top() + 45.0 && y < rect.bottom() - 40.0 {
                    p.line_segment([pos2(rect.left(), y), pos2(rect.left() + 6.0, y)], tick);
                    label(p, pos2(rect.left() + 8.0, y), Align2::LEFT_CENTER, &t, 11.0);
                }
            }
        }
    }
    p.rect_stroke(rect, 0.0, Stroke::new(1.0, Color32::GRAY), StrokeKind::Inside);
}

/// Reads "angle, Cl" lines. Other lines, such as a header, are skipped.
fn parse_pairs(t: &str) -> Vec<[f64; 2]> {
    let mut d: Vec<[f64; 2]> = t
        .lines()
        .filter_map(|l| {
            let v: Vec<f64> = l
                .split(|c: char| c == ',' || c.is_whitespace())
                .map(|q| q.trim_end_matches('°'))
                .filter(|q| !q.is_empty())
                .map(|q| q.parse().ok())
                .collect::<Option<_>>()?;
            (v.len() >= 2).then(|| [v[0], v[1]])
        })
        .collect();
    d.sort_by(|a, b| a[0].total_cmp(&b[0]));
    d
}

fn study(f: &Airfoil, s: Setup, optimize: bool) -> Vec<StudyRow> {
    let total = (s.sources + s.sinks + s.vortices) as f64;
    [5, 10, 15, 20, 30, 45, 60, 90, 120, 160, 200]
        .iter()
        .map(|&n| {
            let q = |c: usize| ((c as f64 * n as f64 / total).round() as usize).max(1);
            let mut t = Setup { sources: q(s.sources), sinks: q(s.sinks), vortices: q(s.vortices), ..s };
            if optimize {
                t = optimize_positions(f, t).0;
            }
            let sys = System::new(f, t);
            let r: Vec<Solution> = ANGLES.iter().filter_map(|&a| sys.solve(a)).collect();
            StudyRow {
                n: t.sources + t.sinks + t.vortices,
                rms: r.iter().map(|q| q.rms_vn).sum::<f64>() / r.len().max(1) as f64,
                max_s: r.iter().flat_map(|q| q.elements.iter().map(|e| e.s.abs())).fold(0.0, f64::max),
                cond: sys.condition(),
                cl: r.iter().map(|q| q.cl).collect(),
            }
        })
        .collect()
}

fn label(p: &Painter, at: Pos2, al: Align2, t: &str, size: f32) {
    let g = p.layout_no_wrap(t.into(), FontId::proportional(size), INK);
    let r = al.anchor_size(at, g.size());
    p.rect_filled(r.expand(2.0), 2.0, Color32::from_white_alpha(225));
    p.galley(r.min, g, INK);
}

impl App {
    fn tabs(&mut self, ui: &mut Ui) {
        if self.narrow {
            ui.toggle_value(&mut self.show_controls, RichText::new("Controls").size(15.0));
            ui.separator();
        }
        for (t, n) in [(Tab::Flow, "Flow"), (Tab::Surface, "Surface"), (Tab::Lift, "Lift"), (Tab::Study, "Element count"), (Tab::Equations, "Equations")] {
            if ui.selectable_value(&mut self.tab, t, RichText::new(n).size(15.0)).clicked() {
                self.show_controls = false;
            }
        }
    }

    fn save_buttons(&mut self, ui: &mut Ui) {
        if ui.button("Save flow at all 4 angles…").clicked() {
            #[cfg(not(target_arch = "wasm32"))]
            if let Some(d) = rfd::FileDialog::new().pick_folder() {
                self.queue_angles(&d);
            }
            #[cfg(target_arch = "wasm32")]
            self.queue_angles(Path::new(""));
        }
        if ui.button("Save picture…").clicked() {
            #[cfg(not(target_arch = "wasm32"))]
            let path = rfd::FileDialog::new().set_file_name("picture.png").add_filter("PNG", &["png"]).save_file();
            #[cfg(target_arch = "wasm32")]
            let path = Some(PathBuf::from("picture.png"));
            if let Some(path) = path {
                self.shots.push(Shot { tab: self.tab, alpha: self.alpha, path, whole: false });
            }
        }
    }
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut Ui, _frame: &mut eframe::Frame) {
        self.poll(&ui.ctx().clone());
        self.narrow = ui.ctx().content_rect().width() < 800.0;
        if !self.narrow {
            Panel::left("controls").exact_size(330.0).resizable(false).show(ui, |ui| {
                ScrollArea::vertical().show(ui, |ui| self.controls(ui));
            });
        }
        self.refresh();
        Panel::top("tabs").show(ui, |ui| {
            if self.narrow {
                ui.horizontal_wrapped(|ui| {
                    self.tabs(ui);
                    if !self.show_controls {
                        self.save_buttons(ui);
                    }
                });
            } else {
                ui.horizontal(|ui| {
                    self.tabs(ui);
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| self.save_buttons(ui));
                });
            }
        });
        CentralPanel::default().show(ui, |ui| {
            if self.narrow && self.show_controls {
                ScrollArea::vertical().show(ui, |ui| self.controls(ui));
                return;
            }
            self.main_rect = ui.max_rect();
            match self.tab {
                Tab::Flow => self.flow_page(ui),
                Tab::Surface => self.surface_page(ui),
                Tab::Lift => self.lift_page(ui),
                Tab::Study => self.study_page(ui),
                Tab::Equations => self.equations_page(ui),
            }
        });
        let ctx = ui.ctx().clone();
        self.run_shots(&ctx);
    }
}

#[cfg(not(target_arch = "wasm32"))]
fn main() -> eframe::Result {
    let viewport = ViewportBuilder::default()
        .with_title("Airfoil potential flow")
        .with_inner_size([1400.0, 860.0])
        .with_min_inner_size([900.0, 600.0]);
    let options = eframe::NativeOptions { viewport, ..Default::default() };
    eframe::run_native("Airfoil potential flow", options, Box::new(|cc| Ok(Box::new(App::new(cc)))))
}

#[cfg(target_arch = "wasm32")]
fn main() {
    use wasm_bindgen::JsCast;
    let canvas = web_sys::window()
        .and_then(|w| w.document())
        .and_then(|d| d.get_element_by_id("app"))
        .and_then(|e| e.dyn_into::<web_sys::HtmlCanvasElement>().ok())
        .expect("the page needs a canvas with id app");
    wasm_bindgen_futures::spawn_local(async {
        eframe::WebRunner::new()
            .start(canvas, eframe::WebOptions::default(), Box::new(|cc| Ok(Box::new(App::new(cc)))))
            .await
            .expect("could not start the app");
    });
}

#[cfg(test)]
#[test]
fn pasted_table() {
    assert_eq!(parse_pairs("angle\tCl\tCd\n9.7°\t1.4453\t0.0187\n0 0.4493\n\n"), [[0.0, 0.4493], [9.7, 1.4453]]);
}
