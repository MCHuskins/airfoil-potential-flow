//! Evaluates the flow on a grid over the view and traces lines of constant psi and phi.
use airfoil_flow::airfoil::Airfoil;
use airfoil_flow::solver::{C, Solution};
use eframe::egui::*;

/// Everything the drawn field depends on. If it has not changed, the old picture is reused.
#[derive(Clone, Copy, PartialEq)]
pub struct FieldKey {
    pub id: u64,
    pub rect: Rect,
    pub centre: [f64; 2],
    pub scale: f64,
    pub tilt: bool,
    pub psi: bool,
    pub phi: bool,
    pub speed: bool,
    pub gap: f64,
    /// Grid spacing in points.
    pub cell: f32,
}

#[derive(Default)]
pub struct Field {
    pub psi: Vec<[Pos2; 2]>,
    pub body: Vec<[Pos2; 2]>,
    pub phi: Vec<[Pos2; 2]>,
    pub arrows: Vec<(Pos2, Vec2)>,
    pub speed: Option<TextureHandle>,
}

/// Blue = slower than the freestream, white = equal, orange = faster.
pub fn speed_colour(s: f64) -> Color32 {
    let t = (s.min(2.0) - 1.0) as f32;
    let end = if t < 0.0 { [0x84, 0xb9, 0xf3] } else { [0xfb, 0xb0, 0x84] };
    let m = |e: u8| (255.0 + (e as f32 - 255.0) * t.abs()) as u8;
    Color32::from_rgb(m(end[0]), m(end[1]), m(end[2]))
}

struct Samples {
    w: usize,
    h: usize,
    rect: Rect,
    /// psi relative to the body, phi, speed
    v: Vec<[f64; 3]>,
}

impl Samples {
    fn at(&self, i: usize, j: usize) -> Pos2 {
        pos2(
            self.rect.left() + self.rect.width() * i as f32 / (self.w - 1) as f32,
            self.rect.top() + self.rect.height() * j as f32 / (self.h - 1) as f32,
        )
    }

    /// Marching squares. `gap` is the spacing between levels, or None for the zero level only.
    /// Cells where the value changes by more than `jump` are skipped.
    fn trace(&self, which: usize, gap: Option<f64>, jump: f64) -> Vec<[Pos2; 2]> {
        let mut out = vec![];
        for j in 0..self.h - 1 {
            for i in 0..self.w - 1 {
                let q = [(i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1)];
                let v = q.map(|(a, b)| self.v[b * self.w + a][which]);
                if v.iter().any(|q| !q.is_finite()) {
                    continue;
                }
                let (lo, hi) = (v.iter().copied().fold(f64::MAX, f64::min), v.iter().copied().fold(f64::MIN, f64::max));
                if hi - lo > jump {
                    continue;
                }
                let g = gap.unwrap_or(1.0);
                let levels = if gap.is_some() { (lo / g).ceil() as i64..=(hi / g).floor() as i64 } else { 0..=0 };
                for l in levels.take(30) {
                    let l = l as f64 * g;
                    let mut x: Vec<Pos2> = Vec::with_capacity(4);
                    for a in 0..4 {
                        let b = (a + 1) % 4;
                        if (v[a] < l) != (v[b] < l) {
                            let t = ((l - v[a]) / (v[b] - v[a])) as f32;
                            x.push(self.at(q[a].0, q[a].1).lerp(self.at(q[b].0, q[b].1), t));
                        }
                    }
                    out.extend(x.chunks_exact(2).map(|s| [s[0], s[1]]));
                }
            }
        }
        out
    }
}

pub fn build_field(ctx: &Context, foil: &Airfoil, sol: &Solution, key: FieldKey, to_foil: &(dyn Fn(Pos2) -> C + Sync)) -> Field {
    let rect = key.rect;
    let (w, h) = ((rect.width() / key.cell) as usize + 2, (rect.height() / key.cell) as usize + 2);
    let mut v = vec![[0f64; 3]; w * h];
    let grid = Samples { w, h, rect, v: vec![] };
    let fill = |first_row: usize, part: &mut [[f64; 3]]| {
        for (n, g) in part.iter_mut().enumerate() {
            let z = to_foil(grid.at(n % w, first_row + n / w));
            *g = [
                sol.psi(z) - sol.psi_body,
                if key.phi { sol.phi(z) } else { 0.0 },
                if key.speed { sol.velocity(z).norm() } else { 0.0 },
            ];
        }
    };
    if cfg!(target_arch = "wasm32") {
        fill(0, &mut v); // a browser page has one thread
    } else {
        let rows = h.div_ceil(std::thread::available_parallelism().map_or(4, |n| n.get()));
        std::thread::scope(|s| {
            for (c, part) in v.chunks_mut(w * rows).enumerate() {
                let fill = &fill;
                s.spawn(move || fill(c * rows, part));
            }
        });
    }
    let grid = Samples { v, ..grid };
    let mut f = Field { body: grid.trace(0, None, f64::MAX), ..Default::default() };
    // Deep inside the foil the zero line only marks where the angles jump, so drop it there.
    f.body.retain(|s| {
        let z = to_foil(s[0]);
        if !foil.contains([z.re, z.im]) {
            return true;
        }
        let (lo, hi) = (foil.lower(z.re), foil.upper(z.re));
        ((z.im - lo) / (hi - lo) - 0.5).abs() > 0.25
    });
    if key.psi {
        f.psi = grid.trace(0, Some(key.gap), f64::MAX);
    }
    if key.phi {
        // phi jumps by the circulation across the wake line; skip the cells that contain the jump.
        f.phi = grid.trace(1, Some(key.gap), (0.5 * sol.circulation().abs()).max(0.05));
    }
    for col in [0.1, 0.36, 0.63, 0.9] {
        let x = rect.left() + rect.width() * col;
        for s in &f.psi {
            if (s[0].x < x) != (s[1].x < x) {
                let z = to_foil(s[0]);
                // Turn the velocity by the same rotation as the view.
                let right = to_foil(s[0] + vec2(1.0, 0.0)) - z;
                let v = sol.velocity(z) * right;
                f.arrows.push((s[0], vec2(v.re as f32, v.im as f32).normalized()));
            }
        }
    }
    if key.speed {
        let px = grid.v.iter().map(|g| if g[2].is_finite() { speed_colour(g[2]) } else { Color32::WHITE }).collect();
        f.speed = Some(ctx.load_texture("speed", ColorImage::new([w, h], px), TextureOptions::LINEAR));
    }
    f
}
