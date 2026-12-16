//! Least-squares placement of sources, sinks and vortices inside an airfoil.
//!
//! Strengths are found per unit freestream speed and unit chord. The flow is tangent to the
//! surface as closely as possible (least squares on V.n), subject to two exact conditions:
//!   1. sum of all source and sink strengths = 0 (closed body)
//!   2. Kutta: the velocity at the trailing edge points along the trailing edge direction
use crate::airfoil::Airfoil;
use nalgebra::{Complex, DMatrix, DVector};
use std::f64::consts::{PI, TAU};

pub type C = Complex<f64>;

#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Setup {
    pub sources: usize,
    pub sinks: usize,
    pub vortices: usize,
    /// x/c of the first source, of the last sink, and where sources hand over to sinks.
    pub x_first: f64,
    pub x_last: f64,
    pub x_split: f64,
    /// Smoothing weight (Tikhonov). Keeps strengths from growing without bound.
    pub lambda: f64,
    /// Keep every front element a source and every rear element a sink.
    pub fix_signs: bool,
}

impl Default for Setup {
    fn default() -> Self {
        Setup { sources: 10, sinks: 20, vortices: 15, x_first: 0.005, x_last: 0.9993, x_split: 0.28,
                lambda: 1e-4, fix_signs: false }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Element {
    pub vortex: bool,
    pub z: C,
    /// Source strength m (negative for a sink) or circulation (counter-clockwise positive).
    pub s: f64,
}

#[derive(Clone)]
pub struct Solution {
    pub alpha: f64,
    pub elements: Vec<Element>,
    pub te: C,
    /// Stream function on the streamline that splits at the nose and forms the body.
    pub psi_body: f64,
    /// Front stagnation point, where the velocity is zero.
    pub stagnation: Option<C>,
    pub cl: f64,
    pub rms_vn: f64,
    pub max_vn: f64,
    pub psi_spread: f64,
    pub net_source: f64,
    /// Angle between the velocity and the trailing edge direction, degrees.
    pub kutta_deg: f64,
    /// Slowest surface point on the front part of the foil.
    test_start: Option<C>,
    /// Values at surface points that were not used in the fit.
    pub surface: Vec<SurfacePoint>,
}

#[derive(Clone, Copy)]
pub struct SurfacePoint {
    pub x: f64,
    pub upper: bool,
    /// Velocity normal to the surface, divided by the freestream speed.
    pub vn: f64,
    pub cp: f64,
}

/// Everything that depends on the geometry only, so changing the angle is instant.
pub struct System {
    setup: Setup,
    pos: Vec<(bool, C)>,
    ata: DMatrix<f64>,
    atb: [DVector<f64>; 2],
    con: DMatrix<f64>,
    con_b: [DVector<f64>; 2],
    test: Vec<([f64; 2], [f64; 2])>,
    te: C,
    te_dir: [f64; 2],
    a: DMatrix<f64>,
}

/// Unit-strength complex velocity u - iv at z of an element at q.
fn unit_w(vortex: bool, z: C, q: C) -> C {
    let w = (z - q).inv() / TAU;
    if vortex { C::new(w.im, -w.re) } else { w }
}

fn along(w: C, n: [f64; 2]) -> f64 { w.re * n[0] - w.im * n[1] }

/// Cosine-clustered x positions between a and b, using the spacing of the whole chord.
fn cluster(a: f64, b: f64, n: usize, start: f64, end: f64) -> Vec<f64> {
    let t = |x: f64| (1.0 - 2.0 * x).acos();
    (0..n)
        .map(|i| {
            let f = if n == 1 { 0.5 * (start + end) } else { start + (end - start) * i as f64 / (n - 1) as f64 };
            0.5 * (1.0 - (t(a) + (t(b) - t(a)) * f).cos())
        })
        .collect()
}

impl System {
    pub fn new(foil: &Airfoil, setup: Setup) -> Self {
        let (ns, nk, nv) = (setup.sources, setup.sinks, setup.vortices);
        let mut x: Vec<(bool, f64)> = Vec::new();
        x.extend(cluster(setup.x_first, setup.x_split, ns, 0.0, (ns as f64 - 1.0) / (ns as f64 - 0.5)).iter().map(|&q| (false, q)));
        x.extend(cluster(setup.x_split, setup.x_last, nk, 0.5 / (nk as f64 - 0.5), 1.0).iter().map(|&q| (false, q)));
        if nv == 1 {
            x.push((true, 0.25));
        } else {
            x.extend(cluster(2.0 * setup.x_first, setup.x_last - 0.01, nv, 0.0, 1.0).iter().map(|&q| (true, q)));
        }
        let pos: Vec<(bool, C)> = x.iter().map(|&(v, q)| (v, C::new(q, foil.camber(q)))).collect();
        let n = pos.len();
        let fit = foil.sample(100.max(n), 0.5);
        let k = 1.0 / (fit.len() as f64).sqrt();
        let a = DMatrix::from_fn(fit.len(), n, |i, j| {
            k * along(unit_w(pos[j].0, C::new(fit[i].0[0], fit[i].0[1]), pos[j].1), fit[i].1)
        });
        // The freestream (cos a, sin a) is split in two, so any angle is a combination.
        let atb = [0, 1].map(|d| a.transpose() * DVector::from_fn(fit.len(), |i, _| -k * fit[i].1[d]));
        let mut ata = a.transpose() * &a;
        for j in 0..n {
            ata[(j, j)] += setup.lambda * setup.lambda;
        }
        let te = foil.trailing_edge();
        let te = C::new(te[0], te[1]);
        let te_dir = foil.te_direction();
        let tn = [-te_dir[1], te_dir[0]];
        let con = DMatrix::from_fn(2, n, |i, j| match i {
            0 => if pos[j].0 { 0.0 } else { 1.0 },
            _ => along(unit_w(pos[j].0, te, pos[j].1), tn),
        });
        let con_b = [0, 1].map(|d| DVector::from_vec(vec![0.0, -tn[d]]));
        System { setup, pos, ata, atb, con, con_b, test: foil.sample(233, 0.37), te, te_dir, a }
    }

    /// Ratio of largest to smallest singular value of the fitted matrix.
    pub fn condition(&self) -> f64 {
        let s = self.a.clone().svd(false, false).singular_values;
        s.max() / s.min()
    }

    /// Solves the constrained least squares for the elements in `on`. Returns strengths and
    /// multipliers of the two conditions.
    fn kkt(&self, on: &[usize], b: &DVector<f64>, cb: &DVector<f64>) -> Option<(DVector<f64>, DVector<f64>)> {
        let n = on.len();
        let mut m = DMatrix::zeros(n + 2, n + 2);
        let mut r = DVector::zeros(n + 2);
        for (i, &p) in on.iter().enumerate() {
            for (j, &q) in on.iter().enumerate() {
                m[(i, j)] = self.ata[(p, q)];
            }
            for c in 0..2 {
                m[(i, n + c)] = self.con[(c, p)];
                m[(n + c, i)] = self.con[(c, p)];
            }
            r[i] = b[p];
        }
        if on.iter().all(|&p| self.pos[p].0) {
            m[(n, n)] = 1.0; // no sources left, so the zero-net-source condition is already met
        }
        r[n] = cb[0];
        r[n + 1] = cb[1];
        let x = m.lu().solve(&r)?;
        if x.iter().any(|q| !q.is_finite()) {
            return None;
        }
        let mut s = DVector::zeros(self.pos.len());
        for (i, &p) in on.iter().enumerate() {
            s[p] = x[i];
        }
        Some((s, DVector::from_vec(vec![x[n], x[n + 1]])))
    }

    pub fn solve(&self, alpha_deg: f64) -> Option<Solution> {
        let al = alpha_deg.to_radians();
        let (ca, sa) = (al.cos(), al.sin());
        let b = &self.atb[0] * ca + &self.atb[1] * sa;
        let cb = &self.con_b[0] * ca + &self.con_b[1] * sa;
        let n = self.pos.len();
        let ns = self.setup.sources;
        let np = ns + self.setup.sinks;
        let mut on: Vec<usize> = (0..n).collect();
        let (mut s, mut mu) = self.kkt(&on, &b, &cb)?;
        if self.setup.fix_signs {
            // Active set: switch off the worst wrong-signed element, switch one back on when
            // that would lower the error. Keeps the best solution that respects the signs.
            let sign = |j: usize| if j < ns { 1.0 } else { -1.0 };
            let cost = |s: &DVector<f64>| 0.5 * (s.transpose() * &self.ata * s)[0] - b.dot(s);
            let mut best: Option<(f64, DVector<f64>)> = None;
            for _ in 0..12 * n {
                let worst = on.iter().copied().filter(|&j| j < np && sign(j) * s[j] < 0.0)
                    .min_by(|&p, &q| (sign(p) * s[p]).total_cmp(&(sign(q) * s[q])));
                if let Some(j) = worst {
                    on.retain(|&q| q != j);
                } else {
                    let c = cost(&s);
                    if best.as_ref().is_some_and(|q| c >= q.0 - 1e-14) {
                        break;
                    }
                    best = Some((c, s.clone()));
                    let g = &self.ata * &s - &b + self.con.transpose() * &mu;
                    let back = (0..np).filter(|j| !on.contains(j) && sign(*j) * g[*j] < -1e-10)
                        .min_by(|&p, &q| (sign(p) * g[p]).total_cmp(&(sign(q) * g[q])));
                    match back {
                        Some(j) => on.push(j),
                        None => break,
                    }
                }
                (s, mu) = self.kkt(&on, &b, &cb)?;
            }
            s = best?.1;
        }
        let elements: Vec<Element> =
            self.pos.iter().zip(s.iter()).map(|(p, &s)| Element { vortex: p.0, z: p.1, s }).collect();
        let mut sol = Solution {
            alpha: al, elements, te: self.te, psi_body: 0.0, stagnation: None, cl: 0.0, rms_vn: 0.0, max_vn: 0.0,
            psi_spread: 0.0, net_source: 0.0, kutta_deg: 0.0, test_start: None, surface: vec![],
        };
        sol.net_source = sol.elements.iter().filter(|e| !e.vortex).map(|e| e.s).sum();
        sol.cl = -2.0 * sol.circulation();
        let m = self.test.len();
        let mut slow = f64::MAX;
        let mut psi = Vec::with_capacity(m);
        for (i, (p, nrm)) in self.test.iter().enumerate() {
            let z = C::new(p[0], p[1]);
            let w = sol.velocity(z);
            let vn = along(w, *nrm);
            sol.rms_vn += vn * vn / m as f64;
            sol.max_vn = sol.max_vn.max(vn.abs());
            psi.push(sol.psi(z));
            if p[0] < 0.4 && w.norm() < slow {
                slow = w.norm();
                sol.test_start = Some(z);
            }
            sol.surface.push(SurfacePoint { x: p[0], upper: i >= m / 2, vn, cp: 1.0 - w.norm_sqr() });
        }
        sol.rms_vn = sol.rms_vn.sqrt();
        let mean = psi.iter().sum::<f64>() / m as f64;
        sol.psi_spread = (psi.iter().map(|q| (q - mean).powi(2)).sum::<f64>() / m as f64).sqrt();
        sol.stagnation = sol.find_stagnation();
        sol.psi_body = sol.stagnation.map_or(mean, |z| sol.psi(z));
        let w = sol.velocity(self.te);
        sol.kutta_deg = along(w, [-self.te_dir[1], self.te_dir[0]]).atan2(along(w, self.te_dir)).to_degrees();
        Some(sol)
    }
}

impl Solution {
    pub fn circulation(&self) -> f64 { self.elements.iter().filter(|e| e.vortex).map(|e| e.s).sum() }

    /// Number of elements that came out as sources, sinks and vortices.
    pub fn counts(&self) -> (usize, usize, usize) {
        let c = |f: &dyn Fn(&Element) -> bool| self.elements.iter().filter(|e| f(e)).count();
        (c(&|e| !e.vortex && e.s > 0.0), c(&|e| !e.vortex && e.s < 0.0), c(&|e| e.vortex))
    }

    /// Newton's method from the slowest surface point on the front part of the foil.
    fn find_stagnation(&self) -> Option<C> {
        let p = self.test_start?;
        let mut z = p;
        for _ in 0..50 {
            let h = C::new(1e-7, 0.0);
            let w = self.velocity(z);
            let d = (self.velocity(z + h) - self.velocity(z - h)) / (h * 2.0);
            let step = w / d;
            z -= step;
            if !(z - p).norm().is_finite() || (z - p).norm() > 0.03 {
                return None;
            }
            if step.norm() < 1e-12 {
                return Some(z);
            }
        }
        None
    }

    /// u - iv, divided by the freestream speed.
    pub fn velocity(&self, z: C) -> C {
        let mut w = C::new(self.alpha.cos(), -self.alpha.sin());
        for e in &self.elements {
            w += unit_w(e.vortex, z, e.z) * e.s;
        }
        w
    }

    /// Sum of strength * angle / 2 pi over the sources (or vortices), which are in order from nose
    /// to tail. Each step uses the angle between two neighbours, so the places where the angle
    /// jumps lie on the line joining the elements, hidden inside the foil. The last neighbour is
    /// the trailing edge. Returns the total strength too.
    fn angles(&self, z: C, vortex: bool) -> (f64, f64) {
        let (mut total, mut sum) = (0.0, 0.0);
        let mut last: Option<C> = None;
        for e in self.elements.iter().filter(|e| e.vortex == vortex) {
            let d = z - e.z;
            if let Some(p) = last {
                let r = p * d.conj();
                sum += total * r.im.atan2(r.re);
            }
            total += e.s;
            last = Some(d);
        }
        if let Some(p) = last {
            let r = p * (z - self.te).conj();
            sum += total * r.im.atan2(r.re);
        }
        (sum / TAU, total)
    }

    /// Stream function, continuous everywhere outside the foil.
    pub fn psi(&self, z: C) -> f64 {
        let mut q = z.im * self.alpha.cos() - z.re * self.alpha.sin();
        for e in self.elements.iter().filter(|e| e.vortex) {
            q -= e.s / (2.0 * TAU) * (z - e.z).norm_sqr().ln();
        }
        q + self.angles(z, false).0
    }

    /// Velocity potential. With circulation phi has to jump somewhere; the jump is placed on
    /// the line leaving the trailing edge in the freestream direction.
    pub fn phi(&self, z: C) -> f64 {
        let mut q = z.re * self.alpha.cos() + z.im * self.alpha.sin();
        for e in self.elements.iter().filter(|e| !e.vortex) {
            q += e.s / (2.0 * TAU) * (z - e.z).norm_sqr().ln();
        }
        let (sum, total) = self.angles(z, true);
        let r = (self.te - z) * C::new(self.alpha.cos(), -self.alpha.sin());
        q + sum + total / TAU * (r.im.atan2(r.re) + PI)
    }
}

/// Mean RMS error over the four assignment angles.
pub fn score(foil: &Airfoil, setup: Setup) -> f64 {
    let sys = System::new(foil, setup);
    ANGLES.iter().map(|&a| sys.solve(a).map_or(1e9, |s| s.rms_vn)).sum::<f64>() / 4.0
}

pub const ANGLES: [f64; 4] = [0.0, 9.7, 15.0, 18.0];

/// Pattern search over the element positions (first source, last sink, hand-over point).
pub fn optimize_positions(foil: &Airfoil, start: Setup) -> (Setup, f64) {
    let mut best = (start, score(foil, start));
    let mut step = [0.4, 0.5, 0.06];
    for _ in 0..40 {
        let mut improved = false;
        for k in 0..3 {
            for dir in [1.0, -1.0] {
                let mut s = best.0;
                match k {
                    0 => s.x_first = (s.x_first * (1.0f64 + step[0]).powf(dir)).clamp(0.001, 0.04),
                    1 => s.x_last = 1.0 - ((1.0 - s.x_last) * (1.0f64 + step[1]).powf(dir)).clamp(2e-4, 0.08),
                    _ => s.x_split = (s.x_split + dir * step[2]).clamp(0.1, 0.6),
                }
                let q = score(foil, s);
                if q < best.1 * (1.0 - 1e-5) {
                    best = (s, q);
                    improved = true;
                }
            }
        }
        if !improved {
            step = step.map(|q| q * 0.5);
            if step[0] < 0.01 {
                break;
            }
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;

    fn foil() -> Airfoil {
        Airfoil::parse("t", include_str!("../assets/naca4412.txt")).unwrap()
    }

    #[test]
    fn airfoil_file() {
        let f = foil();
        assert!((f.upper(0.3) - 0.0976).abs() < 5e-4, "{}", f.upper(0.3));
        assert!((f.chord_in_file - 1.0).abs() < 1e-9);
        // every file point lies on the fitted outline
        for p in &f.points {
            let d = (p[1] - f.upper(p[0])).abs().min((p[1] - f.lower(p[0])).abs());
            assert!(d < 1e-9);
        }
    }

    /// A standard file with a title, x y columns and a different chord gives the same shape.
    #[test]
    fn plain_xy_file() {
        let f = foil();
        let mut t = String::from("NACA 4412 test\n");
        for p in &f.points {
            t += &format!("{:.8} {:.8}\n", 2.0 + 0.5 * p[0], 0.5 * p[1]);
        }
        let g = Airfoil::parse("xy", &t).unwrap();
        assert!((g.chord_in_file - 0.5).abs() < 1e-9);
        for i in 0..=20 {
            let x = i as f64 / 20.0;
            assert!((f.upper(x) - g.upper(x)).abs() < 1e-5 && (f.lower(x) - g.lower(x)).abs() < 1e-5);
        }
        assert!(Airfoil::parse("bad", "hello\n1 2\n").is_err());
    }

    #[test]
    fn velocity_is_zero_at_the_stagnation_point() {
        let sys = System::new(&foil(), Setup::default());
        for a in ANGLES {
            let q = sys.solve(a).unwrap();
            let z = q.stagnation.expect("stagnation point");
            assert!(q.velocity(z).norm() < 1e-6 && z.re < 0.2);
        }
    }

    /// Lift against an independent vortex panel method run on the same file.
    #[test]
    fn lift_matches_panel_method() {
        let sys = System::new(&foil(), Setup::default());
        for (a, cl) in ANGLES.iter().zip([0.517, 1.673, 2.287, 2.626]) {
            let s = sys.solve(*a).unwrap();
            assert!((s.cl - cl).abs() < 0.04, "alpha {a}: {} vs {cl}", s.cl);
        }
    }

    #[test]
    fn conditions_hold_for_many_setups() {
        let f = foil();
        for fix_signs in [false, true] {
            for (s, k, v) in [(1, 1, 1), (2, 3, 5), (10, 20, 15), (40, 60, 50)] {
                let sys = System::new(&f, Setup { sources: s, sinks: k, vortices: v, fix_signs, ..Default::default() });
                for a in ANGLES {
                    let q = sys.solve(a).unwrap();
                    assert!(q.net_source.abs() < 1e-8, "net source {}", q.net_source);
                    assert!(q.kutta_deg.abs() < 1e-3, "kutta {} for {s} {k} {v} at {a}, fixed signs {fix_signs}", q.kutta_deg);
                    assert!(q.elements.iter().all(|e| f.contains([e.z.re, e.z.im])));
                    if fix_signs {
                        assert!(q.elements[..s].iter().all(|e| e.s >= 0.0));
                        assert!(q.elements[s..s + k].iter().all(|e| e.s <= 0.0));
                    }
                }
            }
        }
    }

    /// u = dphi/dx = dpsi/dy and v = dphi/dy = -dpsi/dx, checked by finite differences.
    #[test]
    fn phi_and_psi_give_the_velocity() {
        let q = System::new(&foil(), Setup::default()).solve(9.7).unwrap();
        let h = 1e-6;
        for z in [C::new(-0.3, 0.2), C::new(0.4, 0.3), C::new(0.5, -0.2), C::new(1.5, -0.1), C::new(1.2, 0.4)] {
            let w = q.velocity(z);
            let d = |f: &dyn Fn(C) -> f64, e: C| (f(z + e * h) - f(z - e * h)) / (2.0 * h);
            let (x, y) = (C::new(1.0, 0.0), C::new(0.0, 1.0));
            let (phi, psi) = (|z| q.phi(z), |z| q.psi(z));
            assert!((d(&phi, x) - w.re).abs() < 1e-6 && (d(&psi, y) - w.re).abs() < 1e-6);
            assert!((d(&phi, y) + w.im).abs() < 1e-6 && (d(&psi, x) - w.im).abs() < 1e-6);
        }
    }

    /// No stray jump in psi anywhere on a loop just outside the foil.
    #[test]
    fn psi_is_continuous_around_the_foil() {
        let f = foil();
        let q = System::new(&f, Setup::default()).solve(18.0).unwrap();
        let p: Vec<f64> = f.sample(4000, 0.5).iter().map(|(p, n)| q.psi(C::new(p[0] + 1e-4 * n[0], p[1] + 1e-4 * n[1]))).collect();
        assert!(p.windows(2).all(|w| (w[1] - w[0]).abs() < 5e-3));
        assert!((p[0] - p[p.len() - 1]).abs() < 5e-3);
    }

    /// Circulation from integrating velocity around a big circle equals the vortex total.
    #[test]
    fn circulation_by_line_integral() {
        let q = System::new(&foil(), Setup::default()).solve(15.0).unwrap();
        let n = 4000;
        let (mut g, mut m) = (0.0, 0.0);
        for i in 0..n {
            let e = C::from_polar(1.0, TAU * i as f64 / n as f64);
            let w = q.velocity(e * 3.0 + C::new(0.5, 0.0)) * e * 3.0 * TAU / n as f64;
            m += w.re;
            g -= w.im;
        }
        assert!((g - q.circulation()).abs() < 1e-9 && m.abs() < 1e-9, "{g} {} {m}", q.circulation());
    }
}
