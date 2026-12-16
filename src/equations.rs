//! Writes the solved flow as readable equations, in metres and m^2/s.
use crate::solver::{C, Solution};
use std::fmt::Write;

/// `wind_frame`: coordinates with x along the freestream (foil tilted). Otherwise x is along the chord.
pub fn position(sol: &Solution, z: C, wind_frame: bool) -> C {
    if wind_frame { z * C::from_polar(1.0, -sol.alpha) } else { z }
}

pub fn text(sol: &Solution, v: f64, wind_frame: bool, name: &str) -> String {
    let mut o = String::new();
    let deg = sol.alpha.to_degrees();
    let pick = |vortex: bool| -> Vec<(C, f64)> {
        sol.elements.iter().filter(|e| e.vortex == vortex).map(|e| (position(sol, e.z, wind_frame), e.s * v)).collect()
    };
    let (flow, vort) = (pick(false), pick(true));
    let a = if wind_frame { 0.0 } else { sol.alpha };
    let _ = write!(
        o,
        "POTENTIAL FLOW OVER {name}\n\
         Angle of attack = {deg:.2} deg, freestream V = {v:.3} m/s, chord c = 1 m\n\
         Coordinates: nose at (0, 0), {}\n\nGENERAL FORM\n",
        if wind_frame { "x along the freestream (the foil is tilted)" } else { "x along the chord (the flow is tilted)" }
    );
    o += if wind_frame {
        "φ(x, y) = V x + Σ (m_i/2π) ln r_i + Σ (Γ_j/2π) θ_j\nψ(x, y) = V y + Σ (m_i/2π) θ_i − Σ (Γ_j/2π) ln r_j\n\n"
    } else {
        "φ(x, y) = V (x cos α + y sin α) + Σ (m_i/2π) ln r_i + Σ (Γ_j/2π) θ_j\nψ(x, y) = V (y cos α − x sin α) + Σ (m_i/2π) θ_i − Σ (Γ_j/2π) ln r_j\n\n"
    };
    let _ = write!(
        o,
        "r = √((x − x0)² + (y − y0)²)     θ = atan2(y − y0, x − x0)\n\
         m > 0 is a source, m < 0 is a sink. Γ > 0 is counter-clockwise.\n\
         u = ∂φ/∂x = ∂ψ/∂y     v = ∂φ/∂y = −∂ψ/∂x\n\n\
         CHECKS\nSum of sources and sinks = {:.1e} m²/s\nTotal circulation Γ = {:.4} m²/s\n\
         Cl = −2Γ/(V c) = {:.4}\nAirfoil body is the streamline ψ ≈ {:.5} m²/s (angles counted as in the note)\n\n",
        sol.net_source * v,
        sol.circulation() * v,
        sol.cl,
        sol.psi_body * v
    );
    o += "ELEMENTS\n  #  type          x0 (m)      y0 (m)   strength (m²/s)\n";
    for (i, (z, s)) in flow.iter().chain(&vort).enumerate() {
        let t = if i >= flow.len() { "vortex" } else if *s >= 0.0 { "source" } else { "sink" };
        let _ = writeln!(o, "{:>3}  {t:<8} {:>11.6} {:>11.6} {:>15.6}", i + 1, z.re, z.im, s);
    }
    let d = |z: &C| {
        let f = |n: &str, q: f64| format!("{n} {} {:.6}", if q < 0.0 { "+" } else { "-" }, q.abs());
        (f("x", z.re), f("y", z.im))
    };
    let sign = |s: f64| if s < 0.0 { "-" } else { "+" };
    let k = std::f64::consts::TAU;
    let ln = |z: &C, s: f64| {
        let (x, y) = d(z);
        format!("  {} {:.8}*ln(sqrt(({x})^2 + ({y})^2))\n", sign(s), s.abs() / k)
    };
    let at = |z: &C, s: f64| {
        let (x, y) = d(z);
        format!("  {} {:.8}*atan2({y}, {x})\n", sign(s), s.abs() / k)
    };
    let (vc, vs) = (v * a.cos(), v * a.sin());
    let _ = write!(o, "\nPOTENTIAL FUNCTION WITH NUMBERS\nphi(x, y) = {vc:.6}*x {} {:.6}*y\n", sign(vs), vs.abs());
    for (z, s) in &flow {
        o += &ln(z, *s);
    }
    for (z, s) in &vort {
        o += &at(z, *s);
    }
    let _ = write!(o, "\nSTREAM FUNCTION WITH NUMBERS\npsi(x, y) = {vc:.6}*y {} {:.6}*x\n", sign(-vs), vs.abs());
    for (z, s) in &flow {
        o += &at(z, *s);
    }
    for (z, s) in &vort {
        o += &ln(z, -*s);
    }
    o += "\nNOTE\n\
        atan2 jumps by 2π across the line where y = y0 and x < x0. The jump is only in how the angle\n\
        is counted; the velocities are smooth. To get ψ without jumps outside the foil, replace each\n\
        source angle θ_i with the angle of (point − source) minus the angle of (point − trailing edge),\n\
        kept between −π and π. The app does this, and the surface value of ψ above uses it.\n";
    o
}

#[cfg(test)]
mod tests {
    use crate::{airfoil::Airfoil, solver::*};

    /// Reads the printed equations back, evaluates them, and compares their slopes with the
    /// solver's velocity. This checks the text itself, in both coordinate choices.
    #[test]
    fn printed_equations_give_the_velocity() {
        let f = Airfoil::parse("t", include_str!("../assets/naca4412.txt")).unwrap();
        let q = System::new(&f, Setup::default()).solve(9.7).unwrap();
        for wind in [true, false] {
            let t = super::text(&q, 43.82204, wind, "t");
            let nums = |l: &str| -> Vec<f64> {
                let l = l.replace("- ", "-").replace("+ ", "+").replace("^2", "").replace("atan2", "atan");
                l.split(|c: char| !(c.is_ascii_digit() || ".-+".contains(c))).filter_map(|w| w.parse().ok()).collect()
            };
            let eval = |head: &str, x: f64, y: f64| -> f64 {
                let mut it = t.lines().skip_while(|l| !l.starts_with(head));
                let first = it.next().unwrap().split('=').nth(1).unwrap().to_string();
                let c = nums(&first);
                let mut s = if head.starts_with("phi") { c[0] * x + c[1] * y } else { c[0] * y + c[1] * x };
                for l in it.take_while(|l| l.starts_with("  ")) {
                    let n = nums(l);
                    s += if l.contains("ln(") {
                        n[0] * (x + n[1]).hypot(y + n[2]).ln()
                    } else {
                        n[0] * (y + n[1]).atan2(x + n[2])
                    };
                }
                s
            };
            for p in [C::new(0.3, 0.4), C::new(1.4, 0.3), C::new(0.6, -0.5)] {
                let h = 1e-5;
                let d = |n: &str, dx: f64, dy: f64| (eval(n, p.re + dx, p.im + dy) - eval(n, p.re - dx, p.im - dy)) / (2.0 * h);
                let turn = C::from_polar(1.0, if wind { q.alpha } else { 0.0 });
                let w = q.velocity(p * turn) * turn * 43.82204;
                for (a, b) in [(d("phi(", h, 0.0), w.re), (d("psi(", 0.0, h), w.re), (d("phi(", 0.0, h), -w.im), (d("psi(", h, 0.0), w.im)] {
                    assert!((a - b).abs() < 1e-3, "{a} vs {b}");
                }
            }
        }
    }
}
