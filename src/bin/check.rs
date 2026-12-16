//! Prints the accuracy numbers without opening the app:  cargo run --release --bin check
use airfoil_flow::{airfoil::Airfoil, solver::*};

fn row(name: &str, f: &Airfoil, s: Setup) {
    let t = std::time::Instant::now();
    let sys = System::new(f, s);
    let q: Vec<Solution> = ANGLES.iter().map(|&a| sys.solve(a).unwrap()).collect();
    let dt = t.elapsed();
    println!("\n{name}: {} + {} + {}, x_first {:.4}, x_last {:.4}, x_split {:.3}  ({dt:.1?}), cond {:.1e}",
        s.sources, s.sinks, s.vortices, s.x_first, s.x_last, s.x_split, sys.condition());
    for (a, q) in ANGLES.iter().zip(&q) {
        println!("  alpha {a:>4}  Cl {:.3}  rms Vn {:.2}%  max Vn {:.1}%  psi spread {:.1e}  net source {:.0e}  Kutta {:.0e} deg  solved as {:?}  largest {:.3}",
            q.cl, 100. * q.rms_vn, 100. * q.max_vn, q.psi_spread, q.net_source, q.kutta_deg, q.counts(),
            q.elements.iter().map(|e| e.s.abs()).fold(0., f64::max));
    }
}

fn main() {
    let f = Airfoil::parse("NACA 4412", include_str!("../../assets/naca4412.txt")).unwrap();
    let d = Setup::default();
    row("default", &f, d);
    row("fixed signs", &f, Setup { fix_signs: true, ..d });
    let t = std::time::Instant::now();
    let o = optimize_positions(&f, d).0;
    println!("\noptimizer took {:.1?}", t.elapsed());
    row("optimized", &f, o);
    for n in [(2, 3, 5), (4, 6, 5), (5, 10, 8), (20, 40, 30), (40, 80, 60)] {
        let s = Setup { sources: n.0, sinks: n.1, vortices: n.2, ..d };
        row("count", &f, s);
        row("count, optimized", &f, optimize_positions(&f, s).0);
    }
}
