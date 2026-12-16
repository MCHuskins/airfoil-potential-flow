//! Airfoil import. The outline is scaled to unit chord with the leading edge at (0, 0).

/// Outline stored as y(s), with x = (1 - cos s)/2. The upper surface is s in [0, pi],
/// the lower surface is s in [-pi, 0]. A cubic spline in s is smooth around the nose.
#[derive(Clone)]
pub struct Airfoil {
    pub name: String,
    /// Points as read from the file after scaling, trailing edge -> upper -> nose -> lower -> trailing edge.
    pub points: Vec<[f64; 2]>,
    pub chord_in_file: f64,
    s: Vec<f64>,
    y: Vec<f64>,
    m: Vec<f64>,
}

fn s_of(x: f64, upper: bool) -> f64 {
    let t = (1.0 - 2.0 * x.clamp(0.0, 1.0)).acos();
    if upper { t } else { -t }
}

impl Airfoil {
    /// Reads either a DesignModeler file (group, index, x, y, z) or plain "x y" columns.
    pub fn parse(name: &str, text: &str) -> Result<Self, String> {
        let mut groups: Vec<(i64, Vec<[f64; 2]>)> = Vec::new();
        let mut plain: Vec<[f64; 2]> = Vec::new();
        for line in text.lines() {
            let line = line.trim();
            if line.is_empty() || line.starts_with('#') {
                continue;
            }
            let cols: Option<Vec<f64>> = line
                .split(|c: char| c.is_whitespace() || c == ',')
                .filter(|t| !t.is_empty())
                .map(|t| t.parse::<f64>().ok())
                .collect();
            let Some(v) = cols else { continue }; // title or header line
            if v.iter().any(|q| !q.is_finite()) {
                return Err(format!("The file has a value that is not a number: {line}"));
            }
            if v.len() >= 4 {
                let g = v[0] as i64;
                if groups.last().map(|q| q.0) != Some(g) {
                    groups.push((g, vec![]));
                }
                groups.last_mut().unwrap().1.push([v[2], v[3]]);
            } else if v.len() >= 2 {
                plain.push([v[0], v[1]]);
            }
        }
        let raw: Vec<[f64; 2]> = if !groups.is_empty() {
            // Groups with only two points are straight closing lines at the trailing edge.
            groups.into_iter().filter(|g| g.1.len() > 2).flat_map(|g| g.1).collect()
        } else {
            plain
        };
        if raw.len() < 10 {
            return Err("Could not find enough airfoil points. Expected DesignModeler columns \
                        (group, index, x, y, z) or plain x y columns."
                .into());
        }
        let le = raw.iter().copied().min_by(|a, b| a[0].total_cmp(&b[0])).unwrap();
        let xmax = raw.iter().map(|p| p[0]).fold(f64::MIN, f64::max);
        let c = xmax - le[0];
        if !(c > 0.0) {
            return Err("The airfoil has no length along x.".into());
        }
        let pts: Vec<[f64; 2]> = raw.iter().map(|p| [(p[0] - le[0]) / c, (p[1] - le[1]) / c]).collect();
        let i = pts.iter().position(|p| p[0] == 0.0).unwrap();
        let (a, b) = (&pts[..=i], &pts[i..]);
        if a.len() < 4 || b.len() < 4 {
            return Err("The points must run around the outline: trailing edge, one surface, nose, \
                        other surface, trailing edge."
                .into());
        }
        let mean = |p: &[[f64; 2]]| p.iter().map(|q| q[1]).sum::<f64>() / p.len() as f64;
        let a_upper = mean(a) > mean(b);
        let mut k: Vec<(f64, f64)> = a.iter().map(|p| (s_of(p[0], a_upper), p[1])).collect();
        k.extend(b.iter().map(|p| (s_of(p[0], !a_upper), p[1])));
        k.sort_by(|p, q| p.0.total_cmp(&q.0));
        k.dedup_by(|p, q| (p.0 - q.0).abs() < 1e-7);
        let s: Vec<f64> = k.iter().map(|p| p.0).collect();
        let y: Vec<f64> = k.iter().map(|p| p.1).collect();
        let m = natural_spline(&s, &y);
        let foil = Airfoil { name: name.into(), points: pts, chord_in_file: c, s, y, m };
        if (1..40).any(|j| { let x = j as f64 / 40.0; foil.upper(x) <= foil.lower(x) }) {
            return Err("The upper and lower surfaces cross. Check the order of the points.".into());
        }
        Ok(foil)
    }

    fn eval(&self, s: f64) -> (f64, f64) {
        let n = self.s.len();
        let i = self.s.partition_point(|&q| q <= s).clamp(1, n - 1) - 1;
        let h = self.s[i + 1] - self.s[i];
        let (a, b) = ((self.s[i + 1] - s) / h, (s - self.s[i]) / h);
        let y = a * self.y[i] + b * self.y[i + 1]
            + ((a * a * a - a) * self.m[i] + (b * b * b - b) * self.m[i + 1]) * h * h / 6.0;
        let d = (self.y[i + 1] - self.y[i]) / h
            + ((3.0 * b * b - 1.0) * self.m[i + 1] - (3.0 * a * a - 1.0) * self.m[i]) * h / 6.0;
        (y, d)
    }

    pub fn upper(&self, x: f64) -> f64 { self.eval(s_of(x, true)).0 }
    pub fn lower(&self, x: f64) -> f64 { self.eval(s_of(x, false)).0 }
    pub fn camber(&self, x: f64) -> f64 { 0.5 * (self.upper(x) + self.lower(x)) }

    /// Surface point and outward unit normal at s in [-pi, pi].
    pub fn surface(&self, s: f64) -> ([f64; 2], [f64; 2]) {
        let (y, dy) = self.eval(s);
        let dx = 0.5 * s.sin();
        let l = dx.hypot(dy);
        ([0.5 * (1.0 - s.cos()), y], [-dy / l, dx / l])
    }

    /// `n` points per surface, clustered at both edges. `off` in (0, 1) shifts the set, so a
    /// solution can be judged at points it was not fitted to.
    pub fn sample(&self, n: usize, off: f64) -> Vec<([f64; 2], [f64; 2])> {
        (0..2 * n)
            .map(|i| self.surface(-std::f64::consts::PI + (i as f64 + off) / n as f64 * std::f64::consts::PI))
            .collect()
    }

    /// Middle of the (possibly blunt) trailing edge.
    pub fn trailing_edge(&self) -> [f64; 2] { [1.0, self.camber(1.0)] }

    /// Unit vector along the mean direction of the two surfaces at the trailing edge.
    pub fn te_direction(&self) -> [f64; 2] {
        let (a, b) = (0.97, 1.0);
        let t = [b - a, self.camber(b) - self.camber(a)];
        let l = t[0].hypot(t[1]);
        [t[0] / l, t[1] / l]
    }

    pub fn contains(&self, p: [f64; 2]) -> bool {
        p[0] > 0.0 && p[0] < 1.0 && p[1] < self.upper(p[0]) && p[1] > self.lower(p[0])
    }
}

/// Second derivatives of a natural cubic spline.
fn natural_spline(x: &[f64], y: &[f64]) -> Vec<f64> {
    let n = x.len();
    let (mut c, mut d) = (vec![0.0; n], vec![0.0; n]);
    for i in 1..n - 1 {
        let (h0, h1) = (x[i] - x[i - 1], x[i + 1] - x[i]);
        let r = 6.0 * ((y[i + 1] - y[i]) / h1 - (y[i] - y[i - 1]) / h0);
        let w = 2.0 * (h0 + h1) - h0 * c[i - 1];
        c[i] = h1 / w;
        d[i] = (r - h0 * d[i - 1]) / w;
    }
    let mut m = vec![0.0; n];
    for i in (1..n - 1).rev() {
        m[i] = d[i] - c[i] * m[i + 1];
    }
    m
}
