//! trav_map: robot-centric 2.5D height grid + traversability from stereo depth.
//!
//! Frames: the caller passes points in a gravity-aligned map frame (z up, metres). The grid is
//! world-indexed (`res` m cells) and stored in an `n x n` ring buffer around the robot, so moving
//! the robot copies nothing; a slot is reset when the world cell it holds changes.
//!
//! Rules, per cell of the window around the robot:
//! * step:   top of the cell above the local ground > `step_max_m`              -> `Cell::Step`
//! * slope:  ground slope > `slope_max_deg`                                    -> `Cell::Slope`
//! * dslope: change of slope angle per metre > `dslope_max_deg_per_m`          -> `Cell::Slope`
//!
//! Ground = morphological opening (min filter, then max filter) of each cell's lowest point, then a
//! light NaN-aware box smoothing. Objects narrower than `ground_window_m` are lifted off, and the
//! ground under them is filled in from around them, so step height is measured against the local
//! ground, also on slopes.
//!
//! No dependencies; everything is O(cells x window) per evaluation (~0.5 M ops at the defaults).

use std::time::Instant;

#[derive(Clone, Debug)]
pub struct Params {
    /// metres per cell
    pub res: f32,
    /// cells per side of the window (8 m at 5 cm)
    pub n: usize,
    /// rule 2: object height above the local ground that blocks
    pub step_max_m: f32,
    /// absolute slope limit (tipping)
    pub slope_max_deg: f32,
    /// rule 1: change of slope angle per metre that blocks (crests, ditch edges)
    pub dslope_max_deg_per_m: f32,
    /// distance the slope is measured over
    pub slope_baseline_m: f32,
    /// opening window: objects narrower than this are lifted off the ground estimate
    pub ground_window_m: f32,
    /// points a cell needs in one frame to count as observed
    pub min_pts_cell: u32,
    /// weight of the old value when a new frame is fused into a cell
    pub ema: f32,
    /// cells not seen for this many frames go back to unknown
    pub keep_frames: i64,
}

impl Default for Params {
    fn default() -> Self {
        Self {
            res: 0.05,
            n: 160,
            step_max_m: 0.10,
            slope_max_deg: 20.0,
            dslope_max_deg_per_m: 40.0,
            slope_baseline_m: 0.30,
            ground_window_m: 0.60,
            min_pts_cell: 3,
            ema: 0.6,
            keep_frames: 600,
        }
    }
}

#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cell {
    Unknown = 0,
    Free = 1,
    Slope = 2,
    Step = 3,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Timing {
    pub insert_ms: f64,
    pub ground_ms: f64,
    pub rules_ms: f64,
}

#[derive(Clone, Copy)]
struct Slot {
    kx: i32,
    ky: i32,
    zmin: f32,
    ztop: f32,
    last: i64,
}

const BIG: f32 = 1e6;

pub struct TravMap {
    p: Params,
    store: Vec<Slot>,
    frame: i64,
    wx0: i32,
    wy0: i32,
    // per-frame accumulators, reset after each integrate
    fmin: Vec<f32>,
    fmax1: Vec<f32>,
    fmax2: Vec<f32>,
    fcnt: Vec<u32>,
    touched: Vec<usize>,
    // window layers, row-major, row 0 = highest y, col 0 = lowest x
    zmin: Vec<f32>,
    ztop: Vec<f32>,
    ground: Vec<f32>,
    step: Vec<f32>,
    slope: Vec<f32>,
    class: Vec<Cell>,
    scratch: Vec<f32>,
    pub timing: Timing,
}

#[inline]
fn fdiv(v: f32, res: f32) -> i32 {
    (v / res).floor() as i32
}

impl TravMap {
    pub fn new(p: Params) -> Self {
        let nn = p.n * p.n;
        Self {
            store: vec![Slot { kx: i32::MIN, ky: i32::MIN, zmin: f32::NAN, ztop: f32::NAN, last: i64::MIN / 2 }; nn],
            frame: 0,
            wx0: 0,
            wy0: 0,
            fmin: vec![BIG; nn],
            fmax1: vec![-BIG; nn],
            fmax2: vec![-BIG; nn],
            fcnt: vec![0; nn],
            touched: Vec::with_capacity(nn),
            zmin: vec![f32::NAN; nn],
            ztop: vec![f32::NAN; nn],
            ground: vec![f32::NAN; nn],
            step: vec![f32::NAN; nn],
            slope: vec![f32::NAN; nn],
            class: vec![Cell::Unknown; nn],
            scratch: vec![0.0; nn],
            timing: Timing::default(),
            p,
        }
    }

    pub fn params(&self) -> &Params {
        &self.p
    }
    pub fn n(&self) -> usize {
        self.p.n
    }
    /// map-frame (x, y) of the window's lower-left corner
    pub fn window_origin(&self) -> (f32, f32) {
        (self.wx0 as f32 * self.p.res, self.wy0 as f32 * self.p.res)
    }
    pub fn classes(&self) -> &[Cell] {
        &self.class
    }
    pub fn ground(&self) -> &[f32] {
        &self.ground
    }
    pub fn step(&self) -> &[f32] {
        &self.step
    }
    pub fn slope_deg(&self) -> &[f32] {
        &self.slope
    }

    #[inline]
    fn slot(&self, cx: i32, cy: i32) -> usize {
        let n = self.p.n as i32;
        (cx.rem_euclid(n) * n + cy.rem_euclid(n)) as usize
    }

    /// Fuse one frame of points (map frame) taken with the robot at (rx, ry).
    pub fn integrate(&mut self, pts: &[[f32; 3]], rx: f32, ry: f32) {
        let t0 = Instant::now();
        let n = self.p.n as i32;
        self.frame += 1;
        self.wx0 = fdiv(rx, self.p.res) - n / 2;
        self.wy0 = fdiv(ry, self.p.res) - n / 2;
        self.touched.clear();
        for &[x, y, z] in pts {
            let (cx, cy) = (fdiv(x, self.p.res), fdiv(y, self.p.res));
            if cx < self.wx0 || cx >= self.wx0 + n || cy < self.wy0 || cy >= self.wy0 + n {
                continue;
            }
            let s = self.slot(cx, cy);
            if self.fcnt[s] == 0 {
                self.touched.push(s);
            }
            self.fcnt[s] += 1;
            if z < self.fmin[s] {
                self.fmin[s] = z;
            }
            // keep the two highest points; the second one is used, so one stray point can't block a cell
            if z > self.fmax1[s] {
                self.fmax2[s] = self.fmax1[s];
                self.fmax1[s] = z;
            } else if z > self.fmax2[s] {
                self.fmax2[s] = z;
            }
        }
        for i in 0..self.touched.len() {
            let s = self.touched[i];
            if self.fcnt[s] >= self.p.min_pts_cell {
                // world index of this slot inside the current window
                let (ix, iy) = (s as i32 / n, s as i32 % n);
                let cx = self.wx0 + (ix - self.wx0).rem_euclid(n);
                let cy = self.wy0 + (iy - self.wy0).rem_euclid(n);
                let (lo, top, frame, ema, keep) = (self.fmin[s], self.fmax2[s], self.frame, self.p.ema, self.p.keep_frames);
                let st = &mut self.store[s];
                if st.kx != cx || st.ky != cy || frame - st.last > keep || st.zmin.is_nan() {
                    *st = Slot { kx: cx, ky: cy, zmin: lo, ztop: top, last: frame };
                } else {
                    st.zmin = ema * st.zmin + (1.0 - ema) * lo;
                    st.ztop = ema * st.ztop + (1.0 - ema) * top;
                    st.last = frame;
                }
            }
            self.fmin[s] = BIG;
            self.fmax1[s] = -BIG;
            self.fmax2[s] = -BIG;
            self.fcnt[s] = 0;
        }
        self.timing.insert_ms = t0.elapsed().as_secs_f64() * 1e3;
    }

    /// Evaluate the rules on the window around the robot (call after `integrate`).
    pub fn evaluate(&mut self) {
        let t0 = Instant::now();
        let n = self.p.n;
        for r in 0..n {
            let cy = self.wy0 + (n - 1 - r) as i32;
            for c in 0..n {
                let cx = self.wx0 + c as i32;
                let st = self.store[self.slot(cx, cy)];
                let ok = st.kx == cx && st.ky == cy && self.frame - st.last <= self.p.keep_frames;
                self.zmin[r * n + c] = if ok { st.zmin } else { f32::NAN };
                self.ztop[r * n + c] = if ok { st.ztop } else { f32::NAN };
            }
        }
        // opening of the lowest-point layer: unknown = +BIG for the min filter, "nothing known" = -BIG
        // for the max filter, so unknown cells never pull the result.
        let k = odd((self.p.ground_window_m / self.p.res).round() as usize);
        let mut a: Vec<f32> = self.zmin.iter().map(|&z| if z.is_nan() { BIG } else { z }).collect();
        filter_sep(&mut a, &mut self.scratch, n, k, f32::min);
        for v in a.iter_mut() {
            if *v >= BIG * 0.5 {
                *v = -BIG;
            }
        }
        filter_sep(&mut a, &mut self.scratch, n, k, f32::max);
        // NaN-aware box smoothing over half the slope baseline
        let ks = odd((self.p.slope_baseline_m / self.p.res / 2.0).round() as usize);
        let mut val: Vec<f32> = (0..n * n)
            .map(|i| if self.zmin[i].is_nan() || a[i] <= -BIG * 0.5 { 0.0 } else { a[i] })
            .collect();
        let mut w: Vec<f32> = (0..n * n)
            .map(|i| if self.zmin[i].is_nan() || a[i] <= -BIG * 0.5 { 0.0 } else { 1.0 })
            .collect();
        let known: Vec<bool> = w.iter().map(|&x| x > 0.0).collect();
        filter_sep(&mut val, &mut self.scratch, n, ks, |s, x| s + x);
        filter_sep(&mut w, &mut self.scratch, n, ks, |s, x| s + x);
        for i in 0..n * n {
            self.ground[i] = if known[i] && w[i] > 0.0 { val[i] / w[i] } else { f32::NAN };
        }
        self.timing.ground_ms = t0.elapsed().as_secs_f64() * 1e3;

        let t0 = Instant::now();
        let b = ((self.p.slope_baseline_m / self.p.res / 2.0).round() as usize).max(1);
        let d1 = 2.0 * b as f32 * self.p.res;
        let d2 = (b as f32 * self.p.res).powi(2);
        let slope_max = self.p.slope_max_deg.to_radians().tan();
        let dslope_max = self.p.dslope_max_deg_per_m.to_radians();
        let g = &self.ground;
        for r in 0..n {
            for c in 0..n {
                let i = r * n + c;
                let gc = g[i];
                self.step[i] = self.ztop[i] - gc;
                self.slope[i] = f32::NAN;
                if gc.is_nan() {
                    self.class[i] = Cell::Unknown;
                    continue;
                }
                let mut bad_slope = false;
                if r >= b && r + b < n && c >= b && c + b < n {
                    let (gl, gr) = (g[i - b], g[i + b]);
                    let (gu, gd) = (g[i - b * n], g[i + b * n]);
                    let gx = (gr - gl) / d1;
                    let gy = (gu - gd) / d1; // row up = +y
                    if !gx.is_nan() && !gy.is_nan() {
                        let m = gx.hypot(gy);
                        self.slope[i] = m.atan().to_degrees();
                        // change of slope angle per metre: d(atan g')/ds = g'' / (1 + g'^2)
                        let cxx = ((gr - 2.0 * gc + gl) / d2).abs() / (1.0 + gx * gx);
                        let cyy = ((gu - 2.0 * gc + gd) / d2).abs() / (1.0 + gy * gy);
                        bad_slope = m > slope_max || cxx.max(cyy) > dslope_max;
                    }
                }
                self.class[i] = if self.step[i] > self.p.step_max_m {
                    Cell::Step
                } else if bad_slope {
                    Cell::Slope
                } else {
                    Cell::Free
                };
            }
        }
        self.timing.rules_ms = t0.elapsed().as_secs_f64() * 1e3;
    }
}

fn odd(k: usize) -> usize {
    k.max(1) | 1
}

/// Separable window filter (k odd, edges clamp to the image) applying `op` as a fold over the window.
/// Used for min, max and sum. O(n^2 k).
fn filter_sep(a: &mut [f32], tmp: &mut [f32], n: usize, k: usize, op: impl Fn(f32, f32) -> f32 + Copy) {
    let h = (k / 2) as isize;
    let ni = n as isize;
    // rows -> tmp
    for r in 0..n {
        let row = &a[r * n..(r + 1) * n];
        for c in 0..ni {
            let lo = (c - h).max(0) as usize;
            let hi = (c + h).min(ni - 1) as usize;
            let mut acc = row[lo];
            for &v in &row[lo + 1..=hi] {
                acc = op(acc, v);
            }
            tmp[r * n + c as usize] = acc;
        }
    }
    // columns -> a
    for c in 0..n {
        for r in 0..ni {
            let lo = (r - h).max(0) as usize;
            let hi = (r + h).min(ni - 1) as usize;
            let mut acc = tmp[lo * n + c];
            for rr in lo + 1..=hi {
                acc = op(acc, tmp[rr * n + c]);
            }
            a[r as usize * n + c] = acc;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// flat ground at z=0 with a 15 cm box and a 5 cm box: only the 15 cm one blocks
    #[test]
    fn step_rule_on_flat_ground() {
        let mut m = TravMap::new(Params::default());
        let mut pts = Vec::new();
        for ix in -60..60 {
            for iy in -60..60 {
                let (x, y) = (ix as f32 * 0.025 + 0.0125, iy as f32 * 0.025 + 0.0125);
                let in_box = |cx: f32, cy: f32| (x - cx).abs() < 0.1 && (y - cy).abs() < 0.1;
                let z = if in_box(1.0, 0.0) { 0.15 } else if in_box(-1.0, 0.0) { 0.05 } else { 0.0 };
                pts.push([x, y, z]);
            }
        }
        m.integrate(&pts, 0.0, 0.0);
        m.evaluate();
        let (x0, y0) = m.window_origin();
        let n = m.n();
        let at = |x: f32, y: f32| {
            let c = ((x - x0) / 0.05) as usize;
            let r = n - 1 - ((y - y0) / 0.05) as usize;
            m.classes()[r * n + c]
        };
        assert_eq!(at(1.0, 0.0), Cell::Step);
        assert_eq!(at(-1.0, 0.0), Cell::Free);
        assert_eq!(at(0.0, 0.5), Cell::Free);
        assert_eq!(at(3.5, 3.5), Cell::Unknown);
    }

    /// a 10 deg ramp is free, a 30 deg ramp is a slope, and a 10 cm-high object on the ramp is
    /// measured against the ramp, not against z=0
    #[test]
    fn slope_rule_and_step_on_slope() {
        for (deg, want) in [(10.0f32, Cell::Free), (30.0, Cell::Slope)] {
            let mut m = TravMap::new(Params::default());
            let t = deg.to_radians().tan();
            let mut pts = Vec::new();
            for ix in -60..60 {
                for iy in -60..60 {
                    let (x, y) = (ix as f32 * 0.025 + 0.0125, iy as f32 * 0.025 + 0.0125);
                    let bump = if (x - 1.0).abs() < 0.1 && y.abs() < 0.1 { 0.15 } else { 0.0 };
                    pts.push([x, y, x * t + bump]);
                }
            }
            m.integrate(&pts, 0.0, 0.0);
            m.evaluate();
            let (x0, y0) = m.window_origin();
            let n = m.n();
            let idx = |x: f32, y: f32| (n - 1 - ((y - y0) / 0.05) as usize) * n + ((x - x0) / 0.05) as usize;
            assert_eq!(m.classes()[idx(-0.7, 0.5)], want, "ramp {deg} deg");
            assert_eq!(m.classes()[idx(1.0, 0.0)], Cell::Step, "box on {deg} deg ramp");
        }
    }

    /// a crest (flat, then 25 deg down after x=0.5) trips the slope-change rule even though the
    /// flat part alone is fine
    #[test]
    fn dslope_rule_at_crest() {
        let mut p = Params::default();
        p.slope_max_deg = 45.0; // isolate the slope-change rule
        let mut m = TravMap::new(p);
        let t = 25f32.to_radians().tan();
        let mut pts = Vec::new();
        for ix in -60..80 {
            for iy in -60..60 {
                let (x, y) = (ix as f32 * 0.025 + 0.0125, iy as f32 * 0.025 + 0.0125);
                let z = if x > 0.5 { -(x - 0.5) * t } else { 0.0 };
                pts.push([x, y, z]);
            }
        }
        m.integrate(&pts, 0.0, 0.0);
        m.evaluate();
        let (x0, y0) = m.window_origin();
        let n = m.n();
        let idx = |x: f32, y: f32| (n - 1 - ((y - y0) / 0.05) as usize) * n + ((x - x0) / 0.05) as usize;
        assert_eq!(m.classes()[idx(0.52, 0.0)], Cell::Slope);
        assert_eq!(m.classes()[idx(-0.5, 0.0)], Cell::Free);
        assert_eq!(m.classes()[idx(1.3, 0.0)], Cell::Free);
    }
}
