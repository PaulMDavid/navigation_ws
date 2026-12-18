//! trav_map: robot-centric 2.5D height grid + traversability from stereo depth.
//!
//! Frames: the caller passes points in a gravity-aligned map frame (z up, metres). The grid is
//! world-indexed (`res` m cells) and stored in an `n x n` ring buffer around the robot, so moving
//! the robot copies nothing; a slot is reset when the world cell it holds changes.
//!
//! Rules, per cell of the window around the robot:
//! * step:   top of the cell above the local ground > `step_max_m`              -> `Cell::Step`
//! * slope:  ground slope > `slope_max_deg`                                    -> `Cell::Slope`
//! * dslope: change of slope angle per metre > `dslope_max_deg_per_m` AND the ground jumps more than
//!           `bump_min_dz_m` to a neighbouring cell (small bumps pass)            -> `Cell::Slope`
//!
//! Ground = morphological opening (min filter, then max filter) of each cell's lowest point, then a
//! light NaN-aware box smoothing. Objects narrower than `ground_window_m` are lifted off, and the
//! ground under them is filled in from around them, so step height is measured against the local
//! ground, also on slopes.
//!
//! No dependencies; everything is O(cells x window) per evaluation (~0.5 M ops at the defaults).

pub mod footprint;
pub mod geom;
pub mod mosaic;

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
    /// rule 1: change of slope angle per metre that blocks (crests, ditch edges) ...
    pub dslope_max_deg_per_m: f32,
    /// ... but only where the ground jumps more than this between neighbouring cells (small bumps are fine)
    pub bump_min_dz_m: f32,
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
    /// a cell that was free for this many evaluations and then blocks is marked dynamic (person, vehicle)
    pub dyn_free_before: u16,
    /// dynamic cells without fresh points for this many frames are cleared (~2 s at 7 Hz)
    pub dyn_ttl_frames: i64,
    /// see-through observations needed to clear a blocked cell (camera sees further along the ray)
    pub clear_hits: u8,
}

impl Default for Params {
    fn default() -> Self {
        Self {
            res: 0.05,
            n: 160,
            step_max_m: 0.10,
            slope_max_deg: 20.0,
            dslope_max_deg_per_m: 40.0,
            bump_min_dz_m: 0.04,
            slope_baseline_m: 0.30,
            ground_window_m: 0.60,
            min_pts_cell: 3,
            ema: 0.6,
            keep_frames: 600,
            dyn_free_before: 3,
            dyn_ttl_frames: 15,
            clear_hits: 2,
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
    /// blocks like `Step`, but appeared on ground that was free (moving object); expires quickly
    Dynamic = 4,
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
    /// consecutive evaluations as free
    free_n: u16,
    dynamic: bool,
    /// see-through observations since the cell last got points
    seen_through: u8,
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
    ground_raw: Vec<f32>,
    step: Vec<f32>,
    slope: Vec<f32>,
    class: Vec<Cell>,
    scratch: Vec<f32>,
    /// world cells forgotten since the last `integrate` because the object there is gone (seen
    /// through, or a dynamic cell timed out), as opposed to cells that are just old
    forgotten: Vec<(i32, i32)>,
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
            store: vec![Slot { kx: i32::MIN, ky: i32::MIN, zmin: f32::NAN, ztop: f32::NAN, last: i64::MIN / 2, free_n: 0, dynamic: false, seen_through: 0 }; nn],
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
            ground_raw: vec![f32::NAN; nn],
            step: vec![f32::NAN; nn],
            slope: vec![f32::NAN; nn],
            class: vec![Cell::Unknown; nn],
            scratch: vec![0.0; nn],
            forgotten: Vec::new(),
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
    /// world index of the window's lower-left cell
    pub fn window_cell(&self) -> (i32, i32) {
        (self.wx0, self.wy0)
    }
    /// world cells whose object is known to be gone (see `forgotten`)
    pub fn forgotten(&self) -> &[(i32, i32)] {
        &self.forgotten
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
        self.forgotten.clear();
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
                    *st = Slot { kx: cx, ky: cy, zmin: lo, ztop: top, last: frame, free_n: 0, dynamic: false, seen_through: 0 };
                } else {
                    st.zmin = ema * st.zmin + (1.0 - ema) * lo;
                    // a top that drops (object left) is taken fast; a rising one is smoothed
                    st.ztop = if top < st.ztop { 0.3 * st.ztop + 0.7 * top } else { ema * st.ztop + (1.0 - ema) * top };
                    st.last = frame;
                    st.seen_through = 0;
                }
            }
            self.fmin[s] = BIG;
            self.fmax1[s] = -BIG;
            self.fmax2[s] = -BIG;
            self.fcnt[s] = 0;
        }
        self.timing.insert_ms = t0.elapsed().as_secs_f64() * 1e3;
    }

    /// Negative evidence: for every blocked cell, `probe(x, y, z)` projects the cell's top point into the
    /// current depth image and returns `Some((measured_depth, expected_depth))` if it is in view with a
    /// valid depth. If the camera measures clearly further than the cell (it sees through where the
    /// object was), the cell counts a see-through; after `clear_hits` of them the object is removed.
    /// Call after `integrate`, before `evaluate`. Cost: one projection per blocked cell.
    pub fn clear_seen_through(&mut self, mut probe: impl FnMut(f32, f32, f32) -> Option<(f32, f32)>) -> usize {
        let n = self.p.n;
        let mut cleared = 0;
        for r in 0..n {
            for c in 0..n {
                let i = r * n + c;
                if !matches!(self.class[i], Cell::Step | Cell::Dynamic) {
                    continue;
                }
                let (cx, cy) = (self.wx0 + c as i32, self.wy0 + (n - 1 - r) as i32);
                let s = self.slot(cx, cy);
                let st = self.store[s];
                if st.kx != cx || st.ky != cy || st.last == self.frame {
                    continue; // got points this frame: positive evidence wins
                }
                let (x, y) = ((cx as f32 + 0.5) * self.p.res, (cy as f32 + 0.5) * self.p.res);
                if let Some((meas, exp)) = probe(x, y, st.ztop) {
                    let margin = 0.25 + 0.03 * exp * exp; // stereo depth noise grows with depth^2
                    if meas > exp + margin {
                        let st = &mut self.store[s];
                        st.seen_through += 1;
                        if st.seen_through >= self.p.clear_hits {
                            st.kx = i32::MIN; // forget the cell; it refills from the next points
                            st.dynamic = false;
                            st.seen_through = 0;
                            self.forgotten.push((cx, cy));
                            cleared += 1;
                        }
                    }
                }
            }
        }
        cleared
    }

    /// Cells currently blocked by a moving object (window layout, same as `classes`).
    pub fn dynamic_mask(&self) -> Vec<bool> {
        self.class.iter().map(|&c| c == Cell::Dynamic).collect()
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
        for i in 0..n * n {
            self.ground_raw[i] = if self.zmin[i].is_nan() || a[i] <= -BIG * 0.5 { f32::NAN } else { a[i] };
        }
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
                        let gr0 = &self.ground_raw;
                        let jump = [gr0[i - 1], gr0[i + 1], gr0[i - n], gr0[i + n]]
                            .iter()
                            .filter(|v| !v.is_nan())
                            .fold(0.0f32, |acc, &v| acc.max((v - gr0[i]).abs()));
                        bad_slope = m > slope_max || (cxx.max(cyy) > dslope_max && jump > self.p.bump_min_dz_m);
                    }
                }
                let cls = if self.step[i] > self.p.step_max_m {
                    Cell::Step
                } else if bad_slope {
                    Cell::Slope
                } else {
                    Cell::Free
                };
                let s = self.slot(self.wx0 + c as i32, self.wy0 + (n - 1 - r) as i32);
                let (frame, dfb, ttl) = (self.frame, self.p.dyn_free_before, self.p.dyn_ttl_frames);
                let st = &mut self.store[s];
                self.class[i] = match cls {
                    Cell::Step => {
                        if st.free_n >= dfb {
                            st.dynamic = true; // was free ground, now blocked: something moved in
                        }
                        st.free_n = 0;
                        if st.dynamic && frame - st.last > ttl {
                            // moving object without fresh points: forget the cell (its lowest point
                            // may be the object too), it refills from the next points
                            st.kx = i32::MIN;
                            self.forgotten.push((self.wx0 + c as i32, self.wy0 + (n - 1 - r) as i32));
                            self.step[i] = f32::NAN;
                            Cell::Unknown
                        } else if st.dynamic {
                            Cell::Dynamic
                        } else {
                            Cell::Step
                        }
                    }
                    other => {
                        if other == Cell::Free {
                            st.free_n = st.free_n.saturating_add(1);
                        }
                        st.dynamic = false;
                        other
                    }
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

    /// a person-sized box walks onto free ground: Dynamic while seen, cleared after it leaves view
    /// (ttl), and a static box seen from the start stays Step
    #[test]
    fn dynamic_object_appears_and_expires() {
        let mut m = TravMap::new(Params::default());
        let ground = |skip_box: bool, with_person: bool| {
            let mut pts = Vec::new();
            for ix in -60..60 {
                for iy in -60..60 {
                    let (x, y) = (ix as f32 * 0.025 + 0.0125, iy as f32 * 0.025 + 0.0125);
                    let person = (x - 1.0).abs() < 0.15 && y.abs() < 0.15;
                    if person && !with_person && skip_box {
                        continue; // person gone and nothing seen there (occluded / no texture)
                    }
                    let z = if person && with_person { 1.7 } else { 0.0 };
                    let static_box = (x + 1.0).abs() < 0.1 && y.abs() < 0.1;
                    pts.push([x, y, if static_box { 0.3 } else { z }]);
                }
            }
            pts
        };
        let idx = |m: &TravMap, x: f32, y: f32| {
            let (x0, y0) = m.window_origin();
            (m.n() - 1 - ((y - y0) / 0.05) as usize) * m.n() + ((x - x0) / 0.05) as usize
        };
        for _ in 0..5 {
            m.integrate(&ground(false, false), 0.0, 0.0);
            m.evaluate();
        }
        assert_eq!(m.classes()[idx(&m, 1.0, 0.0)], Cell::Free);
        assert_eq!(m.classes()[idx(&m, -1.0, 0.0)], Cell::Step);
        m.integrate(&ground(false, true), 0.0, 0.0);
        m.evaluate();
        assert_eq!(m.classes()[idx(&m, 1.0, 0.0)], Cell::Dynamic);
        assert!(m.dynamic_mask()[idx(&m, 1.0, 0.0)]);
        for _ in 0..20 {
            m.integrate(&ground(true, false), 0.0, 0.0);
            m.evaluate();
        }
        assert_eq!(m.classes()[idx(&m, 1.0, 0.0)], Cell::Unknown, "person should expire (unknown until seen again)");
        assert_eq!(m.classes()[idx(&m, -1.0, 0.0)], Cell::Step, "static box stays");
    }

    /// seen-through clearing removes a static obstacle the camera now sees past
    #[test]
    fn see_through_clears() {
        let mut m = TravMap::new(Params::default());
        let pts: Vec<[f32; 3]> = (-60..60)
            .flat_map(|ix| (-60..60).map(move |iy| (ix as f32 * 0.025 + 0.0125, iy as f32 * 0.025 + 0.0125)))
            .map(|(x, y)| [x, y, if (x - 1.0).abs() < 0.1 && y.abs() < 0.1 { 0.5 } else { 0.0 }])
            .collect();
        m.integrate(&pts, 0.0, 0.0);
        m.evaluate();
        let (x0, y0) = m.window_origin();
        let i = (m.n() - 1 - ((0.0 - y0) / 0.05) as usize) * m.n() + ((1.0 - x0) / 0.05) as usize;
        assert_eq!(m.classes()[i], Cell::Step);
        for _ in 0..2 {
            m.integrate(&[], 0.0, 0.0);
            // camera at the origin: every blocked cell is seen through (background 10 m away)
            m.clear_seen_through(|x, y, z| Some((10.0, (x * x + y * y + z * z).sqrt())));
            m.evaluate();
        }
        assert_eq!(m.classes()[i], Cell::Unknown);
    }

    /// a 3 cm bump with steep flanks passes (rule 1 gate), a 6 cm-per-cell drop edge does not
    #[test]
    fn small_bump_passes() {
        let mut p = Params::default();
        p.ground_window_m = 0.15; // keep the bump in the ground surface
        let mut m = TravMap::new(p);
        let mut pts = Vec::new();
        for ix in -60..60 {
            for iy in -60..60 {
                let (x, y) = (ix as f32 * 0.025 + 0.0125, iy as f32 * 0.025 + 0.0125);
                let z = if (x - 1.0).abs() < 0.3 { 0.03 * (1.0 - ((x - 1.0) / 0.3).abs()) } else { 0.0 };
                pts.push([x, y, z]);
            }
        }
        m.integrate(&pts, 0.0, 0.0);
        m.evaluate();
        let (x0, y0) = m.window_origin();
        let n = m.n();
        let idx = |x: f32, y: f32| (n - 1 - ((y - y0) / 0.05) as usize) * n + ((x - x0) / 0.05) as usize;
        for x in [0.75f32, 0.9, 1.0, 1.1, 1.25] {
            assert_eq!(m.classes()[idx(x, 0.0)], Cell::Free, "bump at x={x}");
        }
    }

    /// slope-change rule with the 4 cm gate: a 25 deg crest (2.3 cm per cell) passes, a 50 deg drop
    /// edge (6 cm per cell) blocks
    #[test]
    fn dslope_rule_at_crest() {
        for (deg, want) in [(25.0f32, Cell::Free), (50.0, Cell::Slope)] {
            let mut p = Params::default();
            p.slope_max_deg = 80.0; // isolate the slope-change rule
            let mut m = TravMap::new(p);
            let t = deg.to_radians().tan();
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
            let near = (0..4).map(|k| m.classes()[idx(0.42 + 0.05 * k as f32, 0.0)]).collect::<Vec<_>>();
            let got = if near.contains(&Cell::Slope) { Cell::Slope } else { Cell::Free };
            assert_eq!(got, want, "crest {deg} deg: {near:?}");
            assert_eq!(m.classes()[idx(-0.5, 0.0)], Cell::Free);
        }
    }
}
