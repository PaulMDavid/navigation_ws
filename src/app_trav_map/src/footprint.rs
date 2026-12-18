//! Four-wheel footprint check on the trav_map layers, per cell and heading.
//!
//! A pose (cell, heading) passes when:
//! * wheels: under each of the 4 wheel patches, no object sticks up more than `wheel_step_max_m`
//!   above the local ground (the wheels climb that), and the ground doesn't drop more than
//!   `wheel_step_max_m` (kerb base, pit) — "relief" = highest ground within `relief_window_m` minus
//!   the ground here;
//! * belly: inside the chassis rectangle, no object higher than `belly_clear_m` above the local
//!   ground (conservative: the suspension can sit as low as 5 cm);
//! * tilt: the plane through the 4 wheel ground heights has roll and pitch <= `tilt_max_deg`.
//!
//! All max-over-area queries are max filters computed once per evaluation: one square filter for the
//! wheel patches (heading independent), one rotated-rectangle filter per belly heading (a rectangle
//! is symmetric under 180 deg, so `n_headings / 2` of them). Each pose is then a handful of lookups.
//! Output per cell: a heading bitmask (bit h = heading h*360/n_headings deg passes) and a class
//! (free if any heading passes, blocked if every heading with known wheels fails, else unknown).

use crate::TravMap;
use std::time::Instant;

#[derive(Clone, Debug)]
pub struct Footprint {
    /// wheel contact centres in the body frame (x fwd, y left), metres: fl, fr, rl, rr
    pub wheels: [[f32; 2]; 4],
    /// half size of the square searched under a wheel (wheel width 0.10 m + contact length + 1 cell)
    pub wheel_half_m: f32,
    pub wheel_step_max_m: f32,
    pub relief_window_m: f32,
    /// belly rectangle half extents (x, y) in the body frame, centred on the body origin
    pub belly_half: [f32; 2],
    pub belly_clear_m: f32,
    pub tilt_max_deg: f32,
    /// headings evaluated over 360 deg (even, <= 32)
    pub n_headings: usize,
}

impl Default for Footprint {
    /// Morpheus geometry from the URDF + meshes (2026-11-29): wheelbase 1.07 m, track 0.62 m,
    /// wheel r 0.125 / width 0.10 m, chassis mesh 0.73 x 0.54 m.
    fn default() -> Self {
        Self {
            wheels: [[0.534, 0.31], [0.534, -0.31], [-0.534, 0.31], [-0.534, -0.31]],
            wheel_half_m: 0.075,
            wheel_step_max_m: 0.05,
            relief_window_m: 0.25,
            belly_half: [0.366, 0.27],
            belly_clear_m: 0.05,
            tilt_max_deg: 20.0,
            n_headings: 16,
        }
    }
}

#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pass {
    Unknown = 0,
    Free = 1,
    Blocked = 2,
}

pub struct FootprintMap {
    pub cfg: Footprint,
    n: usize,
    res: f32,
    wheel_obst: Vec<f32>,       // max step under a wheel patch centred here
    wheel_relief: Vec<f32>,     // max relief under a wheel patch centred here
    belly: Vec<Vec<f32>>,       // per belly heading: max step inside the rectangle centred here
    pub headings: Vec<u32>,     // per cell: bit h = heading h passes
    pub class: Vec<Pass>,
    tmp: Vec<f32>,
    tmp2: Vec<f32>,
    pub ms: f64,
}

impl FootprintMap {
    pub fn new(cfg: Footprint, n: usize, res: f32) -> Self {
        assert!(cfg.n_headings % 2 == 0 && cfg.n_headings <= 32);
        let nn = n * n;
        Self {
            belly: vec![vec![0.0; nn]; cfg.n_headings / 2],
            cfg,
            n,
            res,
            wheel_obst: vec![0.0; nn],
            wheel_relief: vec![0.0; nn],
            headings: vec![0; nn],
            class: vec![Pass::Unknown; nn],
            tmp: vec![0.0; nn],
            tmp2: vec![0.0; nn],
            ms: 0.0,
        }
    }

    pub fn evaluate(&mut self, map: &TravMap) {
        let t0 = Instant::now();
        let (n, res) = (self.n, self.res);
        assert_eq!(map.n(), n);
        let ground = map.ground();
        // object height above the local ground; unknown / nothing = 0 (no evidence of an obstacle)
        let obst: Vec<f32> = map.step().iter().map(|&s| if s.is_nan() { 0.0 } else { s.max(0.0) }).collect();
        // relief: highest ground nearby minus ground here (kerb base, pit); unknown ground = 0
        let kr = odd((self.cfg.relief_window_m / res).round() as usize);
        let mut g: Vec<f32> = ground.iter().map(|&z| if z.is_nan() { f32::NEG_INFINITY } else { z }).collect();
        max_filter_rect(&mut g, &mut self.tmp, n, kr, kr);
        let relief: Vec<f32> = (0..n * n)
            .map(|i| if ground[i].is_nan() || !g[i].is_finite() { 0.0 } else { g[i] - ground[i] })
            .collect();
        // wheel patches: square max filters (heading independent)
        let kw = odd((2.0 * self.cfg.wheel_half_m / res).round() as usize);
        self.wheel_obst.copy_from_slice(&obst);
        max_filter_rect(&mut self.wheel_obst, &mut self.tmp, n, kw, kw);
        self.wheel_relief.copy_from_slice(&relief);
        max_filter_rect(&mut self.wheel_relief, &mut self.tmp, n, kw, kw);
        // belly: rotate the obstacle layer by -theta, axis-aligned rectangle max, rotate back
        let (bx, by) = (
            odd((2.0 * self.cfg.belly_half[0] / res).round() as usize + 1),
            odd((2.0 * self.cfg.belly_half[1] / res).round() as usize + 1),
        );
        let nb = self.cfg.n_headings / 2;
        for h in 0..nb {
            let th = h as f32 * std::f32::consts::PI / nb as f32;
            rotate_nn(&obst, &mut self.tmp2, n, -th, 0.0);
            // in the rotated grid the body x axis is along columns (image x), y along rows
            max_filter_rect(&mut self.tmp2, &mut self.tmp, n, bx, by);
            let mut out = std::mem::take(&mut self.belly[h]);
            rotate_nn(&self.tmp2, &mut out, n, th, 0.0);
            self.belly[h] = out;
        }
        // per pose
        let nh = self.cfg.n_headings;
        let tilt_max = self.cfg.tilt_max_deg.to_radians().tan();
        let wb = self.cfg.wheels[0][0] - self.cfg.wheels[2][0];
        let tr = self.cfg.wheels[0][1] - self.cfg.wheels[1][1];
        // integer cell offsets of the wheels per heading (row up = +y)
        let offs: Vec<[(isize, isize); 4]> = (0..nh)
            .map(|h| {
                let th = h as f32 * std::f32::consts::TAU / nh as f32;
                let (c, s) = (th.cos(), th.sin());
                self.cfg.wheels.map(|[x, y]| {
                    let (wx, wy) = (c * x - s * y, s * x + c * y);
                    (-(wy / res).round() as isize, (wx / res).round() as isize)
                })
            })
            .collect();
        for r in 0..n {
            for c in 0..n {
                let i = r * n + c;
                let mut bits = 0u32;
                let mut any_known = false;
                for h in 0..nh {
                    let mut gz = [0f32; 4];
                    let mut ok = true;
                    let mut known = true;
                    for (k, &(dr, dc)) in offs[h].iter().enumerate() {
                        let (rr, cc) = (r as isize + dr, c as isize + dc);
                        if rr < 0 || cc < 0 || rr >= n as isize || cc >= n as isize {
                            known = false;
                            break;
                        }
                        let j = rr as usize * n + cc as usize;
                        if ground[j].is_nan() {
                            known = false;
                            break;
                        }
                        gz[k] = ground[j];
                        if self.wheel_obst[j] > self.cfg.wheel_step_max_m || self.wheel_relief[j] > self.cfg.wheel_step_max_m {
                            ok = false;
                        }
                    }
                    if !known {
                        continue;
                    }
                    any_known = true;
                    if !ok || self.belly[h % nb][i] > self.cfg.belly_clear_m {
                        continue;
                    }
                    let pitch = ((gz[0] + gz[1]) - (gz[2] + gz[3])) / (2.0 * wb);
                    let roll = ((gz[0] + gz[2]) - (gz[1] + gz[3])) / (2.0 * tr);
                    if pitch.abs() <= tilt_max && roll.abs() <= tilt_max {
                        bits |= 1 << h;
                    }
                }
                self.headings[i] = bits;
                self.class[i] = if bits != 0 {
                    Pass::Free
                } else if any_known {
                    Pass::Blocked
                } else {
                    Pass::Unknown
                };
            }
        }
        self.ms = t0.elapsed().as_secs_f64() * 1e3;
    }
}

fn odd(k: usize) -> usize {
    k.max(1) | 1
}

/// out[p] = a[R(theta) p] about the grid centre, nearest neighbour; outside = 0 (no obstacle).
fn rotate_nn(a: &[f32], out: &mut [f32], n: usize, theta: f32, fill: f32) {
    let (s, c) = theta.sin_cos();
    let h = (n as f32 - 1.0) / 2.0;
    for r in 0..n {
        let y = h - r as f32; // row up = +y
        for col in 0..n {
            let x = col as f32 - h;
            let (sx, sy) = (c * x - s * y, s * x + c * y);
            let (sc, sr) = ((sx + h).round(), (h - sy).round());
            out[r * n + col] = if sc < 0.0 || sr < 0.0 || sc >= n as f32 || sr >= n as f32 {
                fill
            } else {
                a[sr as usize * n + sc as usize]
            };
        }
    }
}

/// In-place max filter with a kx (columns) x ky (rows) window, both odd. van Herk / Gil-Werman:
/// O(1) per cell independent of the window size.
pub(crate) fn max_filter_rect(a: &mut [f32], tmp: &mut [f32], n: usize, kx: usize, ky: usize) {
    let mut line = vec![0f32; n];
    let mut out = vec![0f32; n];
    for r in 0..n {
        line.copy_from_slice(&a[r * n..(r + 1) * n]);
        vanherk_max(&line, &mut out, kx);
        tmp[r * n..(r + 1) * n].copy_from_slice(&out);
    }
    for c in 0..n {
        for r in 0..n {
            line[r] = tmp[r * n + c];
        }
        vanherk_max(&line, &mut out, ky);
        for r in 0..n {
            a[r * n + c] = out[r];
        }
    }
}

/// 1D centred max over a window of k (odd); edges see a shorter window.
fn vanherk_max(x: &[f32], y: &mut [f32], k: usize) {
    let n = x.len();
    let h = k / 2;
    if k <= 1 {
        y.copy_from_slice(x);
        return;
    }
    // pad with -inf so the blocks line up
    let m = n + 2 * h;
    let blocks = m.div_ceil(k);
    let len = blocks * k;
    let px: Vec<f32> = (0..len)
        .map(|i| if i >= h && i < h + n { x[i - h] } else { f32::NEG_INFINITY })
        .collect();
    let mut g = vec![0f32; len];
    let mut hh = vec![0f32; len];
    for b in 0..blocks {
        let s = b * k;
        g[s] = px[s];
        for i in s + 1..s + k {
            g[i] = g[i - 1].max(px[i]);
        }
        hh[s + k - 1] = px[s + k - 1];
        for i in (s..s + k - 1).rev() {
            hh[i] = hh[i + 1].max(px[i]);
        }
    }
    // window [i, i+k-1] in padded coords = centred window of x[i]
    for i in 0..n {
        y[i] = hh[i].max(g[i + k - 1]);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Params, TravMap};

    fn flat_with(rocks: &[(f32, f32, f32, f32)], ramp_roll: f32) -> TravMap {
        // rocks: (x, y, half size, height)
        let mut m = TravMap::new(Params::default());
        let mut pts = Vec::new();
        for ix in -110..110 {
            for iy in -110..110 {
                let (x, y) = (ix as f32 * 0.025 + 0.0125, iy as f32 * 0.025 + 0.0125);
                let mut z = y * ramp_roll;
                for &(rx, ry, hs, hz) in rocks {
                    if (x - rx).abs() < hs && (y - ry).abs() < hs {
                        z += hz;
                    }
                }
                pts.push([x, y, z]);
            }
        }
        m.integrate(&pts, 0.0, 0.0);
        m.evaluate();
        m
    }
    fn centre_bits(m: &TravMap) -> (u32, Pass) {
        let mut f = FootprintMap::new(Footprint::default(), m.n(), 0.05);
        f.evaluate(m);
        let (x0, y0) = m.window_origin();
        let n = m.n();
        let i = (n - 1 - ((0.01 - y0) / 0.05) as usize) * n + ((0.01 - x0) / 0.05) as usize;
        (f.headings[i], f.class[i])
    }

    #[test]
    fn flat_ground_all_headings_pass() {
        let (bits, cls) = centre_bits(&flat_with(&[], 0.0));
        assert_eq!(bits, 0xFFFF, "{bits:016b}");
        assert_eq!(cls, Pass::Free);
    }

    #[test]
    fn rock_under_belly() {
        // 8 cm rock (> 5 cm clearance) under the belly blocks every heading; 4 cm passes
        assert_eq!(centre_bits(&flat_with(&[(0.0, 0.0, 0.08, 0.08)], 0.0)).0, 0);
        assert_eq!(centre_bits(&flat_with(&[(0.0, 0.0, 0.08, 0.04)], 0.0)).0, 0xFFFF);
    }

    #[test]
    fn rock_under_front_left_wheel() {
        // rock outside the belly, under the fl wheel at heading 0: 4 cm passes, 8 cm blocks heading 0
        let (b4, _) = centre_bits(&flat_with(&[(0.534, 0.33, 0.04, 0.04)], 0.0));
        assert!(b4 & 1 == 1, "4 cm under wheel should pass: {b4:016b}");
        let (b8, cls) = centre_bits(&flat_with(&[(0.534, 0.33, 0.04, 0.08)], 0.0));
        assert!(b8 & 1 == 0, "8 cm under wheel should block heading 0: {b8:016b}");
        assert_eq!(cls, Pass::Free, "some other heading misses the rock");
    }

    #[test]
    fn roll_limit() {
        // 15 deg side slope: every heading passes. 25 deg: across (0/180) rolls 25, along (90/270)
        // pitches 25 -> blocked; diagonals see ~18 deg roll + ~18 deg pitch -> allowed
        assert_eq!(centre_bits(&flat_with(&[], 15f32.to_radians().tan())).0, 0xFFFF);
        let (b, _) = centre_bits(&flat_with(&[], 25f32.to_radians().tan()));
        for h in [0, 4, 8, 12] {
            assert!(b & (1 << h) == 0, "heading {h} should block: {b:016b}");
        }
        for h in [2, 6, 10, 14] {
            assert!(b & (1 << h) != 0, "diagonal heading {h} should pass: {b:016b}");
        }
    }

    #[test]
    fn vanherk_matches_naive() {
        let x: Vec<f32> = (0..37).map(|i| ((i * 7919) % 23) as f32).collect();
        for k in [1, 3, 5, 9, 15] {
            let mut y = vec![0.0; x.len()];
            vanherk_max(&x, &mut y, k);
            for i in 0..x.len() {
                let lo = i.saturating_sub(k / 2);
                let hi = (i + k / 2).min(x.len() - 1);
                let want = x[lo..=hi].iter().cloned().fold(f32::NEG_INFINITY, f32::max);
                assert_eq!(y[i], want, "k={k} i={i}");
            }
        }
    }
}
