//! Pose maths and depth-image projection for the live node. Camera frames are optical
//! (x right, y down, z forward); the map frame is gravity-aligned (z up).

pub type M3 = [[f32; 3]; 3];

#[inline]
pub fn mul(a: &M3, v: [f32; 3]) -> [f32; 3] {
    [0, 1, 2].map(|i| a[i][0] * v[0] + a[i][1] * v[1] + a[i][2] * v[2])
}

pub fn transpose(a: &M3) -> M3 {
    [0, 1, 2].map(|i| [0, 1, 2].map(|j| a[j][i]))
}

/// rotation matrix of a quaternion (x, y, z, w); normalizes it
pub fn quat_to_m3(q: [f64; 4]) -> M3 {
    let n = q.iter().map(|v| v * v).sum::<f64>().sqrt();
    let [x, y, z, w] = q.map(|v| v / n);
    [
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
    ]
    .map(|r| r.map(|v| v as f32))
}

/// Stamped pose of the camera in the map frame.
#[derive(Clone, Copy, Debug)]
pub struct Pose {
    /// ns
    pub t: i64,
    pub p: [f64; 3],
    /// x, y, z, w
    pub q: [f64; 4],
}

impl Pose {
    pub fn is_finite(&self) -> bool {
        let n: f64 = self.q.iter().map(|v| v * v).sum();
        self.p.iter().all(|v| v.is_finite()) && n.is_finite() && (n - 1.0).abs() < 0.05
    }
    /// linear in position, normalized-linear in rotation (fine for < 100 ms gaps)
    pub fn lerp(a: &Pose, b: &Pose, t: i64) -> Pose {
        if b.t <= a.t {
            return *a;
        }
        let k = (t - a.t) as f64 / (b.t - a.t) as f64;
        let dot: f64 = (0..4).map(|i| a.q[i] * b.q[i]).sum();
        let s = if dot < 0.0 { -1.0 } else { 1.0 };
        let mut q = [0.0; 4];
        for i in 0..4 {
            q[i] = (1.0 - k) * a.q[i] + k * s * b.q[i];
        }
        let n = q.iter().map(|v| v * v).sum::<f64>().sqrt();
        Pose { t, p: [0, 1, 2].map(|i| (1.0 - k) * a.p[i] + k * b.p[i]), q: q.map(|v| v / n) }
    }
}

/// What to do with a depth image of time `t`, given the poses received so far (oldest first).
#[derive(Debug)]
pub enum Match {
    Pose(Pose),
    /// no pose at or after `t` yet
    Wait,
    /// the poses around `t` are too far apart, or all newer
    Never,
}

pub fn pose_at(buf: &std::collections::VecDeque<Pose>, t: i64, max_gap_ns: i64) -> Match {
    let Some(i) = buf.iter().position(|p| p.t >= t) else { return Match::Wait };
    if buf[i].t == t {
        return Match::Pose(buf[i]);
    }
    if i == 0 || buf[i].t - buf[i - 1].t > max_gap_ns {
        return Match::Never;
    }
    Match::Pose(Pose::lerp(&buf[i - 1], &buf[i], t))
}

#[derive(Clone, Copy, Debug)]
pub struct Intrinsics {
    pub fx: f32,
    pub fy: f32,
    pub cx: f32,
    pub cy: f32,
}

/// A depth image in metres along the optical axis; <= 0 or non-finite = no depth.
pub struct Depth<'a> {
    pub w: usize,
    pub h: usize,
    /// bytes per row
    pub step: usize,
    pub data: &'a [u8],
    pub fmt: DepthFmt,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum DepthFmt {
    /// 32FC1, metres, little endian
    F32,
    /// 16UC1, millimetres, little endian
    U16,
}

impl Depth<'_> {
    pub fn valid(&self) -> bool {
        let px = if self.fmt == DepthFmt::F32 { 4 } else { 2 };
        self.w > 0 && self.h > 0 && self.step >= self.w * px && self.data.len() >= self.step * self.h
    }
    #[inline]
    pub fn at(&self, u: usize, v: usize) -> f32 {
        match self.fmt {
            DepthFmt::F32 => {
                let i = v * self.step + u * 4;
                f32::from_le_bytes([self.data[i], self.data[i + 1], self.data[i + 2], self.data[i + 3]])
            }
            DepthFmt::U16 => {
                let i = v * self.step + u * 2;
                u16::from_le_bytes([self.data[i], self.data[i + 1]]) as f32 * 1e-3
            }
        }
    }
}

pub struct Range {
    pub min: f32,
    pub max: f32,
    /// use every n-th pixel
    pub stride: usize,
    /// points higher than this over the camera are dropped (branches don't block a low rover)
    pub max_above_cam: f32,
}

/// Depth pixels -> map-frame points, into `out`. Returns how many sampled pixels had a depth at all.
pub fn project(d: &Depth, k: &Intrinsics, r: &Range, rot: &M3, t: [f32; 3], out: &mut Vec<[f32; 3]>) -> usize {
    out.clear();
    let mut with_depth = 0;
    for v in (0..d.h).step_by(r.stride) {
        for u in (0..d.w).step_by(r.stride) {
            let z = d.at(u, v);
            if !(z.is_finite() && z > 0.0) {
                continue;
            }
            with_depth += 1;
            if z < r.min || z > r.max {
                continue;
            }
            let p = mul(rot, [(u as f32 - k.cx) * z / k.fx, (v as f32 - k.cy) * z / k.fy, z]);
            if p[2] > r.max_above_cam {
                continue;
            }
            out.push([p[0] + t[0], p[1] + t[1], p[2] + t[2]]);
        }
    }
    with_depth
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::VecDeque;

    /// optical -> map for a camera looking along +x, level
    const LOOK_X: [f64; 4] = [-0.5, 0.5, -0.5, 0.5];

    #[test]
    fn optical_axes() {
        let r = quat_to_m3(LOOK_X);
        let near = |a: [f32; 3], b: [f32; 3]| (0..3).all(|i| (a[i] - b[i]).abs() < 1e-5);
        assert!(near(mul(&r, [0.0, 0.0, 1.0]), [1.0, 0.0, 0.0])); // forward = +x
        assert!(near(mul(&r, [1.0, 0.0, 0.0]), [0.0, -1.0, 0.0])); // image right = -y
        assert!(near(mul(&r, [0.0, 1.0, 0.0]), [0.0, 0.0, -1.0])); // image down = -z
    }

    #[test]
    fn pose_matching() {
        let p = |t: i64, x: f64| Pose { t, p: [x, 0.0, 0.0], q: LOOK_X };
        let buf: VecDeque<Pose> = [p(100, 0.0), p(200, 1.0), p(900, 2.0)].into();
        assert!(matches!(pose_at(&buf, 200, 150), Match::Pose(q) if q.p[0] == 1.0));
        assert!(matches!(pose_at(&buf, 150, 150), Match::Pose(q) if (q.p[0] - 0.5).abs() < 1e-9));
        assert!(matches!(pose_at(&buf, 500, 150), Match::Never)); // gap too long
        assert!(matches!(pose_at(&buf, 50, 150), Match::Never)); // before the first pose
        assert!(matches!(pose_at(&buf, 950, 150), Match::Wait));
    }

    #[test]
    fn projection_f32_and_u16() {
        let k = Intrinsics { fx: 10.0, fy: 10.0, cx: 1.0, cy: 1.0 };
        let r = Range { min: 0.5, max: 4.0, stride: 1, max_above_cam: 0.5 };
        let rot = quat_to_m3(LOOK_X);
        let f: Vec<u8> = [f32::NAN, 2.0, 9.0, 2.0, 2.0, 0.0].iter().flat_map(|v| v.to_le_bytes()).collect();
        let d = Depth { w: 3, h: 2, step: 12, data: &f, fmt: DepthFmt::F32 };
        assert!(d.valid());
        let mut out = Vec::new();
        assert_eq!(project(&d, &k, &r, &rot, [10.0, 0.0, 0.5], &mut out), 4);
        assert_eq!(out.len(), 3); // 9 m is out of range
        assert!((out[0][0] - 12.0).abs() < 1e-4 && out[0][1].abs() < 1e-4 && (out[0][2] - 0.7).abs() < 1e-4);
        let u: Vec<u8> = [0u16, 2000, 9000, 2000, 2000, 0].iter().flat_map(|v| v.to_le_bytes()).collect();
        let d = Depth { w: 3, h: 2, step: 6, data: &u, fmt: DepthFmt::U16 };
        let mut out2 = Vec::new();
        project(&d, &k, &r, &rot, [10.0, 0.0, 0.5], &mut out2);
        assert_eq!(out, out2);
        assert!(!Depth { w: 3, h: 3, step: 6, data: &u, fmt: DepthFmt::U16 }.valid());
    }
}
