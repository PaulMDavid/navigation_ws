//! World-fixed grid that keeps what the robot-centric window has classified, as
//! `nav_msgs/OccupancyGrid` values. One grid for Nav2 and for the phone's colours, so the two
//! can't disagree.
//!
//! Window cells that are known overwrite the mosaic. Unknown window cells leave it alone (the
//! window forgets old heights, the classification stays), except cells the window reports as
//! `forgotten`: the object there is gone, so they go back to unknown.

use crate::{Cell, TravMap};

pub const UNKNOWN: i8 = -1;
pub const FREE: i8 = 0;
/// slope or slope change over the limit (orange). Blocks, like everything >= this value.
pub const SLOPE: i8 = 50;
/// moving object (magenta)
pub const DYNAMIC: i8 = 75;
/// step over the limit (red)
pub const STEP: i8 = 100;

pub fn value(c: Cell) -> i8 {
    match c {
        Cell::Unknown => UNKNOWN,
        Cell::Free => FREE,
        Cell::Slope => SLOPE,
        Cell::Dynamic => DYNAMIC,
        Cell::Step => STEP,
    }
}

pub struct Mosaic {
    /// cells per side
    m: usize,
    /// world index of cell (0, 0) = lowest x, lowest y
    ox: i32,
    oy: i32,
    started: bool,
    /// row-major, row 0 = lowest y (OccupancyGrid order)
    data: Vec<i8>,
}

impl Mosaic {
    /// `m` cells per side; must be at least twice the window
    pub fn new(m: usize) -> Self {
        Self { m, ox: 0, oy: 0, started: false, data: vec![UNKNOWN; m * m] }
    }
    pub fn size(&self) -> usize {
        self.m
    }
    pub fn origin_cell(&self) -> (i32, i32) {
        (self.ox, self.oy)
    }
    pub fn data(&self) -> &[i8] {
        &self.data
    }
    pub fn clear(&mut self) {
        self.data.fill(UNKNOWN);
        self.started = false;
    }

    fn at(&self, cx: i32, cy: i32) -> Option<usize> {
        let (x, y, m) = (cx - self.ox, cy - self.oy, self.m as i32);
        (x >= 0 && y >= 0 && x < m && y < m).then(|| y as usize * self.m + x as usize)
    }

    /// Move the grid so that world cell (cx, cy) is in its middle; what stays inside is kept.
    fn recenter(&mut self, cx: i32, cy: i32) {
        let m = self.m as i32;
        let (nx, ny) = (cx - m / 2, cy - m / 2);
        let mut new = vec![UNKNOWN; self.m * self.m];
        for y in 0..m {
            for x in 0..m {
                if let Some(i) = self.at(nx + x, ny + y) {
                    new[y as usize * self.m + x as usize] = self.data[i];
                }
            }
        }
        self.data = new;
        (self.ox, self.oy) = (nx, ny);
    }

    /// Take over the window's result (call after `evaluate`).
    pub fn update(&mut self, w: &TravMap) {
        let n = w.n() as i32;
        let (wx, wy) = w.window_cell();
        let (cx, cy) = (wx + n / 2, wy + n / 2);
        let m = self.m as i32;
        if !self.started {
            (self.ox, self.oy) = (cx - m / 2, cy - m / 2);
            self.started = true;
        } else if wx < self.ox || wy < self.oy || wx + n > self.ox + m || wy + n > self.oy + m {
            self.recenter(cx, cy);
        }
        for &(x, y) in w.forgotten() {
            if let Some(i) = self.at(x, y) {
                self.data[i] = UNKNOWN;
            }
        }
        let cls = w.classes();
        for r in 0..n {
            let y = wy + n - 1 - r;
            for c in 0..n {
                let k = cls[(r * n + c) as usize];
                if k != Cell::Unknown {
                    if let Some(i) = self.at(wx + c, y) {
                        self.data[i] = value(k);
                    }
                }
            }
        }
    }

    /// The operator vouches for a channel straight ahead (the strip a standing rover's camera can't see):
    /// it starts `back` m behind (x, y) at `half_start` m to each side, keeps that width up to (x, y), then
    /// widens linearly to `half_end` at `ahead` m along `heading` (rad, map frame). Each line along the
    /// channel turns unknown cells free and stops at the first cell the camera has classified ahead of
    /// (x, y), so the channel ends where camera ground starts and never reaches past an obstacle. Not
    /// kept apart from camera data: later frames overwrite these cells like any other.
    /// Returns (cells made free, lines that reached known ground, lines), or None before the first frame.
    #[allow(clippy::too_many_arguments)]
    pub fn mark_free(&mut self, res: f32, x: f32, y: f32, heading: f32, back: f32, ahead: f32, half_start: f32, half_end: f32) -> Option<(usize, usize, usize)> {
        if !self.started {
            return None;
        }
        let (c, s) = (heading.cos(), heading.sin());
        let mut lines = 0;
        let step = res * 0.5;
        let half_max = half_start.max(half_end);
        let (mut made, mut joined) = (0, 0);
        let mut mine = std::collections::HashSet::new(); // cells this call made free
        let mut across = -half_max;
        while across <= half_max + 1e-6 {
            lines += 1;
            let mut along = -back;
            while along <= ahead + 1e-6 {
                let half = if along <= 0.0 || ahead <= 0.0 { half_start } else { half_start + (half_end - half_start) * along / ahead };
                if across.abs() <= half {
                    let (px, py) = (x + along * c - across * s, y + along * s + across * c);
                    let Some(i) = self.at((px / res).floor() as i32, (py / res).floor() as i32) else { break };
                    if self.data[i] == UNKNOWN {
                        self.data[i] = FREE;
                        mine.insert(i);
                        made += 1;
                    } else if along > 0.0 && !mine.contains(&i) {
                        // camera ground (free or not), or a channel marked before: the line ends here
                        joined += 1;
                        break;
                    } // under the body, seen cells keep their class and the line goes on
                }
                along += step;
            }
            across += step;
        }
        Some((made, joined, lines))
    }

    /// cells per value: free, slope, dynamic, step
    pub fn counts(&self) -> [usize; 4] {
        let mut n = [0; 4];
        for &v in &self.data {
            match v {
                FREE => n[0] += 1,
                SLOPE => n[1] += 1,
                DYNAMIC => n[2] += 1,
                STEP => n[3] += 1,
                _ => {}
            }
        }
        n
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Params;

    fn patch(x0: f32, x1: f32, box_at: Option<(f32, f32)>) -> Vec<[f32; 3]> {
        let mut pts = Vec::new();
        let mut x = x0 + 0.0125;
        while x < x1 {
            for iy in -60..60 {
                let y = iy as f32 * 0.025 + 0.0125;
                let b = box_at.is_some_and(|(bx, by)| (x - bx).abs() < 0.1 && (y - by).abs() < 0.1);
                pts.push([x, y, if b { 0.3 } else { 0.0 }]);
            }
            x += 0.025;
        }
        pts
    }
    fn get(m: &Mosaic, x: f32, y: f32) -> i8 {
        m.at((x / 0.05).floor() as i32, (y / 0.05).floor() as i32).map_or(99, |i| m.data[i])
    }

    /// what left the window stays, with the orientation of an OccupancyGrid; moving far recentres
    #[test]
    fn keeps_classes_and_recentres() {
        let mut t = TravMap::new(Params::default());
        let mut m = Mosaic::new(400); // 20 m
        t.integrate(&patch(-1.5, 1.5, Some((1.0, 0.5))), 0.0, 0.0);
        t.evaluate();
        m.update(&t);
        assert_eq!((get(&m, 1.0, 0.5), get(&m, 1.0, -0.5), get(&m, 3.0, 0.0)), (STEP, FREE, UNKNOWN));
        let o = m.origin_cell();
        for k in 1..=8 {
            let x = k as f32;
            t.integrate(&patch(x - 1.5, x + 1.5, Some((1.0, 0.5))), x, 0.0);
            t.evaluate();
            m.update(&t);
        }
        assert_ne!(m.origin_cell(), o, "8 m away the window no longer fits: recentred");
        assert_eq!((get(&m, 1.0, 0.5), get(&m, 8.0, 0.5)), (STEP, FREE));
    }

    /// the channel: body width behind the rover, widening ahead, filling only unknown cells, ending at
    /// camera ground and never past an obstacle; the camera overwrites it later
    #[test]
    fn mark_free_channel() {
        let mut t = TravMap::new(Params::default());
        let mut m = Mosaic::new(400);
        assert_eq!(m.mark_free(0.05, 0.0, 0.0, 0.0, 1.0, 2.0, 0.4, 1.0), None, "no grid before the first frame");
        // camera ground: x 1.5..3.0, a box at (1.6, 0.6)
        t.integrate(&patch(1.5, 3.0, Some((1.6, 0.6))), 0.0, 0.0);
        t.evaluate();
        m.update(&t);
        assert_eq!((get(&m, 1.0, 0.0), get(&m, 1.6, 0.6), get(&m, 1.8, 0.6)), (UNKNOWN, STEP, FREE));

        let (made, joined, lines) = m.mark_free(0.05, 0.0, 0.0, 0.0, 1.0, 2.0, 0.4, 1.0).unwrap();
        assert!(made > 0 && joined > 0 && joined <= lines);
        // body width behind, widening ahead
        assert_eq!((get(&m, -0.9, 0.35), get(&m, -0.9, 0.45), get(&m, 1.2, 0.75), get(&m, 0.2, 0.75)), (FREE, UNKNOWN, FREE, UNKNOWN));
        // nothing past the channel's end or behind its start
        assert_eq!((get(&m, -1.1, 0.0), get(&m, 0.0, 1.2)), (UNKNOWN, UNKNOWN));
        // camera classes stay: box red, seen ground untouched
        assert_eq!(get(&m, 1.6, 0.6), STEP);
        // an unknown hole behind the box (camera ground was cleared there) is not reached
        let mut m2 = Mosaic::new(400);
        t.integrate(&patch(1.5, 3.0, Some((1.6, 0.0))), 0.0, 0.0);
        t.evaluate();
        m2.update(&t);
        let i = m2.at((1.85f32 / 0.05).floor() as i32, 0).unwrap();
        m2.data[i] = UNKNOWN; // pretend the camera never saw (1.85, 0.0), behind the box
        m2.mark_free(0.05, 0.0, 0.0, 0.0, 1.0, 2.0, 0.4, 1.0).unwrap();
        assert_eq!((get(&m2, 1.0, 0.0), get(&m2, 1.85, 0.0)), (FREE, UNKNOWN));

        // the camera now sees a box inside the channel: the box wins
        t.integrate(&patch(-1.5, 1.5, Some((1.0, 0.0))), 0.0, 0.0);
        t.evaluate();
        m.update(&t);
        assert_eq!(get(&m, 1.0, 0.0), STEP);
    }

    /// a person that left is erased from the mosaic, an old static box is not
    #[test]
    fn forgotten_cells_are_erased() {
        let mut p = Params::default();
        p.keep_frames = 30;
        let mut t = TravMap::new(p);
        let mut m = Mosaic::new(400);
        let mut step = |pts: &[[f32; 3]], m: &mut Mosaic| {
            t.integrate(pts, 0.0, 0.0);
            t.evaluate();
            m.update(&t);
        };
        for _ in 0..5 {
            step(&patch(-1.5, 1.5, Some((-1.0, 0.0))), &mut m);
        }
        let mut person = patch(-1.5, 1.5, Some((-1.0, 0.0)));
        for q in person.iter_mut() {
            if (q[0] - 1.0).abs() < 0.1 && q[1].abs() < 0.1 {
                q[2] = 1.7;
            }
        }
        step(&person, &mut m);
        assert_eq!(get(&m, 1.0, 0.0), DYNAMIC);
        for _ in 0..50 {
            step(&[], &mut m);
        }
        assert_eq!(get(&m, 1.0, 0.0), UNKNOWN, "moving object timed out");
        assert_eq!(get(&m, -1.0, 0.0), STEP, "static box is only old");
    }
}
