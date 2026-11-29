//! Offline traversability test: precomputed half-res stereo disparity (disparity.py) + cuVSLAM poses
//! (frames.csv from the rover_vio cuVSLAM runner) -> trav_map -> video (camera view with blocked
//! points tinted, top-down map around the rover) + per-stage timings.
//!
//! trav_map_offline <disp_dir> <cuvslam_frames.csv> <out.mp4> [key=value ...]
//! keys: max_range (4.0 m), min_range (0.5 m), stride (2 px), max_above_cam (0.5 m), fps (30)

use ab_glyph::{FontVec, PxScale};
use image::{ImageReader, Rgb, RgbImage};
use imageproc::drawing::{draw_filled_circle_mut, draw_line_segment_mut, draw_text_mut};
use std::collections::HashMap;
use std::io::Write;
use std::process::{Command, Stdio};
use std::time::Instant;
use trav_map::footprint::{Footprint, FootprintMap, Pass};
use trav_map::{Cell, Params, TravMap};

type M3 = [[f32; 3]; 3];

fn mul(a: &M3, v: [f32; 3]) -> [f32; 3] {
    [0, 1, 2].map(|i| a[i][0] * v[0] + a[i][1] * v[1] + a[i][2] * v[2])
}
fn mmul(a: &M3, b: &M3) -> M3 {
    let mut o = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            o[i][j] = (0..3).map(|k| a[i][k] * b[k][j]).sum();
        }
    }
    o
}
fn quat(qx: f32, qy: f32, qz: f32, qw: f32) -> M3 {
    let (x, y, z, w) = (qx, qy, qz, qw);
    [
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
    ]
}
/// rotation taking unit vector a onto unit vector b (Rodrigues)
fn align(a: [f32; 3], b: [f32; 3]) -> M3 {
    let v = [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
    let c = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let k = 1.0 / (1.0 + c);
    let vx: M3 = [[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]];
    let vx2 = mmul(&vx, &vx);
    let mut r = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            r[i][j] = (i == j) as i32 as f32 + vx[i][j] + vx2[i][j] * k;
        }
    }
    r
}
fn norm(v: [f32; 3]) -> [f32; 3] {
    let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    v.map(|x| x / l)
}

struct Pose {
    r: M3,
    t: [f32; 3],
    g: Option<[f32; 3]>,
    ok: bool,
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.len() < 4 {
        eprintln!("usage: trav_map_offline <disp_dir> <frames.csv> <out.mp4> [key=value ...]");
        std::process::exit(2);
    }
    let (disp_dir, frames_csv, out) = (&args[1], &args[2], &args[3]);
    let kv: HashMap<String, f32> = args[4..]
        .iter()
        .filter_map(|a| a.split_once('=').map(|(k, v)| (k.to_string(), v.parse().expect("number"))))
        .collect();
    let get = |k: &str, d: f32| *kv.get(k).unwrap_or(&d);
    let (max_range, min_range) = (get("max_range", 4.0), get("min_range", 0.5));
    let stride = get("stride", 2.0) as u32;
    let max_above_cam = get("max_above_cam", 0.5);
    let fps = get("fps", 30.0);

    // half-res rectified intrinsics (pyrDown of 960x540 ZED rect), baseline from calib.yaml
    let (f, cx, cy, base) = (540.1238 / 2.0, (482.619 + 0.5) / 2.0 - 0.5, (288.084 + 0.5) / 2.0 - 0.5, 0.11978f32);
    // rig (ZED IMU) <- left camera, nominal ZED layout (calib.yaml T_imu_cam)
    let r_rc: M3 = [[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]];
    let t_rc = [-0.01f32, 0.0599, 0.0];

    // cuVSLAM poses: t, ok, tx..qw, track_ms, n_obs, gx, gy, gz (world_from_rig, gravity in rig)
    let mut poses: HashMap<String, Pose> = HashMap::new();
    let mut g_sum = [0.0f32; 3];
    let mut g_n = 0;
    for line in std::fs::read_to_string(frames_csv).expect("frames.csv").lines().skip(1) {
        let c: Vec<&str> = line.split(',').collect();
        let p = |i: usize| c[i].parse::<f32>().unwrap_or(f32::NAN);
        let ok = c[1] == "1";
        let r = quat(p(5), p(6), p(7), p(8));
        let g = if c.len() > 13 && !c[11].is_empty() { Some([p(11), p(12), p(13)]) } else { None };
        if let (true, Some(gr)) = (ok, g) {
            if g_n < 200 {
                let gw = mul(&r, gr);
                for i in 0..3 {
                    g_sum[i] += gw[i];
                }
                g_n += 1;
            }
        }
        poses.insert(c[0].to_string(), Pose { r, t: [p(2), p(3), p(4)], g, ok });
    }
    // level the cuVSLAM world (= first rig pose, tilted with the camera) with the measured gravity
    let r_lv = align(norm(g_sum), [0.0, 0.0, -1.0]);
    let tilt = (-norm(g_sum)[2]).acos().to_degrees();
    eprintln!("levelling: world tilt {tilt:.1} deg from {g_n} gravity samples");

    let font = FontVec::try_from_vec(std::fs::read("/usr/share/fonts/liberation/LiberationMono-Regular.ttf").unwrap()).unwrap();
    let mut map = TravMap::new(Params::default());
    let fp_view = get("footprint", 1.0) > 0.5; // 1: colour the map by the 4-wheel footprint check
    let mut fp = FootprintMap::new(Footprint::default(), map.n(), map.params().res);
    let n = map.n();
    let (w_img, h_img, cell_px) = (1600u32, 800u32, 5u32);
    let mut ff = Command::new("ffmpeg")
        .args(["-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", &format!("{w_img}x{h_img}")])
        .args(["-r", &fps.to_string(), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20", out])
        .stdin(Stdio::piped())
        .spawn()
        .expect("ffmpeg");
    let mut stdin = ff.stdin.take().unwrap();

    let stamps: Vec<String> =
        std::fs::read_to_string(format!("{disp_dir}/frames.txt")).unwrap().lines().map(String::from).collect();
    let t_first: i64 = stamps[0].parse().unwrap();
    let mut trail: Vec<(f32, f32)> = Vec::new();
    let mut tim = Vec::new(); // (points_ms, insert, ground, rules, n_pts)
    let mut pts: Vec<[f32; 3]> = Vec::with_capacity(40_000);
    let mut pix: Vec<(u32, u32)> = Vec::with_capacity(40_000);
    for st in &stamps {
        let Some(pose) = poses.get(st) else { continue };
        if !pose.ok {
            continue;
        }
        let disp = ImageReader::open(format!("{disp_dir}/disp/{st}.png")).unwrap().decode().unwrap().into_luma16();
        // colour frame from the bag if colour_frames.py was run, else the grey sequence frame
        let rgb_path = format!("{disp_dir}/left_rgb/{st}.png");
        let left = if std::path::Path::new(&rgb_path).exists() {
            ImageReader::open(rgb_path).unwrap().decode().unwrap().into_rgb8()
        } else {
            ImageReader::open(format!("{disp_dir}/left/{st}.png")).unwrap().decode().unwrap().into_rgb8()
        };
        let t0 = Instant::now();
        let r_lw = mmul(&r_lv, &pose.r);
        let r_lc = mmul(&r_lw, &r_rc);
        let t_wc = mul(&pose.r, t_rc);
        let t_lc = mul(&r_lv, [pose.t[0] + t_wc[0], pose.t[1] + t_wc[1], pose.t[2] + t_wc[2]]);
        pts.clear();
        pix.clear();
        let (wd, hd) = disp.dimensions();
        for v in (0..hd).step_by(stride as usize) {
            for u in (0..wd).step_by(stride as usize) {
                let d = disp.get_pixel(u, v)[0] as f32 / 16.0;
                if d <= 0.0 {
                    continue;
                }
                let z = f * base / d;
                if z < min_range || z > max_range {
                    continue;
                }
                let pc = [(u as f32 - cx) * z / f, (v as f32 - cy) * z / f, z];
                let pl = mul(&r_lc, pc);
                if pl[2] > max_above_cam {
                    continue; // branches / overhangs well above the camera don't block a low rover
                }
                pts.push([pl[0] + t_lc[0], pl[1] + t_lc[1], pl[2] + t_lc[2]]);
                pix.push((u, v));
            }
        }
        let pts_ms = t0.elapsed().as_secs_f64() * 1e3;
        let robot = mul(&r_lv, pose.t);
        map.integrate(&pts, robot[0], robot[1]);
        // negative evidence: blocked cells the camera now sees past get cleared
        let tc = Instant::now();
        let r_cl = [0, 1, 2].map(|i| [0, 1, 2].map(|j| r_lc[j][i])); // camera <- level
        let (wd0, hd0) = disp.dimensions();
        let cleared = map.clear_seen_through(|x, y, z| {
            let d = [x - t_lc[0], y - t_lc[1], z - t_lc[2]];
            let pc = mul(&r_cl, d);
            if pc[2] < min_range || pc[2] > max_range {
                return None;
            }
            let (u, v) = (f * pc[0] / pc[2] + cx, f * pc[1] / pc[2] + cy);
            if u < 0.0 || v < 0.0 || u >= wd0 as f32 || v >= hd0 as f32 {
                return None;
            }
            let dm = disp.get_pixel(u as u32, v as u32)[0] as f32 / 16.0;
            if dm <= 0.0 {
                return None; // no depth there (no texture): no evidence either way
            }
            Some((f * base / dm, pc[2]))
        });
        let clear_ms = tc.elapsed().as_secs_f64() * 1e3;
        map.evaluate();
        fp.evaluate(&map);
        let tm = map.timing;
        tim.push((pts_ms, tm.insert_ms + clear_ms, tm.ground_ms, tm.rules_ms + fp.ms, pts.len()));
        trail.push((robot[0], robot[1]));

        // ---------- render ----------
        let mut img = RgbImage::from_pixel(w_img, h_img, Rgb([18, 18, 20]));
        let (x0, y0) = map.window_origin();
        let cls = map.classes();
        let class_at = |x: f32, y: f32| -> Cell {
            let c = ((x - x0) / 0.05).floor() as isize;
            let r = n as isize - 1 - ((y - y0) / 0.05).floor() as isize;
            if c < 0 || r < 0 || c >= n as isize || r >= n as isize { Cell::Unknown } else { cls[r as usize * n + c as usize] }
        };
        // camera panel: 480x270 -> 800x450, blocked points tinted
        let sc = 800.0 / wd as f32;
        let mut tint: HashMap<(u32, u32), Cell> = HashMap::new();
        // tint only points that are themselves the problem: above the step limit over the local ground
        // (step cells), or on the ground of a slope cell
        let gnd = map.ground();
        let step_max = map.params().step_max_m;
        for (p, &(u, v)) in pts.iter().zip(&pix) {
            let c = class_at(p[0], p[1]);
            let ci = ((p[0] - x0) / 0.05).floor() as isize;
            let ri = n as isize - 1 - ((p[1] - y0) / 0.05).floor() as isize;
            if ci < 0 || ri < 0 || ci >= n as isize || ri >= n as isize {
                continue;
            }
            let above = p[2] - gnd[ri as usize * n + ci as usize];
            let hit = match c {
                Cell::Step | Cell::Dynamic => above > step_max,
                Cell::Slope => above <= step_max,
                _ => false,
            };
            if hit {
                tint.insert((u / stride, v / stride), c);
            }
        }
        for y in 0..450u32 {
            for x in 0..800u32 {
                let (u, v) = (((x as f32) / sc) as u32, ((y as f32) / sc) as u32);
                let (lw, lh) = left.dimensions();
                let o = *left.get_pixel(((x as f32) * lw as f32 / 800.0) as u32 % lw, ((y as f32) * lh as f32 / 450.0).min(lh as f32 - 1.0) as u32);
                let mix = |c: [u8; 3]| Rgb([0, 1, 2].map(|k| ((o[k] as u16 * 2 + c[k] as u16 * 3) / 5) as u8));
                let px = match tint.get(&(u / stride, v / stride)) {
                    Some(Cell::Step) => mix([255, 30, 30]),
                    Some(Cell::Dynamic) => mix([255, 40, 255]),
                    Some(Cell::Slope) => mix([255, 150, 20]),
                    _ => o,
                };
                img.put_pixel(x, y, px);
            }
        }
        // map panel: 160 x 160 cells x 5 px at x 800..1600
        let ground = map.ground();
        let gz = ground[(n / 2) * n + n / 2];
        let gz = if gz.is_nan() { robot[2] - 0.5 } else { gz };
        for r in 0..n {
            for c in 0..n {
                let i = r * n + c;
                let col = if fp_view {
                    let k = fp.headings[i].count_ones();
                    match (cls[i], fp.class[i]) {
                        (Cell::Dynamic, _) => Rgb([235, 60, 235]),
                        (_, Pass::Unknown) | (Cell::Unknown, _) => Rgb([38, 38, 42]),
                        (_, Pass::Blocked) => Rgb([215, 50, 50]),
                        (_, Pass::Free) => {
                            // all 16 headings pass = bright green; few pass = yellow (tight spot)
                            let f = k as f32 / 16.0;
                            Rgb([(230.0 * (1.0 - f) + 60.0 * f) as u8, (170.0 + 40.0 * f) as u8, (40.0 + 60.0 * f) as u8])
                        }
                    }
                } else { match cls[i] {
                    Cell::Unknown => Rgb([38, 38, 42]),
                    Cell::Step => Rgb([225, 55, 55]),
                    Cell::Dynamic => Rgb([235, 60, 235]),
                    Cell::Slope => Rgb([245, 150, 40]),
                    Cell::Free => {
                        let h = ((ground[i] - gz) / 0.6).clamp(-1.0, 1.0);
                        let b = (130.0 + 90.0 * h) as u8;
                        Rgb([b / 2, b, (b as f32 * 0.7) as u8])
                    }
                } };
                for dy in 0..cell_px {
                    for dx in 0..cell_px {
                        img.put_pixel(800 + c as u32 * cell_px + dx, r as u32 * cell_px + dy, col);
                    }
                }
            }
        }
        let to_px = |x: f32, y: f32| (800.0 + (x - x0) / 0.05 * cell_px as f32, (n as f32 - (y - y0) / 0.05) * cell_px as f32);
        for w in trail.windows(2) {
            let (a, b) = (to_px(w[0].0, w[0].1), to_px(w[1].0, w[1].1));
            if a.0 > 800.0 && b.0 > 800.0 {
                draw_line_segment_mut(&mut img, a, b, Rgb([90, 200, 255]));
            }
        }
        // rover: dot + heading (rig x axis in the level frame)
        let hd_v = [r_lw[0][0], r_lw[1][0]];
        let hl = (hd_v[0] * hd_v[0] + hd_v[1] * hd_v[1]).sqrt().max(1e-6);
        let rp = to_px(robot[0], robot[1]);
        draw_filled_circle_mut(&mut img, (rp.0 as i32, rp.1 as i32), 7, Rgb([255, 255, 255]));
        draw_line_segment_mut(&mut img, rp, (rp.0 + 30.0 * hd_v[0] / hl, rp.1 - 30.0 * hd_v[1] / hl), Rgb([255, 255, 255]));
        // rover outline: belly rectangle + 4 wheels at the current pose
        {
            let cfg = &fp.cfg;
            let (hx, hy) = (hd_v[0] / hl, hd_v[1] / hl);
            let w2m = |bx: f32, by: f32| to_px(robot[0] + hx * bx - hy * by, robot[1] + hy * bx + hx * by);
            let [ax, ay] = cfg.belly_half;
            let corners = [w2m(ax, ay), w2m(ax, -ay), w2m(-ax, -ay), w2m(-ax, ay)];
            for k in 0..4 {
                draw_line_segment_mut(&mut img, corners[k], corners[(k + 1) % 4], Rgb([255, 255, 255]));
            }
            for [wx, wy] in cfg.wheels {
                let (l, w) = (0.125f32, 0.05f32);
                let q = [w2m(wx + l, wy + w), w2m(wx + l, wy - w), w2m(wx - l, wy - w), w2m(wx - l, wy + w)];
                for k in 0..4 {
                    draw_line_segment_mut(&mut img, q[k], q[(k + 1) % 4], Rgb([255, 220, 0]));
                }
            }
        }
        // range ring at max_range
        for k in 0..180 {
            let a = k as f32 / 180.0 * std::f32::consts::TAU;
            let p = (rp.0 + max_range / 0.05 * cell_px as f32 * a.cos(), rp.1 + max_range / 0.05 * cell_px as f32 * a.sin());
            if p.0 > 800.0 && p.0 < 1600.0 && p.1 > 0.0 && p.1 < 800.0 {
                img.put_pixel(p.0 as u32, p.1 as u32, Rgb([110, 110, 120]));
            }
        }
        let tsec = (st.parse::<i64>().unwrap() - t_first) as f32 / 1e9;
        let n_step = cls.iter().filter(|&&c| c == Cell::Step).count();
        let n_slope = cls.iter().filter(|&&c| c == Cell::Slope).count();
        let n_dyn = cls.iter().filter(|&&c| c == Cell::Dynamic).count();
        let sl = map.slope_deg()[(n / 2) * n + n / 2];
        let n_fp_block = fp.class.iter().filter(|&&c| c == Pass::Blocked).count();
        let lines = [
            format!("orintwo 11-14 A  t = {:6.1} s   (stereo SGBM + cuVSLAM pose, ZED only)", tsec + 120.0),
            format!("points {:5}  pts {:4.2}  insert {:4.2}  clear {:4.2}  ground {:4.2}  rules {:4.2} ms", pts.len(), pts_ms, tm.insert_ms, clear_ms, tm.ground_ms, tm.rules_ms),
            format!("slope under rover {:5.1} deg  blocked: step {n_step:4}  dynamic {n_dyn:4}  slope {n_slope:4}  seen-through cleared {cleared:3}", sl),
            format!("4-wheel footprint check {:4.2} ms   rover centre blocked in {n_fp_block} cells", fp.ms),
            "map = where the rover CENTRE can be: green = all 16 headings ok, yellow = only some,".to_string(),
            "red = no heading (wheel > 5 cm step/drop, belly obstacle > 5 cm, or tilt > 20 deg),".to_string(),
            "magenta = dynamic object, dark = unknown.  white = belly, yellow = wheels.  ring = 4 m".to_string(),
        ];
        for (k, l) in lines.iter().enumerate() {
            draw_text_mut(&mut img, Rgb([230, 230, 230]), 16, 470 + 30 * k as i32, PxScale::from(19.0), &font, l);
        }
        stdin.write_all(img.as_raw()).unwrap();
    }
    drop(stdin);
    ff.wait().unwrap();

    let m = |f: &dyn Fn(&(f64, f64, f64, f64, usize)) -> f64| tim.iter().map(f).sum::<f64>() / tim.len() as f64;
    let p95 = |f: &dyn Fn(&(f64, f64, f64, f64, usize)) -> f64| {
        let mut v: Vec<f64> = tim.iter().map(f).collect();
        v.sort_by(|a, b| a.partial_cmp(b).unwrap());
        v[(v.len() as f64 * 0.95) as usize]
    };
    let total = |x: &(f64, f64, f64, f64, usize)| x.0 + x.1 + x.2 + x.3;
    println!("frames {}  points/frame {:.0}", tim.len(), m(&|x| x.4 as f64));
    println!("ms mean / p95:  points {:.2}/{:.2}  insert {:.2}/{:.2}  ground {:.2}/{:.2}  rules {:.2}/{:.2}  total {:.2}/{:.2}",
        m(&|x| x.0), p95(&|x| x.0), m(&|x| x.1), p95(&|x| x.1), m(&|x| x.2), p95(&|x| x.2), m(&|x| x.3), p95(&|x| x.3), m(&total), p95(&total));
    let _ = poses.values().filter(|p| p.g.is_some()).count();
}
