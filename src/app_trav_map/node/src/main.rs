//! trav_map as a ROS 2 node: ZED depth + cuVSLAM camera pose -> traversability grid.
//!
//! in   depth_topic (sensor_msgs/Image 32FC1 m or 16UC1 mm), camera_info_topic,
//!      pose_topic (nav_msgs/Odometry: gravity-aligned frame -> camera optical frame)
//! out  /trav_map/grid    nav_msgs/OccupancyGrid, latched: -1 unknown, 0 free, 50 slope (orange),
//!                        75 moving object (magenta), 100 step (red); everything >= 50 blocks
//!      /trav_map/ok      std_msgs/Bool, 5 Hz: true only while fresh depth and poses become map.
//!                        teleop_mux lets Nav2 drive only while this is true and fresh
//!      /trav_map/status  std_msgs/String JSON, 1 Hz
//! srv  /trav_map/mark_free_ahead  std_srvs/Trigger: the operator vouches for a channel straight ahead (the
//!                        strip the camera can't see from a standstill): body width from the rear wheels,
//!                        widening ahead until it meets camera ground. Only unknown cells turn free; never past
//!                        an obstacle. Refused without a fresh map. Not permanent: later frames overwrite it.
//!
//! Parameters and their meaning: config/trav_map.yaml. The rules are in the trav_map crate.

use futures::{executor::LocalPool, stream::StreamExt, task::LocalSpawnExt};
use r2r::{nav_msgs::msg as nav, sensor_msgs::msg as sensor, std_msgs::msg as std_msgs, std_srvs::srv::Trigger, ParameterValue, QosProfile};
use std::cell::RefCell;
use std::collections::VecDeque;
use std::rc::Rc;
use std::time::{Duration, Instant};
use trav_map::geom::{mul, pose_at, project, quat_to_m3, transpose, Depth, DepthFmt, Intrinsics, Match, Pose, Range};
use trav_map::{mosaic::Mosaic, Params, TravMap};

type Res<T> = Result<T, Box<dyn std::error::Error>>;

fn ns(t: &r2r::builtin_interfaces::msg::Time) -> i64 {
    t.sec as i64 * 1_000_000_000 + t.nanosec as i64
}

struct ParamReader<'a>(&'a r2r::Node);

impl ParamReader<'_> {
    fn raw(&self, name: &str) -> Option<ParameterValue> {
        self.0.params.lock().unwrap().get(name).map(|p| p.value.clone())
    }
    fn f(&self, name: &str, default: f64) -> Res<f64> {
        match self.raw(name) {
            None | Some(ParameterValue::NotSet) => Ok(default),
            Some(ParameterValue::Double(v)) => Ok(v),
            Some(ParameterValue::Integer(v)) => Ok(v as f64),
            Some(_) => Err(format!("parameter {name} must be a number").into()),
        }
    }
    fn s(&self, name: &str, default: &str) -> Res<String> {
        match self.raw(name) {
            None | Some(ParameterValue::NotSet) => Ok(default.into()),
            Some(ParameterValue::String(v)) => Ok(v),
            Some(_) => Err(format!("parameter {name} must be a string").into()),
        }
    }
    /// every name in the parameter file must be one we read, so a typo can't silently do nothing
    fn check_known(&self, known: &[&str]) -> Res<()> {
        for name in self.0.params.lock().unwrap().keys() {
            if !known.contains(&name.as_str()) && name != "use_sim_time" {
                return Err(format!("unknown parameter {name}").into());
            }
        }
        Ok(())
    }
}

const KNOWN: &[&str] = &[
    "depth_topic", "camera_info_topic", "pose_topic", "max_rate", "grid_rate", "min_range", "max_range", "stride",
    "max_above_cam", "min_points", "map_size_m", "max_pose_gap", "ok_timeout", "jump_dist", "jump_speed", "jump_angle",
    "step_max_m", "slope_max_deg", "dslope_max_deg_per_m", "bump_min_dz_m", "min_pts_cell", "keep_s", "dyn_ttl_s",
    "free_back_m", "free_ahead_m", "free_half_start_m", "free_half_end_m",
];

#[derive(Default)]
struct Inbox {
    depth: VecDeque<sensor::Image>,
    poses: VecDeque<Pose>,
    frame: String,
    k: Option<(Intrinsics, u32, u32)>,
    n_depth: u64,
    n_pose: u64,
    bad_pose: u64,
}

struct Cfg {
    max_rate: f64,
    grid_period: Duration,
    range: Range,
    min_points: usize,
    max_gap_ns: i64,
    ok_timeout: f64,
    jump_dist: f64,
    jump_speed: f64,
    jump_angle: f64,
    /// mark_free_ahead channel, from the camera along its heading
    free_back: f32,
    free_ahead: f32,
    free_half_start: f32,
    free_half_end: f32,
}

struct Mapper {
    cfg: Cfg,
    map: TravMap,
    mosaic: Mosaic,
    pts: Vec<[f32; 3]>,
    last: Option<Pose>,
    /// when a frame last became map
    last_ok: Option<Instant>,
    detail: String,
    frames: u64,
    dropped: u64,
    resets: u64,
    /// cells made free by mark_free_ahead
    marked: u64,
    ms: f64,
    ms_max: f64,
    points: usize,
    stamp: r2r::builtin_interfaces::msg::Time,
    dirty: bool,
}

impl Mapper {
    fn new(cfg: Cfg, p: Params, mosaic_cells: usize) -> Self {
        Self {
            cfg, map: TravMap::new(p), mosaic: Mosaic::new(mosaic_cells), pts: Vec::with_capacity(40_000), last: None,
            last_ok: None, detail: "no frame yet".into(), frames: 0, dropped: 0, resets: 0, marked: 0, ms: 0.0, ms_max: 0.0,
            points: 0, stamp: Default::default(), dirty: false,
        }
    }

    /// The pose can't move this far in that time: the odometry jumped or restarted.
    fn jumped(&self, p: &Pose) -> Option<String> {
        let a = self.last.as_ref()?;
        let dt = (p.t - a.t) as f64 * 1e-9;
        let d = (0..3).map(|i| (p.p[i] - a.p[i]).powi(2)).sum::<f64>().sqrt();
        let dot: f64 = (0..4).map(|i| p.q[i] * a.q[i]).sum::<f64>().abs().min(1.0);
        let ang = 2.0 * dot.acos().to_degrees();
        (dt < 0.0 || d > self.cfg.jump_dist + self.cfg.jump_speed * dt || ang > self.cfg.jump_angle * (1.0 + dt))
            .then(|| format!("pose jump {d:.2} m {ang:.0} deg in {dt:.2} s"))
    }

    fn frame(&mut self, img: &sensor::Image, (k, kw, kh): (Intrinsics, u32, u32), pose: Pose) {
        let t0 = Instant::now();
        let fmt = match img.encoding.as_str() {
            "32FC1" => DepthFmt::F32,
            "16UC1" | "mono16" => DepthFmt::U16,
            e => {
                self.detail = format!("depth encoding {e} not supported");
                return;
            }
        };
        let d = Depth { w: img.width as usize, h: img.height as usize, step: img.step as usize, data: &img.data, fmt };
        if !d.valid() || img.is_bigendian != 0 || kw == 0 || kh == 0 {
            self.detail = format!("malformed depth image {}x{} or camera_info {kw}x{kh}", img.width, img.height);
            return;
        }
        // camera_info of another resolution than the image: scale it
        let (sx, sy) = (img.width as f32 / kw as f32, img.height as f32 / kh as f32);
        let k = Intrinsics { fx: k.fx * sx, fy: k.fy * sy, cx: (k.cx + 0.5) * sx - 0.5, cy: (k.cy + 0.5) * sy - 0.5 };

        if let Some(why) = self.jumped(&pose) {
            eprintln!("trav_map: {why}: map cleared");
            self.map = TravMap::new(self.map.params().clone());
            self.mosaic.clear();
            self.resets += 1;
        }
        self.last = Some(pose);
        let rot = quat_to_m3(pose.q);
        let t = pose.p.map(|v| v as f32);
        project(&d, &k, &self.cfg.range, &rot, t, &mut self.pts);
        self.points = self.pts.len();
        let seeing = self.points >= self.cfg.min_points;

        self.map.integrate(&self.pts, t[0], t[1]);
        let inv = transpose(&rot);
        let (rmin, rmax) = (self.cfg.range.min, self.cfg.range.max);
        self.map.clear_seen_through(|x, y, z| {
            let c = mul(&inv, [x - t[0], y - t[1], z - t[2]]);
            if c[2] < rmin || c[2] > rmax {
                return None;
            }
            let (u, v) = (k.fx * c[0] / c[2] + k.cx, k.fy * c[1] / c[2] + k.cy);
            if u < 0.0 || v < 0.0 || u >= d.w as f32 || v >= d.h as f32 {
                return None;
            }
            let m = d.at(u as usize, v as usize);
            (m.is_finite() && m > 0.0).then_some((m, c[2]))
        });
        self.map.evaluate();
        self.mosaic.update(&self.map);

        self.frames += 1;
        self.dirty = true;
        self.stamp = img.header.stamp.clone();
        self.ms = t0.elapsed().as_secs_f64() * 1e3;
        self.ms_max = self.ms_max.max(self.ms);
        if seeing {
            self.last_ok = Some(Instant::now());
            self.detail = String::new();
        } else {
            self.detail = format!("only {} depth points in range", self.points);
        }
    }

    fn ok(&self) -> bool {
        self.last_ok.is_some_and(|t| t.elapsed().as_secs_f64() < self.cfg.ok_timeout)
    }

    /// mark_free_ahead: (success, message)
    fn mark_free_ahead(&mut self) -> (bool, String) {
        if !self.ok() {
            let why = if self.detail.is_empty() { "no fresh frame" } else { &self.detail };
            return (false, format!("refused: map not live ({why})"));
        }
        let Some(p) = self.last else { return (false, "refused: no pose yet".into()) };
        // heading = the optical axis (camera z) projected on the ground plane
        let rot = quat_to_m3(p.q);
        let (fx, fy) = (rot[0][2], rot[1][2]);
        if fx.hypot(fy) < 0.2 {
            return (false, "refused: camera looks almost straight up or down, no heading".into());
        }
        let heading = fy.atan2(fx);
        let c = &self.cfg;
        let res = self.map.params().res;
        let (x, y) = (p.p[0] as f32, p.p[1] as f32);
        match self.mosaic.mark_free(res, x, y, heading, c.free_back, c.free_ahead, c.free_half_start, c.free_half_end) {
            None => (false, "refused: no map yet".into()),
            Some((made, joined, lines)) => {
                self.dirty = true;
                self.marked += made as u64;
                let reach = if joined * 2 >= lines {
                    "meets camera ground".to_string()
                } else {
                    format!("meets camera ground on {} % of its width only", 100 * joined / lines.max(1))
                };
                let msg = format!(
                    "{:.1} m2 marked free, channel straight ahead up to {:.1} m past the camera, {reach}",
                    made as f32 * res * res, c.free_ahead
                );
                println!("trav_map: {msg}");
                (true, msg)
            }
        }
    }

    fn grid(&self, frame: &str) -> nav::OccupancyGrid {
        let res = self.map.params().res;
        let (ox, oy) = self.mosaic.origin_cell();
        let mut g = nav::OccupancyGrid::default();
        g.header.frame_id = frame.into();
        g.header.stamp = self.stamp.clone();
        g.info.map_load_time = self.stamp.clone();
        g.info.resolution = res;
        g.info.width = self.mosaic.size() as u32;
        g.info.height = self.mosaic.size() as u32;
        g.info.origin.position.x = ox as f64 * res as f64;
        g.info.origin.position.y = oy as f64 * res as f64;
        g.info.origin.orientation.w = 1.0;
        g.data = self.mosaic.data().to_vec();
        g
    }
}

fn main() -> Res<()> {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "trav_map", "")?;
    let pr = ParamReader(&node);
    pr.check_known(KNOWN)?;
    let depth_topic = pr.s("depth_topic", "/zed2i/zed_node/depth/depth_registered")?;
    let info_topic = pr.s("camera_info_topic", "/zed2i/zed_node/depth/camera_info")?;
    let pose_topic = pr.s("pose_topic", "/cuvslam/camera_odometry")?;
    let max_rate = pr.f("max_rate", 7.5)?;
    let cfg = Cfg {
        max_rate,
        grid_period: Duration::from_secs_f64(1.0 / pr.f("grid_rate", 4.0)?),
        range: Range {
            min: pr.f("min_range", 0.5)? as f32,
            max: pr.f("max_range", 4.0)? as f32,
            stride: (pr.f("stride", 4.0)? as usize).max(1),
            max_above_cam: pr.f("max_above_cam", 0.5)? as f32,
        },
        min_points: pr.f("min_points", 300.0)? as usize,
        max_gap_ns: (pr.f("max_pose_gap", 0.25)? * 1e9) as i64,
        ok_timeout: pr.f("ok_timeout", 1.0)?,
        jump_dist: pr.f("jump_dist", 0.3)?,
        jump_speed: pr.f("jump_speed", 1.5)?,
        jump_angle: pr.f("jump_angle", 30.0)?,
        free_back: pr.f("free_back_m", 1.3)? as f32,
        free_ahead: pr.f("free_ahead_m", 1.5)? as f32,
        free_half_start: pr.f("free_half_start_m", 0.45)? as f32,
        free_half_end: pr.f("free_half_end_m", 1.0)? as f32,
    };
    if cfg.free_back < 0.0 || cfg.free_ahead < 0.0 || cfg.free_ahead.max(cfg.free_back) > 4.0
        || cfg.free_half_start <= 0.0 || cfg.free_half_end < cfg.free_half_start || cfg.free_half_end > 3.0
    {
        return Err("free_back_m, free_ahead_m must be 0..4 m, 0 < free_half_start_m <= free_half_end_m <= 3 m".into());
    }
    let d = Params::default();
    let p = Params {
        step_max_m: pr.f("step_max_m", d.step_max_m as f64)? as f32,
        slope_max_deg: pr.f("slope_max_deg", d.slope_max_deg as f64)? as f32,
        dslope_max_deg_per_m: pr.f("dslope_max_deg_per_m", d.dslope_max_deg_per_m as f64)? as f32,
        bump_min_dz_m: pr.f("bump_min_dz_m", d.bump_min_dz_m as f64)? as f32,
        min_pts_cell: pr.f("min_pts_cell", d.min_pts_cell as f64)? as u32,
        // the crate counts frames; the parameters are seconds
        keep_frames: (pr.f("keep_s", 80.0)? * max_rate) as i64,
        dyn_ttl_frames: (pr.f("dyn_ttl_s", 2.0)? * max_rate) as i64,
        ..d
    };
    let cells = (pr.f("map_size_m", 40.0)? / p.res as f64).round() as usize;
    if cells < 2 * p.n {
        return Err(format!("map_size_m must be at least {} m", 2.0 * p.n as f32 * p.res).into());
    }
    println!(
        "trav_map: {depth_topic} + {pose_topic} -> /trav_map/grid ({cells}x{cells}); step > {:.2} m, slope > {:.0} deg, \
         slope change > {:.0} deg/m, range {:.1}-{:.1} m",
        p.step_max_m, p.slope_max_deg, p.dslope_max_deg_per_m, cfg.range.min, cfg.range.max
    );

    // best effort takes both kinds of publishers
    let sensor_qos = QosProfile::default().keep_last(2).best_effort();
    let mut depth_sub = node.subscribe::<sensor::Image>(&depth_topic, sensor_qos.clone())?;
    let mut info_sub = node.subscribe::<sensor::CameraInfo>(&info_topic, sensor_qos)?;
    let mut pose_sub = node.subscribe::<nav::Odometry>(&pose_topic, QosProfile::default().keep_last(30).best_effort())?;
    let latched = QosProfile::default().keep_last(1).reliable().transient_local();
    let grid_pub = node.create_publisher::<nav::OccupancyGrid>("/trav_map/grid", latched)?;
    let ok_pub = node.create_publisher::<std_msgs::Bool>("/trav_map/ok", QosProfile::default().keep_last(5))?;
    let status_pub = node.create_publisher::<std_msgs::String>("/trav_map/status", QosProfile::default().keep_last(5))?;
    let mut mark_srv = node.create_service::<Trigger::Service>("/trav_map/mark_free_ahead", QosProfile::default())?;
    let mark_reqs = Rc::new(RefCell::new(Vec::new()));

    let inbox = Rc::new(RefCell::new(Inbox::default()));
    let mut pool = LocalPool::new();
    let sp = pool.spawner();
    let b = inbox.clone();
    sp.spawn_local(async move {
        while let Some(m) = depth_sub.next().await {
            let mut b = b.borrow_mut();
            b.n_depth += 1;
            b.depth.push_back(m);
            if b.depth.len() > 4 {
                b.depth.pop_front();
            }
        }
    })?;
    let b = inbox.clone();
    sp.spawn_local(async move {
        while let Some(m) = info_sub.next().await {
            if m.k.len() == 9 && m.k[0] > 0.0 && m.k[4] > 0.0 {
                let k = Intrinsics { fx: m.k[0] as f32, fy: m.k[4] as f32, cx: m.k[2] as f32, cy: m.k[5] as f32 };
                b.borrow_mut().k = Some((k, m.width, m.height));
            }
        }
    })?;
    let b = inbox.clone();
    sp.spawn_local(async move {
        while let Some(m) = pose_sub.next().await {
            let (p, q) = (&m.pose.pose.position, &m.pose.pose.orientation);
            let pose = Pose { t: ns(&m.header.stamp), p: [p.x, p.y, p.z], q: [q.x, q.y, q.z, q.w] };
            let mut b = b.borrow_mut();
            b.n_pose += 1;
            if !pose.is_finite() {
                b.bad_pose += 1;
                continue;
            }
            b.frame = m.header.frame_id;
            if b.poses.back().is_some_and(|l| l.t >= pose.t) {
                b.poses.clear(); // restarted or replayed from the start
            }
            b.poses.push_back(pose);
            if b.poses.len() > 60 {
                b.poses.pop_front();
            }
        }
    })?;

    let r = mark_reqs.clone();
    sp.spawn_local(async move {
        while let Some(req) = mark_srv.next().await {
            r.borrow_mut().push(req);
        }
    })?;

    let mut m = Mapper::new(cfg, p, cells);
    let start = Instant::now();
    let (mut t_grid, mut t_ok, mut t_status) = (start, start, start);
    let mut last_stamp = i64::MIN;
    let (mut f0, mut d0, mut p0) = (0, 0, 0);
    loop {
        node.spin_once(Duration::from_millis(10));
        pool.run_until_stalled();

        // oldest first, so a frame whose pose is still on its way is not lost
        loop {
            let mut b = inbox.borrow_mut();
            let Some(img) = b.depth.front() else { break };
            let t = ns(&img.header.stamp);
            let due = t < last_stamp || (t as f64 - last_stamp as f64) * 1e-9 >= 0.9 / m.cfg.max_rate;
            if !due {
                b.depth.pop_front();
                continue;
            }
            let Some(k) = b.k else {
                m.detail = "no camera_info".into();
                break;
            };
            match pose_at(&b.poses, t, m.cfg.max_gap_ns) {
                Match::Wait => {
                    if b.depth.len() >= 4 {
                        m.detail = "depth without a pose".into();
                    }
                    break;
                }
                Match::Never => {
                    b.depth.pop_front();
                    m.dropped += 1;
                }
                Match::Pose(pose) => {
                    let img = b.depth.pop_front().unwrap();
                    drop(b);
                    last_stamp = t;
                    m.frame(&img, k, pose);
                }
            }
        }

        for req in mark_reqs.borrow_mut().drain(..) {
            let (success, message) = m.mark_free_ahead();
            if !success {
                eprintln!("trav_map: mark_free_ahead {message}");
            }
            if let Err(e) = req.respond(Trigger::Response { success, message }) {
                eprintln!("trav_map: mark_free_ahead reply failed: {e}");
            }
        }

        let now = Instant::now();
        if m.dirty && now - t_grid >= m.cfg.grid_period {
            t_grid = now;
            m.dirty = false;
            grid_pub.publish(&m.grid(&inbox.borrow().frame))?;
        }
        if now - t_ok >= Duration::from_millis(200) {
            t_ok = now;
            ok_pub.publish(&std_msgs::Bool { data: m.ok() })?;
        }
        let dt = (now - t_status).as_secs_f64();
        if dt >= 1.0 {
            t_status = now;
            let b = inbox.borrow();
            let [free, slope, dynamic, step] = m.mosaic.counts();
            let detail = if b.n_depth == d0 {
                "no depth images arriving".to_string()
            } else if b.n_pose == p0 {
                "no poses arriving".to_string()
            } else {
                m.detail.clone()
            };
            let round = |v: f64| (v * 10.0).round() / 10.0;
            let s = serde_json::json!({
                "ok": m.ok(), "detail": detail, "frame_id": b.frame,
                "map_hz": round((m.frames - f0) as f64 / dt), "depth_hz": round((b.n_depth - d0) as f64 / dt),
                "pose_hz": round((b.n_pose - p0) as f64 / dt), "ms": round(m.ms), "ms_max": round(m.ms_max),
                "points": m.points, "frames": m.frames, "dropped": m.dropped, "resets": m.resets, "marked_free": m.marked, "bad_poses": b.bad_pose,
                "cells": {"free": free, "slope": slope, "dynamic": dynamic, "step": step},
            });
            (f0, d0, p0, m.ms_max) = (m.frames, b.n_depth, b.n_pose, 0.0);
            status_pub.publish(&std_msgs::String { data: s.to_string() })?;
        }
    }
}
