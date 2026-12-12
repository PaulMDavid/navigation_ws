#!/usr/bin/env python3
"""Yaw rate vs /cmd_vel angular.z from one bag chunk. See README.md (validity checks, prediction)."""
import os, subprocess, sys
import numpy as np
sys.path.insert(0, os.path.expanduser("~/uni/rover_vio_wt_orbslam3/orbslam3_baseline/scripts"))
from bagio import iter_msgs  # noqa: E402

chunk, tmp, vo_csv = sys.argv[1:4]
db = os.path.join(tmp, "_steer.db3")
with open(db, "wb") as f:
    subprocess.run(["zstd", "-dc", "-q", chunk], stdout=f, stderr=subprocess.DEVNULL)
cmd, imu, modes = [], [], {}
try:
    for topic, t, m in iter_msgs(db, {"/cmd_vel", "/zed2i/zed_node/imu/data", "/teleop/state"}):
        t *= 1e-9
        if topic == "/cmd_vel":
            cmd.append((t, m.linear.x, m.angular.z))
        elif topic == "/teleop/state":
            import json
            j = json.loads(m.data); k = (j["mode"], j["max_angular"]); modes[k] = modes.get(k, 0) + 1
        else:
            w, a = m.angular_velocity, m.linear_acceleration
            imu.append((t, w.x, w.y, w.z, a.x, a.y, a.z))
except Exception as e:  # truncated chunk: keep what was read
    print("stopped at", str(e)[:80])
os.remove(db)
cmd, imu = map(np.array, (cmd, imu))
print(f"{os.path.basename(chunk)}: {len(cmd)} cmd, {len(imu)} imu, {cmd[-1,0]-cmd[0,0]:.0f} s; mux (mode, max_angular): {modes}")

t = np.arange(cmd[0, 0] + 2, cmd[-1, 0] - 2, 0.05)
def smooth(x, n):
    return np.convolve(x, np.ones(n) / n, "same")
up = np.stack([np.interp(t, imu[:, 0], smooth(imu[:, 4 + i], 201)) for i in range(3)], 1)
up /= np.linalg.norm(up, axis=1, keepdims=True)                    # gravity reaction = up
wz = sum(np.interp(t, imu[:, 0], smooth(imu[:, 1 + i], 21)) * up[:, i] for i in range(3))
# independent reference: stereo-only cuVSLAM (no IMU), yaw rate = frame-to-frame rotation about up
vo = np.array([[float(x) for x in l.split(",")[:9]] for l in open(vo_csv).read().split("\n")[1:] if l and l.split(",")[1] == "1"])
vt = vo[:, 0] * 1e-9
vo, vt = vo[(vt > t[0] - 1) & (vt < t[-1] + 1)], vt[(vt > t[0] - 1) & (vt < t[-1] + 1)]
if len(vo) < 500:
    sys.exit(f"INVALID: reference covers only {len(vo)} frames of this chunk")
q = vo[:, 5:9]                                                      # x y z w, world <- rig (x fwd, y left, z up)
a, b = q[:-1], q[1:]
d = np.stack([a[:, 3]*b[:, 0]-a[:, 0]*b[:, 3]-a[:, 1]*b[:, 2]+a[:, 2]*b[:, 1],      # conj(a) * b, vector part
              a[:, 3]*b[:, 1]+a[:, 0]*b[:, 2]-a[:, 1]*b[:, 3]-a[:, 2]*b[:, 0],
              a[:, 3]*b[:, 2]-a[:, 0]*b[:, 1]+a[:, 1]*b[:, 0]-a[:, 2]*b[:, 3]], 1)
d *= np.sign((a * b).sum(1))[:, None]
tm = (vt[1:] + vt[:-1]) / 2
rate = 2 * d / np.diff(vt)[:, None]
upm = np.stack([np.interp(tm, t, up[:, i]) for i in range(3)], 1)
wodo = np.interp(t, tm, smooth((rate * upm).sum(1), 7))
idx = np.clip(np.searchsorted(cmd[:, 0], t) - 1, 0, len(cmd) - 1)
v, w = cmd[idx, 1], cmd[idx, 2]
best = None
for lag in range(0, 31):                                            # 0..1.5 s
    n = len(t) - lag
    vv, ww, yy = v[:n], w[:n], wz[lag:]
    s = (vv >= 0.1) & (np.abs(ww) >= 0.03)
    if s.sum() < 20:
        continue
    c = np.corrcoef(ww[s], yy[s])[0, 1]
    if best is None or abs(c) > abs(best[0]):
        best = (c, lag, s, vv, ww, yy, wodo[lag:][:n])
if best is None:
    sys.exit("INVALID: no turning while driving")
c, lag, s, vv, ww, yy, od = best
dur = lambda m: m.sum() * 0.05
checks = {"turning >= 60 s": dur(s) >= 60, "cmd + >= 15 s": dur(s & (ww > 0)) >= 15,
          "cmd - >= 15 s": dur(s & (ww < 0)) >= 15, "|corr| >= 0.6": abs(c) >= 0.6,
          "gyro agrees with stereo-only VO": np.corrcoef(yy[s], od[s])[0, 1] > 0.5}
for k, ok in checks.items():
    print(("ok   " if ok else "FAIL ") + k)
print(f"turning {dur(s):.0f} s (+{dur(s&(ww>0)):.0f} / -{dur(s&(ww<0)):.0f}), lag {lag*0.05:.2f} s, corr {c:.3f}")
print(f"corr gyro vs stereo-only VO yaw rate {np.corrcoef(yy[s], od[s])[0, 1]:.2f}")
if not all(checks.values()):
    sys.exit("INVALID: no conclusion")
# what robot_control is expected to do: radius clamp at 1.5 m
kcmd = np.clip(ww / vv, -1 / 1.5, 1 / 1.5)
pred = kcmd * vv
gain = (pred[s] @ yy[s]) / (pred[s] @ pred[s])
raw = (ww[s] @ yy[s]) / (ww[s] @ ww[s])
res = yy[s] - gain * pred[s]
print(f"slope yaw_rate/cmd wz: {raw:+.2f};  vs the 1.5 m-clamped command: {gain:+.2f} (residual std {res.std():.3f} rad/s)")
for lo, hi in ((0, 1.5), (1.5, 2.5), (2.5, 5), (5, 20)):
    r = np.abs(vv / np.where(ww == 0, 1e-9, ww)); m = s & (r >= lo) & (r < hi)
    if m.sum() > 60:
        k = np.abs(yy[m]) / vv[m]
        print(f"  |R cmd| {lo}-{hi} m: {dur(m):4.0f} s, measured median radius {1/np.median(k):.2f} m, same sign as cmd {np.mean(yy[m]*ww[m]>0)*100:.0f} %")
