"""
slam_build_map.py

Builds the AprilTag map (tag_map.json) from one or more mapping drives
recorded with slam_record.py, by global factor graph optimisation:

  robot pose nodes   the kart's pose (x, y, heading of the middle of the rear
                     axle) every ~10 cm / 10 deg of driving
  tag nodes          one per tag ID: its full 3D pose in the map
  odometry factors   between consecutive robot poses: how far the kart moved,
                     from the encoders and IMU (laptop_fusion's EKF re-run with the
                     camera correction off), trusted less the farther it went
  sighting factors   each time a tag was seen: its pose relative to the kart, from
                     the detector and the camera's mounting (trans_R_C)
  start prior        the first run's first pose is (0, 0) facing +y: the map frame
                     fusion uses. Later runs are pulled loosely towards it too
  odometry scales    per run, how much the encoders over/under-count distance and
                     the gyro turning: a consistent bias odometry factors alone
                     can't remove. Estimated too, and reported (a check on
                     WHEEL_RADIUS / ENCODER_PERCENT_OFFSET and GYRO_SCALE)

All sightings of a tag attach to that tag's one node, so "the tag hasn't moved"
holds by construction, and seeing the start tag again at the end closes the
loop: the optimiser spreads the odometry's drift over the whole path.
Sightings whose error is large (a tag's orientation flipping) are down-weighted
(Huber).

Output (in --out, default next to laptop_fusion.py):
    tag_map.json          the map, for laptop_fusion.py (TAG_MAP_FILE)
    slam_map.png          the map: coordinate grid, the path before and after the
                          optimisation, each tag's position, facing and uncertainty
    slam_report.txt       per tag: sightings, uncertainty, how well they agree

Usage:
    python Scripts/slam_build_map.py runs/slam_20261206_150000
    python Scripts/slam_build_map.py runs/lap1 runs/lap2 runs/lap3      # several drives together
    python Scripts/slam_build_map.py runs/lap4 --prior-map tag_map.json  # add to an existing map
    python Scripts/slam_build_map.py RUN --compare tag_map_hand.json    # compare with another map
    python Scripts/slam_build_map.py RUN --max-dist 1.5 --no-show

Needs numpy and opencv (and uses scipy's sparse solver if it's installed;
without it, long drives are solved with fewer robot poses).
"""

import argparse
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
for _d in (HERE, os.path.dirname(HERE)):
    if os.path.exists(os.path.join(_d, "fusion_core.py")) and _d not in sys.path:
        sys.path.insert(0, _d)
import fusion_core
import tag_map

try:
    import scipy.sparse as sp
    import scipy.sparse.linalg as spla
except ImportError:
    sp = None

DENSE_LIMIT = 3000      # most unknowns solved densely without scipy

# The kart's camera is mounted upside down (CAM_UPSIDE_DOWN in NetworkReceiver.gd),
# so each tag's pose in the camera frame is turned 180 deg about the way the
# camera looks before it's used; without this, left and right are swapped.
# np.eye(4) for a camera the right way up
CAMERA_TURN = np.diag([-1.0, -1.0, 1.0, 1.0])


# ================================================================ maths
def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def so3_exp(w):
    th = math.sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2])
    K = np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])
    if th < 1e-9:
        return np.eye(3) + K
    return np.eye(3) + math.sin(th) / th * K + (1 - math.cos(th)) / (th * th) * (K @ K)


def so3_log(R):
    c = max(-1.0, min(1.0, (np.trace(R) - 1) / 2))
    th = math.acos(c)
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    if th < 1e-6:
        return v / 2
    if math.pi - th < 1e-4:
        # near 180 deg: from the symmetric part
        A = (R + np.eye(3)) / 2
        i = int(np.argmax(np.diag(A)))
        axis = A[:, i] / math.sqrt(max(A[i, i], 1e-12))
        return axis * th
    return v * th / (2 * math.sin(th))


def robot_T(p, ahead):
    """The robot frame (laptop_fusion's: x forward, y right, z down, origin the
    tags' point on the kart) in the map, for rear-axle pose p = (x, y, heading)."""
    c, s = math.cos(p[2]), math.sin(p[2])
    T = np.eye(4)
    T[:3, :3] = [[c, s, 0], [s, -c, 0], [0, 0, -1]]   # Rz(heading) @ diag(1, -1, -1)
    T[:3, 3] = [p[0] + ahead * c, p[1] + ahead * s, 0.0]
    return T


def se2_rel(a, b):
    """b relative to a, both (x, y, heading)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return np.array([c * dx + s * dy, -s * dx + c * dy, wrap(b[2] - a[2])])


# ================================================================ recordings
class Run:
    def __init__(self, folder):
        self.folder = folder
        self.sensors, self.frames = [], []
        self.config = self.camera = None
        path = os.path.join(folder, "events.jsonl")
        if not os.path.exists(path):
            raise SystemExit("No events.jsonl in {}".format(folder))
        with open(path) as f:
            for line in f:
                try:
                    ev = json.loads(line)
                except ValueError:
                    continue
                k = ev.get("kind")
                if k == "sensor":
                    self.sensors.append((ev["t"], ev["text"], ev["ip"]))
                elif k == "detections":
                    self.frames.append((ev["frame_time"], ev["tags"]))
                elif k == "config" and self.config is None:
                    self.config = ev["config"]
                elif k == "camera" and self.camera is None:
                    self.camera = ev
        self.sensors.sort(key=lambda s: s[0])
        self.frames.sort(key=lambda s: s[0])
        if not self.sensors:
            raise SystemExit("{}: no sensor packets".format(folder))
        if not self.frames:
            raise SystemExit("{}: no tag detections (recorded with the laptop_fusion.py that sends them?)".format(folder))
        if self.camera is None:
            raise SystemExit("{}: no camera mounting (trans_R_C) in the recording: record it with the "
                             "updated laptop_fusion.py".format(folder))

    def odometry(self):
        """The EKF re-run without the camera: (t, x, y, heading unwrapped)."""
        cfg = dict(fusion_core.DEFAULT_CONFIG)
        cfg.update(self.config or {})
        cfg["APPLY_CAMERA_CORRECTION"] = False
        core = fusion_core.FusionCore(cfg, log=None)
        T, P, ekf = [], [], None
        for t, text, ip in self.sensors:
            kind = core.process(text, ip, t, None)
            if kind is None:
                continue
            if ekf is not None and core.ekf is not ekf:
                print("[SLAM] {}: the filter restarted at {:.1f} s (XRP restart or another XRP); "
                      "using the drive up to there".format(self.folder, t - T[0]))
                break
            ekf = core.ekf
            T.append(core.time)
            P.append((core.x, core.y, core.theta))
        P = np.array(P)
        P[:, 2] = np.unwrap(P[:, 2])
        self.cfg = cfg
        return np.array(T), P


def interp_pose(T, P, t):
    return np.array([np.interp(t, T, P[:, 0]), np.interp(t, T, P[:, 1]), np.interp(t, T, P[:, 2])])


# ================================================================ the graph
class Graph:
    def __init__(self, args):
        self.args = args
        self.poses = []          # current estimates, (x, y, heading)
        self.pose_run = []       # which run each pose belongs to
        self.odo = []            # (i, j, delta, sigma)
        self.priors = []         # (i, pose, sigma)
        self.sightings = []      # dicts: i, tag, Rz, tz, sig_t, sig_r, dist, run
        self.tags = {}           # id -> {"R", "t"}
        self.tag_priors = {}     # id -> (R, t, sig_t, sig_r)
        self.runs = []           # per run: dict with odometry and keyframe info

    # ---------------------------------------------------------- building
    def add_run(self, run, run_index):
        a = self.args
        T, P = run.odometry()
        cfg = run.cfg
        cam = run.camera
        ahead = cam.get("tag_point_ahead_m", cfg.get("TAG_POINT_AHEAD_OF_REAR_AXLE_M", 0.035))
        T_C_R = np.linalg.inv(np.array(cam["trans_R_C"], float))   # camera coords -> robot coords
        latency = a.latency if a.latency is not None else cfg.get("CAMERA_LATENCY_S", 0.27)
        max_dist = a.max_dist if a.max_dist is not None else cfg.get("MAX_TAG_DISTANCE_M", 1.0)
        self.ahead, self.tag_size = ahead, cam.get("tag_size", 0.08576)
        self.output_ahead = cfg.get("OUTPUT_POINT_AHEAD_OF_REAR_AXLE_M", ahead)

        # keyframes: every kf_dist of driving or kf_turn of turning (and at the start and end)
        kf_idx = [0]
        for k in range(1, len(T)):
            last = P[kf_idx[-1]]
            if (math.hypot(P[k, 0] - last[0], P[k, 1] - last[1]) >= a.kf_dist
                    or abs(P[k, 2] - last[2]) >= math.radians(a.kf_turn)
                    or T[k] - T[kf_idx[-1]] >= a.kf_max_dt):
                kf_idx.append(k)
        if kf_idx[-1] != len(T) - 1:
            kf_idx.append(len(T) - 1)
        base = len(self.poses)
        kf_t = T[kf_idx]
        kf_p = P[kf_idx].copy()
        for k in range(len(kf_idx)):
            self.poses.append(np.array([kf_p[k, 0], kf_p[k, 1], wrap(kf_p[k, 2])]))
            self.pose_run.append(run_index)

        # odometry factors between consecutive keyframes
        for k in range(len(kf_idx) - 1):
            d = se2_rel(kf_p[k], kf_p[k + 1])
            dist = math.hypot(d[0], d[1])
            sxy = math.hypot(a.odo_dist * dist, 0.002)
            sth = math.sqrt((a.odo_turn * abs(d[2])) ** 2 + (a.odo_rad_per_m * dist) ** 2 + 0.002 ** 2)
            self.odo.append((base + k, base + k + 1, d, np.array([sxy, sxy, sth])))

        # start prior: the first run defines the map frame; the others start near it
        if run_index == 0:
            self.priors.append((base, kf_p[0].copy(), np.array([1e-4, 1e-4, 1e-4])))
        elif not a.no_start_prior:
            self.priors.append((base, kf_p[0].copy(),
                                np.array([a.start_prior_m, a.start_prior_m, math.radians(a.start_prior_deg)])))

        # sightings: each attached to the nearest keyframe, moved to it by the odometry in between
        used = skipped_far = skipped_time = 0
        for ft, tags in run.frames:
            tc = ft - latency
            if tc < T[0] or tc > T[-1]:
                skipped_time += len(tags)
                continue
            k = int(np.argmin(np.abs(kf_t - tc)))
            p_det = interp_pose(T, P, tc)
            # the robot frame at the keyframe vs at the frame: odometry over a few cm
            T_kf_det = np.linalg.inv(robot_T(kf_p[k], ahead)) @ robot_T(p_det, ahead)
            for tg in tags:
                T_C_A = np.eye(4)
                T_C_A[:3, :3] = np.array(tg["R"], float)
                T_C_A[:3, 3] = np.array(tg["t"], float)
                T_R_A = T_C_R @ CAMERA_TURN @ T_C_A         # the tag in the robot frame, at the frame
                dist = float(np.linalg.norm(T_R_A[:3, 3]))
                if dist > max_dist:
                    skipped_far += 1
                    continue
                if tg.get("margin", 1e9) < a.min_margin:
                    continue
                z = T_kf_det @ T_R_A                        # ...moved to the keyframe
                self.sightings.append({
                    "i": base + k, "tag": int(tg["id"]), "Rz": z[:3, :3], "tz": z[:3, 3],
                    "sig_t": a.sight_m + a.sight_m_per_m * dist,
                    "sig_r": math.radians(a.sight_deg + a.sight_deg_per_m * dist),
                    "dist": dist, "run": run_index})
                used += 1
        self.runs.append({"folder": run.folder, "T": T, "P": P, "kf_idx": kf_idx, "base": base,
                          "n": len(kf_idx), "latency": latency, "max_dist": max_dist})
        print("[SLAM] {}: {:.0f} s, {:.2f} m driven, {} robot poses, {} sightings used "
              "({} farther than {:.2f} m skipped)".format(
                  run.folder, T[-1] - T[0], float(np.sum(np.hypot(np.diff(P[:, 0]), np.diff(P[:, 1])))),
                  len(kf_idx), used, skipped_far, max_dist))

    def add_prior_map(self, path):
        world, entries, data = tag_map.load(path)
        for tid, Tm in world.items():
            e = entries[tid]
            st = np.atleast_1d(e.get("position_std_m", [0.02]))
            self.tag_priors[tid] = (Tm[:3, :3].copy(), Tm[:3, 3].copy(),
                                    float(np.max(st)), math.radians(e.get("angle_std_deg", 2.0)))
        print("[SLAM] Prior map {}: {} tags".format(path, len(world)))

    def init_tags(self):
        """Each tag from its closest sighting (or the prior map)."""
        best = {}
        for s in self.sightings:
            if s["tag"] not in best or s["dist"] < best[s["tag"]]["dist"]:
                best[s["tag"]] = s
        for tid, s in best.items():
            if tid in self.tag_priors:
                R, t = self.tag_priors[tid][:2]
            else:
                Tw = robot_T(self.poses[s["i"]], self.ahead) @ tag_map.make_T(s["Rz"], s["tz"])
                R, t = Tw[:3, :3], Tw[:3, 3]
            self.tags[tid] = {"R": R.copy(), "t": t.copy()}
        self.tag_ids = sorted(self.tags)
        self.tag_col = {tid: 3 * len(self.poses) + 6 * k for k, tid in enumerate(self.tag_ids)}
        n = 3 * len(self.poses) + 6 * len(self.tag_ids)
        # per run: odometry distance scale and turn scale (true = scale * measured)
        self.scales = [np.array([1.0, 1.0]) for _ in self.runs]
        self.calib = not self.args.no_calib
        self.scale_col = []
        for k in range(len(self.runs)):
            self.scale_col.append(n if self.calib else None)
            if self.calib:
                n += 2
        self.n = n

    # ---------------------------------------------------------- residuals
    def sighting_residual(self, p, R, t, s):
        Tg = robot_T(p, self.ahead)
        Rr, tr = Tg[:3, :3], Tg[:3, 3]
        Rp = Rr.T @ R
        tp = Rr.T @ (t - tr)
        return np.concatenate([(tp - s["tz"]) / s["sig_t"], so3_log(s["Rz"].T @ Rp) / s["sig_r"]])

    def implied_tag(self, s, p):
        """Where a sighting puts its tag, from robot pose p."""
        return (robot_T(p, self.ahead) @ tag_map.make_T(s["Rz"], s["tz"]))

    # ---------------------------------------------------------- solving
    def linearize(self, want_system=True):
        a = self.args
        rows, cols, vals = [], [], []
        g = np.zeros(self.n)
        cost = 0.0
        self.weights = []

        def add_block(idx_a, idx_b, M):
            if not want_system:
                return
            ia = np.repeat(idx_a, len(idx_b))
            ib = np.tile(idx_b, len(idx_a))
            rows.append(ia)
            cols.append(ib)
            vals.append(M.ravel())

        # odometry
        for i, j, d, sig in self.odo:
            pi, pj = self.poses[i], self.poses[j]
            run = self.pose_run[i]
            sd, sg = self.scales[run]
            c, s = math.cos(pi[2]), math.sin(pi[2])
            dx, dy = pj[0] - pi[0], pj[1] - pi[1]
            rx, ry = c * dx + s * dy, -s * dx + c * dy
            r = np.array([rx - sd * d[0], ry - sd * d[1], wrap(pj[2] - pi[2] - sg * d[2])]) / sig
            Ji = np.array([[-c, -s, ry], [s, -c, -rx], [0, 0, -1.0]]) / sig[:, None]
            Jj = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1.0]]) / sig[:, None]
            cost += r @ r
            ii, jj = np.arange(3 * i, 3 * i + 3), np.arange(3 * j, 3 * j + 3)
            add_block(ii, ii, Ji.T @ Ji)
            add_block(jj, jj, Jj.T @ Jj)
            add_block(ii, jj, Ji.T @ Jj)
            add_block(jj, ii, Jj.T @ Ji)
            g[ii] += Ji.T @ r
            g[jj] += Jj.T @ r
            if self.calib:
                Js = np.array([[-d[0], 0], [-d[1], 0], [0, -d[2]]]) / sig[:, None]
                cc = np.arange(self.scale_col[run], self.scale_col[run] + 2)
                add_block(cc, cc, Js.T @ Js)
                add_block(ii, cc, Ji.T @ Js)
                add_block(cc, ii, Js.T @ Ji)
                add_block(jj, cc, Jj.T @ Js)
                add_block(cc, jj, Js.T @ Jj)
                g[cc] += Js.T @ r

        # the scales stay near 1 unless the tags say otherwise
        if self.calib:
            for run in range(len(self.runs)):
                sig = np.array([self.args.calib_prior, self.args.calib_prior])
                r = (self.scales[run] - 1.0) / sig
                J = np.diag(1 / sig)
                cost += r @ r
                cc = np.arange(self.scale_col[run], self.scale_col[run] + 2)
                add_block(cc, cc, J.T @ J)
                g[cc] += J.T @ r

        # priors on poses
        for i, p0, sig in self.priors:
            p = self.poses[i]
            r = np.array([p[0] - p0[0], p[1] - p0[1], wrap(p[2] - p0[2])]) / sig
            J = np.diag(1 / sig)
            cost += r @ r
            ii = np.arange(3 * i, 3 * i + 3)
            add_block(ii, ii, J.T @ J)
            g[ii] += J.T @ r

        # priors on tags (an earlier map)
        for tid, (R0, t0, st, sr) in self.tag_priors.items():
            if tid not in self.tags:
                continue
            R, t = self.tags[tid]["R"], self.tags[tid]["t"]
            r = np.concatenate([(t - t0) / st, so3_log(R0.T @ R) / sr])
            J = np.diag(np.concatenate([np.full(3, 1 / st), np.full(3, 1 / sr)]))
            # order of the tag's unknowns: rotation (3), translation (3)
            J = J[:, [3, 4, 5, 0, 1, 2]]
            cost += r @ r
            tt = np.arange(self.tag_col[tid], self.tag_col[tid] + 6)
            add_block(tt, tt, J.T @ J)
            g[tt] += J.T @ r

        # sightings (numerical Jacobians), with Huber weights
        eps = 1e-6
        k_h = a.huber
        for s in self.sightings:
            p = self.poses[s["i"]]
            tg = self.tags[s["tag"]]
            R, t = tg["R"], tg["t"]
            r = self.sighting_residual(p, R, t, s)
            nr = float(np.linalg.norm(r))
            w = 1.0 if nr <= k_h else k_h / nr
            self.weights.append(w)
            cost += (nr * nr) if nr <= k_h else (2 * k_h * nr - k_h * k_h)
            if not want_system:
                continue
            J = np.zeros((6, 9))
            for q in range(3):
                dp = p.copy()
                dp[q] += eps
                J[:, q] = (self.sighting_residual(dp, R, t, s) - r) / eps
            for q in range(3):
                dw = np.zeros(3)
                dw[q] = eps
                J[:, 3 + q] = (self.sighting_residual(p, R @ so3_exp(dw), t, s) - r) / eps
            for q in range(3):
                dt = t.copy()
                dt[q] += eps
                J[:, 6 + q] = (self.sighting_residual(p, R, dt, s) - r) / eps
            idx = np.concatenate([np.arange(3 * s["i"], 3 * s["i"] + 3),
                                  np.arange(self.tag_col[s["tag"]], self.tag_col[s["tag"]] + 6)])
            add_block(idx, idx, w * (J.T @ J))
            g[idx] += w * (J.T @ r)

        if not want_system:
            return cost, None, None
        return cost, (np.concatenate(rows), np.concatenate(cols), np.concatenate(vals)), g

    def build_H(self, trip):
        r, c, v = trip
        if sp is not None:
            return sp.csc_matrix((v, (r, c)), shape=(self.n, self.n))
        H = np.zeros((self.n, self.n))
        np.add.at(H, (r, c), v)
        return H

    def solve_step(self, H, g, lam):
        if sp is not None:
            d = H.diagonal()
            A = H + sp.diags(lam * d + 1e-9)
            return -spla.spsolve(A.tocsc(), g)
        A = H.copy()
        A[np.diag_indices(self.n)] += lam * np.diag(H) + 1e-9
        return -np.linalg.solve(A, g)

    def apply(self, dx):
        for i in range(len(self.poses)):
            p = self.poses[i]
            self.poses[i] = np.array([p[0] + dx[3 * i], p[1] + dx[3 * i + 1], wrap(p[2] + dx[3 * i + 2])])
        for tid in self.tag_ids:
            c0 = self.tag_col[tid]
            tg = self.tags[tid]
            tg["R"] = tg["R"] @ so3_exp(dx[c0:c0 + 3])
            tg["t"] = tg["t"] + dx[c0 + 3:c0 + 6]
        if self.calib:
            for run in range(len(self.runs)):
                c0 = self.scale_col[run]
                self.scales[run] = self.scales[run] + dx[c0:c0 + 2]

    def snapshot(self):
        return ([p.copy() for p in self.poses],
                {k: {"R": v["R"].copy(), "t": v["t"].copy()} for k, v in self.tags.items()},
                [s.copy() for s in getattr(self, "scales", [])])

    def restore(self, snap):
        self.poses = [p.copy() for p in snap[0]]
        self.tags = {k: {"R": v["R"].copy(), "t": v["t"].copy()} for k, v in snap[1].items()}
        self.scales = [s.copy() for s in snap[2]]

    def optimize(self, iters=60):
        lam = 1e-3
        cost, trip, g = self.linearize()
        print("[SLAM] {} unknowns ({} robot poses, {} tags), {} odometry and {} sighting factors{}".format(
            self.n, len(self.poses), len(self.tag_ids), len(self.odo), len(self.sightings),
            "" if sp is not None else " (dense solver: scipy not installed)"))
        print("[SLAM] start: cost {:.1f}".format(cost))
        t0 = time.time()
        for it in range(iters):
            H = self.build_H(trip)
            dx = self.solve_step(H, g, lam)
            snap = self.snapshot()
            self.apply(dx)
            new_cost, _, _ = self.linearize(want_system=False)
            if new_cost < cost:
                rel = (cost - new_cost) / max(cost, 1e-9)
                cost = new_cost
                lam = max(lam / 3, 1e-7)
                cost, trip, g = self.linearize()
                if rel < 1e-7 or np.max(np.abs(dx)) < 1e-7:
                    break
            else:
                self.restore(snap)
                lam *= 5
                if lam > 1e8:
                    break
        self.H = self.build_H(trip)
        print("[SLAM] done after {} iterations ({:.1f} s): cost {:.1f}".format(it + 1, time.time() - t0, cost))
        return cost

    def tag_covariances(self):
        """Each tag's 6x6 covariance (rotation, translation) from the solved system."""
        cols = np.concatenate([np.arange(self.tag_col[t], self.tag_col[t] + 6) for t in self.tag_ids])
        E = np.zeros((self.n, len(cols)))
        E[cols, np.arange(len(cols))] = 1.0
        if sp is not None:
            lu = spla.splu((self.H + sp.identity(self.n) * 1e-12).tocsc())
            X = lu.solve(E)
        else:
            X = np.linalg.solve(self.H + np.eye(self.n) * 1e-12, E)
        out = {}
        for k, t in enumerate(self.tag_ids):
            c0 = self.tag_col[t]
            out[t] = X[c0:c0 + 6, 6 * k:6 * k + 6]
        return out

    # ---------------------------------------------------------- results
    def corrected_paths(self):
        """Each run's full odometry path, corrected to follow the optimised poses:
        the correction at each keyframe, blended between them."""
        paths = []
        for run in self.runs:
            T, P, kf = run["T"], run["P"], run["kf_idx"]
            corr = []
            for k, idx in enumerate(kf):
                o = P[idx]
                x = self.poses[run["base"] + k]
                dth = wrap(x[2] - o[2])
                c, s = math.cos(dth), math.sin(dth)
                # x = R(dth) * o + shift
                corr.append((dth, x[0] - (c * o[0] - s * o[1]), x[1] - (s * o[0] + c * o[1])))
            corr = np.array(corr)
            kf_t = T[kf]
            dth = np.interp(T, kf_t, np.unwrap(corr[:, 0]))
            sx = np.interp(T, kf_t, corr[:, 1])
            sy = np.interp(T, kf_t, corr[:, 2])
            c, s = np.cos(dth), np.sin(dth)
            paths.append(np.stack([c * P[:, 0] - s * P[:, 1] + sx, s * P[:, 0] + c * P[:, 1] + sy], axis=1))
        return paths

    def tag_spread(self, poses):
        """Per tag: how far its sightings' implied positions spread (RMS, m)."""
        pts = {}
        for s in self.sightings:
            Tw = self.implied_tag(s, poses[s["i"]])
            pts.setdefault(s["tag"], []).append(Tw[:3, 3])
        return {t: float(np.sqrt(np.mean(np.sum((np.array(v) - np.mean(v, axis=0)) ** 2, axis=1))))
                for t, v in pts.items()}


# ================================================================ the picture
def draw_map(g, paths, odo_paths, covs, compare=None, size=1000):
    import cv2
    pts = [p for p in paths] + [p for p in odo_paths]
    allxy = np.vstack(pts + [np.array([g.tags[t]["t"][:2] for t in g.tag_ids])])
    if compare:
        allxy = np.vstack([allxy] + [np.array([Tm[:2, 3] for Tm in compare.values()])])
    lo, hi = allxy.min(axis=0) - 0.3, allxy.max(axis=0) + 0.3
    span = max(hi - lo)
    margin_l, margin_b, margin_t, margin_r = 70, 60, 50, 130   # right: room for tag labels
    plot = size - margin_l - margin_r
    scale = plot / span
    W, H = size, margin_t + plot + margin_b
    img = np.full((H, W, 3), 255, np.uint8)

    def px(x, y):
        return (int(round(margin_l + (x - lo[0]) * scale)), int(round(margin_t + plot - (y - lo[1]) * scale)))

    # grid
    step = [s for s in (0.1, 0.2, 0.25, 0.5, 1.0, 2.0, 5.0) if span / s <= 12][0]
    font = cv2.FONT_HERSHEY_SIMPLEX
    for k in range(int(math.floor(lo[0] / step)), int(math.ceil((lo[0] + span) / step)) + 1):
        x = k * step
        if lo[0] <= x <= lo[0] + span:
            col = (170, 170, 170) if abs(x) < 1e-9 else (225, 225, 225)
            cv2.line(img, px(x, lo[1]), px(x, lo[1] + span), col, 1)
            cv2.putText(img, "{:g}".format(round(x, 3)), (px(x, lo[1])[0] - 12, margin_t + plot + 20), font, 0.45, (90, 90, 90), 1, cv2.LINE_AA)
    for k in range(int(math.floor(lo[1] / step)), int(math.ceil((lo[1] + span) / step)) + 1):
        y = k * step
        if lo[1] <= y <= lo[1] + span:
            col = (170, 170, 170) if abs(y) < 1e-9 else (225, 225, 225)
            cv2.line(img, px(lo[0], y), px(lo[0] + span, y), col, 1)
            cv2.putText(img, "{:g}".format(round(y, 3)), (8, px(lo[0], y)[1] + 5), font, 0.45, (90, 90, 90), 1, cv2.LINE_AA)
    cv2.putText(img, "x (m)", (margin_l + plot // 2 - 20, H - 15), font, 0.5, (60, 60, 60), 1, cv2.LINE_AA)
    cv2.putText(img, "y (m)", (8, margin_t - 20), font, 0.5, (60, 60, 60), 1, cv2.LINE_AA)

    # paths: before (odometry only) and after
    run_cols = [(200, 120, 0), (0, 140, 0), (0, 90, 200), (160, 0, 160), (0, 160, 160)]
    for p in odo_paths:
        cv2.polylines(img, [np.array([px(*q) for q in p[::3]], np.int32)], False, (190, 190, 190), 1, cv2.LINE_AA)
    for k, p in enumerate(paths):
        cv2.polylines(img, [np.array([px(*q) for q in p[::3]], np.int32)], False, run_cols[k % len(run_cols)], 2, cv2.LINE_AA)
    # start
    s0 = g.poses[0]
    cv2.circle(img, px(s0[0], s0[1]), 6, (0, 0, 0), 2, cv2.LINE_AA)
    cv2.arrowedLine(img, px(s0[0], s0[1]), px(s0[0] + 0.15 * math.cos(s0[2]), s0[1] + 0.15 * math.sin(s0[2])),
                    (0, 0, 0), 2, cv2.LINE_AA, tipLength=0.3)

    def draw_tag(Tm, label, col, cov=None, thick=3):
        c = Tm[:3, 3]
        xa = Tm[:3, 0]                      # the tag's x axis: along its face
        n = -Tm[:3, 2]                      # the way it faces
        half = 0.06
        cv2.line(img, px(c[0] - half * xa[0], c[1] - half * xa[1]), px(c[0] + half * xa[0], c[1] + half * xa[1]), col, thick, cv2.LINE_AA)
        nn = n[:2] / max(np.linalg.norm(n[:2]), 1e-9)
        cv2.arrowedLine(img, px(c[0], c[1]), px(c[0] + 0.16 * nn[0], c[1] + 0.16 * nn[1]), col, 2, cv2.LINE_AA, tipLength=0.3)
        if cov is not None:
            C = cov[3:5, 3:5]
            vals, vecs = np.linalg.eigh((C + C.T) / 2)
            vals = np.clip(vals, 0, None)
            ang = math.degrees(math.atan2(vecs[1, 1], vecs[0, 1]))
            axes = (max(1, int(2 * math.sqrt(vals[1]) * scale)), max(1, int(2 * math.sqrt(vals[0]) * scale)))
            cv2.ellipse(img, px(c[0], c[1]), axes, -ang, 0, 360, col, 1, cv2.LINE_AA)
        if label:
            cv2.putText(img, label, (px(c[0], c[1])[0] + 8, px(c[0], c[1])[1] - 8), font, 0.5, col, 1, cv2.LINE_AA)

    if compare:
        for tid, Tm in compare.items():
            draw_tag(Tm, "", (150, 150, 255), thick=2)
    for tid in g.tag_ids:
        Tm = tag_map.make_T(g.tags[tid]["R"], g.tags[tid]["t"])
        draw_tag(Tm, "tag {} (z {:.2f})".format(tid, Tm[2, 3]), (0, 0, 200), covs.get(tid))

    # legend
    y = 22
    cv2.putText(img, "SLAM tag map", (margin_l, y), font, 0.6, (0, 0, 0), 2, cv2.LINE_AA)
    items = [((190, 190, 190), "path, odometry only"), (run_cols[0], "path, optimised" + (" (colour = run)" if len(paths) > 1 else "")),
             ((0, 0, 200), "tag: face, facing arrow, 2 sd ellipse")]
    if compare:
        items.append(((150, 150, 255), "compared map"))
    x = margin_l + 160
    for col, text in items:
        cv2.line(img, (x, y - 5), (x + 20, y - 5), col, 3)
        cv2.putText(img, text, (x + 26, y), font, 0.42, (50, 50, 50), 1, cv2.LINE_AA)
        x += 34 + int(cv2.getTextSize(text, font, 0.42, 1)[0][0])
    return img


# ================================================================ main
def arg_parser():
    ap = argparse.ArgumentParser(description="Build the AprilTag map from mapping drives (global factor graph)")
    ap.add_argument("runs", nargs="+", help="run folders from slam_record.py")
    ap.add_argument("--out", default=os.path.dirname(HERE) if os.path.exists(os.path.join(os.path.dirname(HERE), "laptop_fusion.py")) else ".",
                    help="where to write tag_map.json, slam_map.png, slam_report.txt (default: next to laptop_fusion.py)")
    ap.add_argument("--map-name", default="tag_map.json", help="the map file's name (default %(default)s)")
    ap.add_argument("--prior-map", help="an earlier map to build on (its tags' uncertainty is respected)")
    ap.add_argument("--compare", help="another map to compare with (e.g. tag_map_hand.json)")
    ap.add_argument("--latency", type=float, help="camera latency, s (default: CAMERA_LATENCY_S from the recording)")
    ap.add_argument("--max-dist", type=float, help="ignore tags farther than this, m (default: MAX_TAG_DISTANCE_M)")
    ap.add_argument("--min-margin", type=float, default=0.0, help="ignore detections with a lower decision margin")
    ap.add_argument("--kf-dist", type=float, default=0.10, help="a robot pose every this many m (default %(default)s)")
    ap.add_argument("--kf-turn", type=float, default=10.0, help="...or this many degrees of turning (default %(default)s)")
    ap.add_argument("--kf-max-dt", type=float, default=2.0, help="...or this many s (default %(default)s)")
    ap.add_argument("--odo-dist", type=float, default=0.05, help="odometry position noise per m driven (default %(default)s)")
    ap.add_argument("--odo-turn", type=float, default=0.03, help="odometry heading noise per radian turned (default %(default)s)")
    ap.add_argument("--odo-rad-per-m", type=float, default=0.03, help="odometry heading noise per m driven, rad (default %(default)s)")
    ap.add_argument("--sight-m", type=float, default=0.01, help="sighting position noise, m (default %(default)s)")
    ap.add_argument("--sight-m-per-m", type=float, default=0.02, help="...plus this per m of distance (default %(default)s)")
    ap.add_argument("--sight-deg", type=float, default=3.0, help="sighting orientation noise, deg (default %(default)s)")
    ap.add_argument("--sight-deg-per-m", type=float, default=4.0, help="...plus this per m of distance (default %(default)s)")
    ap.add_argument("--huber", type=float, default=2.0, help="sightings off by more than this many sd count less (default %(default)s)")
    ap.add_argument("--no-start-prior", action="store_true", help="don't pull later runs' starts towards the first run's")
    ap.add_argument("--start-prior-m", type=float, default=0.10, help="how close later runs start to the first, m (default %(default)s)")
    ap.add_argument("--start-prior-deg", type=float, default=10.0, help="...and deg (default %(default)s)")
    ap.add_argument("--no-calib", action="store_true", help="don't estimate the odometry's distance and turn scales")
    ap.add_argument("--calib-prior", type=float, default=0.1, help="how far the scales may move from 1 (sd, default %(default)s)")
    ap.add_argument("--no-show", action="store_true", help="don't open a window with the map (it's saved either way)")
    return ap


def build_graph(runs, args):
    """The graph of the runs' robot poses, odometry and sightings, ready to optimise."""
    while True:
        g = Graph(args)
        for k, run in enumerate(runs):
            g.add_run(run, k)
        if sp is not None or 3 * len(g.poses) <= DENSE_LIMIT:
            break
        # without scipy the solve is dense: fewer robot poses (spaced further apart)
        f = 1.15 * 3 * len(g.poses) / DENSE_LIMIT
        args.kf_dist *= f
        args.kf_turn *= f
        args.kf_max_dt *= f
        print("[SLAM] {} robot poses is a lot to solve without scipy: spacing them {:.0f} cm / {:.0f} deg "
              "apart instead (pip install scipy to keep them close)".format(len(g.poses), 100 * args.kf_dist, args.kf_turn))
    if not g.sightings:
        raise SystemExit("No usable tag sightings (all too far? try --max-dist)")
    if args.prior_map:
        g.add_prior_map(args.prior_map)
    g.init_tags()
    return g


def main():
    args = arg_parser().parse_args()

    runs = [Run(folder) for folder in args.runs]
    g = build_graph(runs, args)

    before = g.snapshot()
    spread_before = g.tag_spread(before[0])
    odo_paths = [run["P"][:, :2] for run in g.runs]
    g.optimize()
    spread_after = g.tag_spread(g.poses)
    covs = g.tag_covariances()
    paths = g.corrected_paths()

    # per-tag statistics
    res_t, res_r, outl, count = {}, {}, {}, {}
    for s, w in zip(g.sightings, g.weights):
        tg = g.tags[s["tag"]]
        r = g.sighting_residual(g.poses[s["i"]], tg["R"], tg["t"], s)
        res_t.setdefault(s["tag"], []).append(np.linalg.norm(r[:3] * s["sig_t"]))
        res_r.setdefault(s["tag"], []).append(np.linalg.norm(r[3:] * s["sig_r"]))
        outl[s["tag"]] = outl.get(s["tag"], 0) + (w < 1.0)
        count[s["tag"]] = count.get(s["tag"], 0) + 1

    # the map
    os.makedirs(args.out, exist_ok=True)
    out_tags = {}
    for tid in g.tag_ids:
        C = covs[tid]
        out_tags[tid] = {"T": tag_map.make_T(g.tags[tid]["R"], g.tags[tid]["t"]), "size_m": g.tag_size,
                         "position_std_m": np.sqrt(np.clip(np.diag(C)[3:], 0, None)),
                         "angle_std_deg": math.degrees(math.sqrt(max(np.linalg.eigvalsh((C[:3, :3] + C[:3, :3].T) / 2).max(), 0))),
                         "observations": count[tid]}
    map_path = os.path.join(args.out, args.map_name)
    tag_map.save(map_path, out_tags, source="slam_build_map.py, {} ({})".format(
        ", ".join(os.path.basename(os.path.normpath(r)) for r in args.runs), time.strftime("%Y-%m-%d %H:%M")))

    # report
    lines = ["SLAM tag map from {}".format(", ".join(args.runs)), ""]
    for run in g.runs:
        k_last = run["base"] + run["n"] - 1
        o = run["P"][run["kf_idx"][-1]]
        x = g.poses[k_last]
        lines.append("{}: the odometry's end was {:.3f} m and {:.1f} deg off where the optimised path ends".format(
            run["folder"], math.hypot(x[0] - o[0], x[1] - o[1]), math.degrees(abs(wrap(x[2] - wrap(o[2]))))))
    if g.calib:
        lines.append("")
        for run, sc in zip(g.runs, g.scales):
            lines.append("{}: the kart really drove x{:.4f} the distance the encoders said, and turned x{:.4f} "
                         "what the gyro said".format(run["folder"], sc[0], sc[1]))
        lines.append("  (from the tags; with several runs these should agree. In laptop_fusion.py that's "
                     "WHEEL_RADIUS x the first, GYRO_SCALE x the second)")
    lines.append("")
    lines.append("tag   x (m)    y (m)    z (m)   faces    sightings  position sd   angle sd   residual RMS     spread before -> after   down-weighted")
    for tid in g.tag_ids:
        Tm, e = out_tags[tid]["T"], out_tags[tid]
        lines.append("{:3d}  {:+.3f}  {:+.3f}  {:6.3f}  {:+6.1f}   {:6d}     {:5.1f} cm    {:5.2f} deg   {:4.1f} cm {:4.1f} deg   {:5.1f} cm -> {:4.1f} cm     {:4d}".format(
            tid, Tm[0, 3], Tm[1, 3], Tm[2, 3], tag_map.facing_deg(Tm), count[tid],
            100 * float(np.max(e["position_std_m"][:2])), e["angle_std_deg"],
            100 * math.sqrt(np.mean(np.square(res_t[tid]))), math.degrees(math.sqrt(np.mean(np.square(res_r[tid])))),
            100 * spread_before[tid], 100 * spread_after[tid], outl[tid]))
    lines += ["", "faces: the direction the tag faces on the floor (deg, counter-clockwise from +x)",
              "spread: how far apart its sightings put the tag (RMS), with the odometry alone vs after",
              "down-weighted: sightings off by more than --huber sd (orientation flips, bad detections)"]
    compare = None
    if args.compare:
        compare, _, cdata = tag_map.load(args.compare)
        lines += ["", "Compared with {} ({}):".format(args.compare, cdata.get("source", ""))]
        for tid in g.tag_ids:
            if tid in compare:
                A, B = out_tags[tid]["T"], compare[tid]
                d = A[:3, 3] - B[:3, 3]
                lines.append("  tag {:2d}: {:5.1f} cm apart on the floor, height {:+5.1f} cm, facing {:+5.1f} deg".format(
                    tid, 100 * math.hypot(d[0], d[1]), 100 * d[2], wrap(math.radians(tag_map.facing_deg(A) - tag_map.facing_deg(B))) * 180 / math.pi))
            else:
                lines.append("  tag {:2d}: not in that map".format(tid))
        for tid in sorted(set(compare) - set(g.tag_ids)):
            lines.append("  tag {:2d}: only in that map (not seen in these drives)".format(tid))
    report = "\n".join(lines)
    print("\n" + report)
    with open(os.path.join(args.out, "slam_report.txt"), "w") as f:
        f.write(report + "\n")

    # picture
    try:
        import cv2
        img = draw_map(g, paths, odo_paths, covs, compare)
        png = os.path.join(args.out, "slam_map.png")
        cv2.imwrite(png, img)
        print("\n[SLAM] Map: {}\n[SLAM] Picture: {}\n[SLAM] Report: {}".format(
            map_path, png, os.path.join(args.out, "slam_report.txt")))
        if not args.no_show:
            try:
                cv2.imshow("SLAM tag map (any key to close)", img)
                cv2.waitKey(0)
                cv2.destroyAllWindows()
            except cv2.error:
                pass
    except ImportError:
        print("\n[SLAM] Map: {} (no picture: opencv not installed)".format(map_path))


if __name__ == "__main__":
    main()
