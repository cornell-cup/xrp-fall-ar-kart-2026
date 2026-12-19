"""
fusion_track_mapper.py

Makes a Track Builder track's AprilTag map, inside laptop_fusion.py. The game
(track_builder.gd) says when, with commands to laptop_fusion's control_thread:
    record      the starting circle was placed: start recording (what
                slam_record.py records) in the folder it gives
    lap_start   the kart drove out of the circle
    lap_end     the kart came back into it: recording stops KEEP_AFTER_LAP_S later
    build_map   the track is finished: work out where the tags are
                (fusion_slam_build_map.py) and write track_map.json in that folder

track_map.json is a tag map (fusion_tag_map.py) with two more entries, in the same
frame: metres, with the middle of the rear axle at (0, 0) facing +y when the
recording started, and the drift over the lap corrected:
    "start"     [x, y] of the kart (the point the game is sent) at that moment
    "lap_path"  [[x, y], ...] the kart's path from lap_start to lap_end
The game traces the track from lap_path, so the road and the tags agree, then
saves the tags next to the track in the track's own frame.
"""

import json
import math
import os
import threading
import time

import numpy as np

import fusion_slam_build_map as slam_build_map
import fusion_tag_map as tag_map

# Recording goes on this long after the lap ends, so the tags in view at the end
# are in it (a frame arrives CAMERA_LATENCY_S late). Not longer: the kart may be
# picked up while the track is being named
KEEP_AFTER_LAP_S = 1.0
# Standing still, only this many camera frames a second are kept: more say nothing new
STILL_FRAMES_PER_S = 4.0
# Tags seen less, or placed less surely, than this are left out of the map
MIN_SIGHTINGS = 5
MAX_POSITION_STD_M = 0.15


class TrackMapper:
    def __init__(self, log=print):
        self.log = log
        self.lock = threading.Lock()
        self.file = None
        self.folder = None
        self.recording = 0      # counts up with each recording
        self.ok = False         # whether the last build worked

    def start(self, folder, camera, config):
        """camera, config: the "camera" and "config" events' contents."""
        with self.lock:
            self._close()
            os.makedirs(folder, exist_ok=True)
            result = os.path.join(folder, "track_map.json")
            if os.path.exists(result):
                os.remove(result)
            self.folder = folder
            self.recording += 1
            self.file = open(os.path.join(folder, "events.jsonl"), "w")
            self.lap_start_t = self.lap_end_t = None
            self.totals, self.moved_t, self.last_frame_t = None, 0.0, 0.0
            now = time.time()
            self.file.write(json.dumps(dict(camera, kind="camera", t=now)) + "\n")
            self.file.write(json.dumps({"kind": "config", "t": now, "config": config}) + "\n")
        self.log(f"[Map] Recording a Track Builder lap to {folder}")

    def lap_start(self):
        with self.lock:
            self.lap_start_t, self.lap_end_t = time.time(), None

    def lap_end(self):
        with self.lock:
            self.lap_end_t = time.time()

    def tap(self, event):
        """Every twin_tap event; the ones the map is made from are kept."""
        if self.file is None or event["kind"] not in ("sensor", "detections"):
            return
        with self.lock:
            t = event["t"]
            if self.file is None or (self.lap_end_t is not None and t > self.lap_end_t + KEEP_AFTER_LAP_S):
                return
            if event["kind"] == "sensor":
                if event["text"].startswith("ENC"):
                    totals = event["text"].split(",")[3:5]
                    if totals != self.totals:
                        self.totals, self.moved_t = totals, t
            elif t - self.moved_t > 1.0:
                if t - self.last_frame_t < 1.0 / STILL_FRAMES_PER_S:
                    return
                self.last_frame_t = t
            self.file.write(json.dumps(event) + "\n")

    def _close(self):
        if self.file is not None:
            self.file.close()
            self.file = None

    def build(self):
        """Writes track_map.json; self.ok says whether it worked."""
        self.ok = False
        recording = self.recording
        lap = (self.lap_start_t, self.lap_end_t) if self.folder else (None, None)
        if None in lap:
            self.log("[Map] No finished lap was recorded, so no tag map")
            return
        # the recording goes on for a moment after the lap
        time.sleep(max(0.0, lap[1] + KEEP_AFTER_LAP_S - time.time()))
        try:
            # (a restart may start the next recording in the same file)
            with self.lock:
                if self.recording != recording:
                    return
                self._close()
                run = slam_build_map.Run(self.folder)
            self.ok = self._build(run, recording, *lap)
        # slam_build_map stops with SystemExit when a recording can't be used
        except (Exception, SystemExit) as e:
            self.log(f"[Map] Couldn't make the track's tag map: {e}")

    def _build(self, recording_run, recording, lap_start, lap_end):
        folder = recording_run.folder
        args = slam_build_map.arg_parser().parse_args([folder])
        g = slam_build_map.build_graph([recording_run], args)
        g.optimize()
        covs = g.tag_covariances()
        tags = {}
        for tid in g.tag_ids:
            std = np.sqrt(np.clip(np.diag(covs[tid])[3:], 0, None))
            n = sum(s["tag"] == tid for s in g.sightings)
            if n >= MIN_SIGHTINGS and std.max() <= MAX_POSITION_STD_M:
                tags[tid] = {"T": tag_map.make_T(g.tags[tid]["R"], g.tags[tid]["t"]),
                             "size_m": g.tag_size, "position_std_m": std, "observations": n}
        if not tags:
            raise ValueError("no tag was seen well enough")

        # the path: the corrected rear axle, moved on to the point the game is sent
        run = g.runs[0]
        axle = g.corrected_paths()[0]
        kf = run["kf_idx"]
        turn = np.unwrap([slam_build_map.wrap(g.poses[run["base"] + k][2] - run["P"][i][2]) for k, i in enumerate(kf)])
        heading = run["P"][:, 2] + np.interp(run["T"], run["T"][kf], turn)
        ahead = g.output_ahead
        kart = axle + ahead * np.stack([np.cos(heading), np.sin(heading)], axis=1)
        on_lap = (run["T"] >= lap_start) & (run["T"] <= lap_end)
        # a point every centimetre or so is plenty
        path, last = [], None
        for p in kart[on_lap]:
            if last is None or math.hypot(*(p - last)) >= 0.01:
                path.append([round(float(v), 4) for v in p])
                last = p
        if len(path) < 10:
            raise ValueError("the lap's path is missing from the recording")

        out = os.path.join(folder, "track_map.json")
        tag_map.save(out + ".tmp", tags, source="Track Builder lap, " + time.strftime("%Y-%m-%d %H:%M"))
        with open(out + ".tmp") as f:
            data = json.load(f)
        data["start"] = [round(float(v), 4) for v in kart[0]]
        data["lap_path"] = path
        with open(out + ".tmp", "w") as f:
            json.dump(data, f)
        with self.lock:
            if self.recording != recording:
                return False    # the player restarted; this lap isn't wanted
            os.replace(out + ".tmp", out)
        self.log(f"[Map] Track map made: tags {sorted(tags)}, odometry scale {g.scales[0][0]:.3f}")
        return True
