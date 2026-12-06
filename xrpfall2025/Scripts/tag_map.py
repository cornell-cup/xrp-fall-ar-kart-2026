"""
tag_map.py

The AprilTag map: where each tag is on the track, as a JSON file
(tag_map.json), and the small amount of maths to go between that file and the
4x4 transforms laptop_fusion.py uses (TAG_WORLD).

Written by Scripts/slam_build_map.py, read by laptop_fusion.py at startup.

File format:
{
  "version": 1,
  "world_frame": "...",     the map frame (see WORLD_FRAME)
  "tag_frame": "...",       the tag frame convention (see TAG_FRAME)
  "family": "tag36h11",
  "source": "...",          how it was made
  "tags": {
    "3": {
      "size_m": 0.08576,                    the black square's side
      "position_m": [x, y, z],              the tag's centre in the map frame
      "orientation_wxyz": [w, x, y, z],     the tag frame's rotation in the map frame (unit quaternion)
      "position_std_m": [sx, sy, sz],       1 sd uncertainty (optional)
      "angle_std_deg": a,                   1 sd uncertainty of its orientation (optional)
      "observations": n                     how many sightings made it (optional)
    }, ...
  }
}

The pose of tag N is the transform from its tag frame to the map frame,
exactly what TAG_WORLD[N] holds (trans_G_A in laptop_fusion.py).
"""

import json
import math
import os

import numpy as np

WORLD_FRAME = ("fusion map frame: x, y on the floor in metres, z up; the kart starts "
               "at (0, 0) facing +y (90 deg)")
TAG_FRAME = ("pupil_apriltags: origin at the tag centre, x right and y down as seen "
             "from in front, z into the tag (away from a camera facing it)")
VERSION = 1


# ------------------------------------------------------------------ rotations
def quat_to_rot(q):
    """[w, x, y, z] (any length, normalised here) -> 3x3 rotation matrix."""
    w, x, y, z = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def rot_to_quat(R):
    """3x3 rotation matrix -> [w, x, y, z] with w >= 0."""
    R = np.asarray(R, float)
    tr = np.trace(R)
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        q = [(R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s]
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        q = [(R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s]
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        q = [(R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s]
    q = np.array(q)
    q /= np.linalg.norm(q)
    return q if q[0] >= 0 else -q


def make_T(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def facing_deg(T):
    """Which way a tag faces on the floor (the direction a camera looking
    straight at it would come from), in degrees counter-clockwise from +x.
    The tag's z axis points into it, so it faces along -z."""
    n = -np.asarray(T)[:3, 2]
    return math.degrees(math.atan2(n[1], n[0]))


# ------------------------------------------------------------------ file
def save(path, tags, source="", family="tag36h11"):
    """tags: {id: {"T": 4x4, "size_m": s, optional "position_std_m", "angle_std_deg", "observations"}}"""
    out = {"version": VERSION, "world_frame": WORLD_FRAME, "tag_frame": TAG_FRAME,
           "family": family, "source": source, "tags": {}}
    for tid in sorted(tags, key=int):
        e = tags[tid]
        T = np.asarray(e["T"], float)
        d = {"size_m": float(e.get("size_m", 0.0)),
             "position_m": [round(float(v), 5) for v in T[:3, 3]],
             "orientation_wxyz": [round(float(v), 6) for v in rot_to_quat(T[:3, :3])]}
        if "position_std_m" in e:
            d["position_std_m"] = [round(float(v), 5) for v in np.atleast_1d(e["position_std_m"])]
        if "angle_std_deg" in e:
            d["angle_std_deg"] = round(float(e["angle_std_deg"]), 3)
        if "observations" in e:
            d["observations"] = int(e["observations"])
        out["tags"][str(int(tid))] = d
    with open(path, "w") as f:
        json.dump(out, f, indent=2)


def load(path):
    """-> ({id: 4x4 tag-to-map transform}, {id: entry dict}, file dict)."""
    with open(path) as f:
        data = json.load(f)
    if data.get("version") != VERSION:
        raise ValueError("{}: unknown tag map version {}".format(path, data.get("version")))
    if data.get("tag_frame") and data["tag_frame"] != TAG_FRAME:
        raise ValueError("{}: tag frame convention isn't pupil_apriltags':\n  {}".format(path, data["tag_frame"]))
    world, entries = {}, {}
    for k, e in data.get("tags", {}).items():
        world[int(k)] = make_T(quat_to_rot(e["orientation_wxyz"]), e["position_m"])
        entries[int(k)] = e
    return world, entries, data


def load_tag_world(path, fallback=None, tag_size=None, log=print):
    """TAG_WORLD for laptop_fusion.py: from the map file if there is one, else
    `fallback` (the hand-measured transforms)."""
    if path and os.path.exists(path):
        try:
            world, entries, data = load(path)
        except (ValueError, KeyError, OSError) as e:
            log("[Tags] Couldn't read {} ({}); using the hand-measured tag positions".format(path, e))
            return fallback
        log("[Tags] {} tags from {} ({})".format(len(world), path, data.get("source", "")))
        if tag_size:
            odd = [k for k, e in entries.items() if e.get("size_m") and abs(e["size_m"] - tag_size) > 1e-4]
            if odd:
                log("[Tags] WARNING tags {} are a different size in the map than TAG_SIZE ({} m): "
                    "the detector assumes TAG_SIZE for all of them".format(odd, tag_size))
        return world
    log("[Tags] No tag map at {}; using the hand-measured tag positions".format(path))
    return fallback


if __name__ == "__main__":
    # quick look at a map: python Scripts/tag_map.py tag_map.json
    import sys
    world, entries, data = load(sys.argv[1])
    print("{} ({})".format(sys.argv[1], data.get("source", "")))
    for k in sorted(world):
        T, e = world[k], entries[k]
        print("  tag {:2d}: x {:+.3f}  y {:+.3f}  z {:.3f} m   faces {:+6.1f} deg   {} sightings".format(
            k, T[0, 3], T[1, 3], T[2, 3], facing_deg(T), e.get("observations", "?")))
