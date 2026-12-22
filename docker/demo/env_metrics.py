#!/usr/bin/env python3
"""Environment metrics of AvoidBench, Fig. 5(c) of the paper, without a planner.

Uses the authors' own modules: avoidbridge (Unity interface) to generate the maps and
export their point clouds, and avoidmetrics (C++) to compute traversability and
relative gap size. Map parameters follow AvoidManage::getMissionParam: for map k,
srand(seed * k), then radius and Unity seed are drawn from rand().
"""
import argparse
import ctypes
import csv
import json
import os
import subprocess
import sys
import tempfile
import time

import numpy as np
import yaml
from scipy.stats import spearmanr

from avoidbridge import AvoidbenchBridge, mission_parameter, quadStateEstimate
from avoidmetrics import AvoidMetrics, AvoidMission

LIBC = ctypes.CDLL("libc.so.6")


def map_params(cfg, k):
    """Same draws as getMissionParam() for the k-th map (k starts at 1)."""
    mission = cfg["mission"]
    LIBC.srand(mission["seed"] * k)
    ratio = (LIBC.rand() % 200) / 200.0
    par = mission_parameter()
    par.trials = 1
    par.m_radius = mission["radius_origin"] + mission["radius_area"] * ratio
    par.m_seed = LIBC.rand() % 200
    par.m_opacity = ratio
    par.m_pc_file_name = "envmetrics%02d" % k
    # No flight here. avoidmetrics also runs A* between these points, for more than ten minutes when one of them is
    # inside an obstacle, so they are neighbours. Traversability and gap size do not depend on them.
    par.m_start_point = [0.0, 3.0, 2.0, 0.0]
    par.m_end_point = [0.0, 3.0, 2.0]
    return par


def is_complete(path):
    """True when the binary PLY (x, y, z floats) has all the vertices its header announces."""
    with open(path, "rb") as stream:
        head = stream.read(1024)
    end = head.find(b"end_header")
    if end < 0:
        return False
    count = int(head.split(b"element vertex")[1].split()[0])
    return os.path.getsize(path) >= end + 11 + 12 * count


def wait_file(path, bridge, state, quiet=3.0, timeout=180.0):
    """Render until the point cloud is complete and has not been written for some seconds.

    The bridge repeats its request every 10 ms until Unity answers, so Unity can write the same
    file several times. AvoidManage sleeps 5 s here for the same reason.
    """
    start = time.time()
    while time.time() - start < timeout:
        bridge.updateUnity(state)
        if (bridge.finish_pc_save and os.path.exists(path) and is_complete(path)
                and time.time() - os.path.getmtime(path) > quiet):
            return
        time.sleep(0.05)
    raise RuntimeError("no point cloud at " + path)


def spawn(bridge, state, frames=600, settle=40):
    """Ask for new obstacles until Unity confirms (as AvoidManage does), then render some frames."""
    for _ in range(3):  # leave the confirmation of the previous map behind
        bridge.updateUnity(state)
    for _ in range(frames):
        bridge.SpawnNewObs()
        bridge.updateUnity(state)
        if bridge.ifSceneChanged():
            for _ in range(settle):
                bridge.updateUnity(state)
            return True
    return False


def judge(scene, rows, paper):
    rgs = np.array([r[2] for r in rows])
    trav = np.array([r[3] for r in rows])
    ref = np.array(sorted(paper[scene]))
    rho = spearmanr(rgs, trav).correlation
    ref_rho = spearmanr(ref[:, 0], ref[:, 1]).correlation
    print("[demo] %s: traversability mean %.2f range %.2f..%.2f, Spearman %.3f | paper mean %.2f range %.2f..%.2f, Spearman %.3f"
          % (scene, trav.mean(), trav.min(), trav.max(), rho,
             ref[:, 1].mean(), ref[:, 1].min(), ref[:, 1].max(), ref_rho))
    if scene == "indoor":
        err = trav - np.interp(rgs, ref[:, 0], ref[:, 1])
        print("[demo] indoor: difference to the paper's curve: mean %.3f, mean absolute %.3f, max %.3f"
              % (err.mean(), np.abs(err).mean(), np.abs(err).max()))
        return np.abs(err).mean() <= 0.6 and rho >= 0.90
    return abs(trav.mean() - ref[:, 1].mean()) <= 1.0 and trav.min() >= 3.0 and trav.max() <= 13.0


def generate(cfg, config, clouds, n_maps):
    """Let Unity build every map and export its point cloud."""
    bridge = AvoidbenchBridge(config)
    state = quadStateEstimate()
    state.setStateEstimate(np.array([0.0, 0.0, 10.0]), np.array([0.0, 0.0, 0.0, 1.0]), np.zeros(3), 1.0)
    if not bridge.updateUnity(state):
        raise RuntimeError("Unity is not connected")
    box, origin = np.array(cfg["unity"]["range"], float), np.array(cfg["unity"]["origin"], float)
    for k in range(1, n_maps + 1):
        par = map_params(cfg, k)
        cloud = os.path.join(clouds, par.m_pc_file_name + ".ply")
        if os.path.exists(cloud):
            os.remove(cloud)
        bridge.setParamFromMission(par)
        bridge.spawnObstacles()
        if not spawn(bridge, state):
            raise RuntimeError("Unity did not confirm the new map")
        bridge.finish_pc_save = False
        bridge.getPointCloud("", box, origin)
        time.sleep(0.05)
        wait_file(cloud, bridge, state)
        print("[cloud] map %2d: %d bytes" % (k, os.path.getsize(cloud)), flush=True)
    return bridge, state


def measure(cfg, config, k):
    """Metrics of map k with the authors' avoidmetrics; runs in its own process and folder."""
    result_file = os.environ["AVOIDBENCH_PATH"] + "/avoidmetrics/data/metrics_out.txt"
    metrics = AvoidMetrics(config)
    metrics.run()
    metrics.setMissions(AvoidMission(config, map_params(cfg, k), k - 1))
    lines = []
    while not lines or not lines[0].endswith("\n"):
        time.sleep(0.2)
        if os.path.exists(result_file):
            with open(result_file) as stream:
                lines = stream.readlines()


def measure_all(args, clouds, n_maps, jobs):
    """Run measure() for all maps, `jobs` at a time (one outdoor map takes minutes)."""
    pending, running, found = list(range(1, n_maps + 1)), {}, {}
    with tempfile.TemporaryDirectory() as root:
        while pending or running:
            while pending and len(running) < jobs:
                k = pending.pop(0)
                base = os.path.join(root, str(k))
                os.makedirs(base + "/avoidmetrics/data")
                os.symlink(clouds, base + "/avoidmetrics/point_clouds_data")
                running[k] = subprocess.Popen(
                    [sys.executable, os.path.abspath(__file__), args.scene, args.config, args.out, "--map", str(k)],
                    env=dict(os.environ, AVOIDBENCH_PATH=base))
            time.sleep(0.3)
            for k in [key for key, proc in running.items() if proc.poll() is not None]:
                if running.pop(k).returncode != 0:
                    raise RuntimeError("metrics failed for map %d" % k)
                with open(os.path.join(root, str(k), "avoidmetrics/data/metrics_out.txt")) as stream:
                    found[k] = [float(v) for v in stream.read().split()]
                print("[map] %s %2d RGS %.3f traversability %.3f" % (args.scene, k, found[k][3], found[k][2]),
                      flush=True)
    return found


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("scene", choices=["indoor", "outdoor"])
    parser.add_argument("config")
    parser.add_argument("out")
    parser.add_argument("--maps", type=int, default=30)
    parser.add_argument("--jobs", type=int, default=3)
    parser.add_argument("--map", type=int, default=0, help="internal: measure only this map")
    args = parser.parse_args()
    with open(args.config) as stream:
        cfg = yaml.safe_load(stream)
    if args.map:
        measure(cfg, args.config, args.map)
        # The C++ modules abort ("double free") when Python destroys them: leave without destructors.
        os._exit(0)
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "paper_fig5c.json")) as stream:
        paper = json.load(stream)

    clouds = os.environ["AVOIDBENCH_PATH"] + "/avoidmetrics/point_clouds_data"
    # Keep both objects alive: destroying them from Python aborts the process ("double free").
    keep = generate(cfg, args.config, clouds, args.maps)
    found = measure_all(args, clouds, args.maps, args.jobs)
    print("[demo] %s: %d maps measured (Unity connected: %s)" % (args.scene, len(found), len(keep) == 2))
    rows = []
    for k in sorted(found):
        par = map_params(cfg, k)
        cloud = os.path.join(clouds, par.m_pc_file_name + ".ply")
        rows.append([k, par.m_radius, found[k][3], found[k][2], par.m_seed, os.path.getsize(cloud)])
        os.remove(cloud)
    with open(args.out, "w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["map", "poisson_radius", "relative_gap_size", "traversability", "unity_seed", "ply_bytes"])
        writer.writerows(rows)
    good = judge(args.scene, rows, paper)
    print("[demo] %s RESULT: %s" % (args.scene, "PASS" if good else "FAIL"), flush=True)
    os._exit(0 if good else 2)


if __name__ == "__main__":
    main()
