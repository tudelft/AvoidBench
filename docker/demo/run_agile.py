#!/usr/bin/env python3
"""Start network, Unity and simulation; stop when all trials are recorded.

run_agile.py LAUNCH OUT_DIR METRICS_FILE N_TRIALS UNITY_BINARY
"""
import os
import signal
import subprocess
import sys
import time

PLANNER = "/ws/src/agile_autonomy/planner_learning"


def count(path):
    if not os.path.exists(path):
        return 0
    with open(path) as stream:
        return len(stream.read().splitlines())


def main():
    launch, out, result, trials, unity = sys.argv[1:6]
    trials = int(trials)
    limit = 300 + 150 * trials
    procs, logs = [], []

    def start(name, cmd, cwd=None):
        log = open(os.path.join(out, name + ".log"), "w")
        logs.append(log)
        procs.append((name, subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, cwd=cwd,
                                             start_new_session=True)))

    start("roscore", ["roscore"])
    time.sleep(4)
    start("unity_agile", ["vglrun", unity, "-force-glcore", "-input-port", "10255", "-output-port", "10256",
                          "-logFile", os.path.join(out, "unity_agile_player.log")])
    start("agile_ros", ["roslaunch", launch])
    # The planner's input timer dies if it fires before the first odometry message, so wait for one.
    subprocess.run(["timeout", "120", "rostopic", "echo", "-n1", "/hummingbird/ground_truth/odometry/header"],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)
    start("network", ["python3", "test_trajectories.py", "--settings_file=config/test_settings.yaml"], cwd=PLANNER)
    begin, done = time.time(), 0
    while done < trials and time.time() - begin < limit:
        time.sleep(2)
        dead = [name for name, proc in procs if proc.poll() is not None]
        if dead:
            print("[demo] ended early:", dead)
            break
        now = count(result)
        if now != done:
            done = now
            with open(result) as stream:
                print("[trial] %d/%d %4.0f s: %s" % (done, trials, time.time() - begin,
                                                     stream.read().splitlines()[-1]), flush=True)
    time.sleep(3)
    for _, proc in reversed(procs):
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
    time.sleep(6)
    for _, proc in procs:
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGKILL)
    for log in logs:
        log.close()


if __name__ == "__main__":
    main()
