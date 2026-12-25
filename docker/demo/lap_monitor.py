#!/usr/bin/env python3
"""Start the race, time the laps from the simulator's ground-truth pose and compare with the paper.

Lap times are differences of pose time stamps at the crossings of the start of the released reference line
(s = 0), interpolated between two poses. The lap that begins right after the standing start is reported
separately from the flying laps.
"""
import csv
import json
import os
import subprocess
import sys
import time

import numpy as np
import rospy
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float32

TRACK = "/home/ddrx/f1tenth_ws/toolkit/tracks/trackwheV1racing/trackwheV1racing_centerline_waypoints.csv"
DRIVE = "/vesc/high_level/ackermann_cmd_mux/input/nav_1"
PAPER_SIM_LAP = 16.12      # Table II, proposed OFR, simulation
PAPER_CAR_LAP = 17.05      # Table III, VPMPCC on the car
PAPER_LIMIT_LAP = 15.88    # Table III, vehicle limits (offline raceline)
PAPER_LENGTH = 62.8        # D_ref
PAPER_SOLVE_MS = 7.04      # Table III
LAP_TOLERANCE = 0.05
CONTROL_PERIOD_MS = 25.0   # upstream CONTROLLER_FREQ = 40 Hz


class Monitor:
    def __init__(self, laps):
        self.laps = laps
        table = np.loadtxt(TRACK, delimiter=",")
        self.line, self.ref_v = table[:, :2], table[:, 2]
        self.seg = np.diff(self.line, axis=0)
        self.seg_len = np.hypot(self.seg[:, 0], self.seg[:, 1])
        self.arc = np.concatenate(([0.0], np.cumsum(self.seg_len)))
        self.length = self.arc[-1]
        self.slip = 0.0
        self.rows, self.crossings = [], []
        self.collisions = 0
        self.commands = 0
        self.last = None
        self.go_time = None
        self.finished = False
        self.goal = rospy.Publisher("/move_base_simple/goal", PoseStamped, queue_size=1)
        rospy.Subscriber("/slip_angle", Float32, self.on_slip, queue_size=1)
        rospy.Subscriber("/wall_collision", Bool, self.on_collision, queue_size=10)
        rospy.Subscriber(DRIVE, AckermannDriveStamped, self.on_drive, queue_size=10)
        # /tracked_pose has no time stamp; the odometry message carries the same pose with one.
        rospy.Subscriber("/state_estimation/odom", Odometry, self.on_odom, queue_size=50)

    def on_slip(self, msg):
        self.slip = msg.data

    def on_drive(self, _msg):
        self.commands += 1

    def on_collision(self, msg):
        if msg.data and self.go_time is not None:
            self.collisions += 1

    def project(self, point):
        rel = point - self.line[:-1]
        frac = np.clip(np.sum(rel * self.seg, axis=1) / self.seg_len**2, 0.0, 1.0)
        dist = np.linalg.norm(rel - frac[:, None] * self.seg, axis=1)
        best = int(np.argmin(dist))
        return self.arc[best] + frac[best] * self.seg_len[best], dist[best]

    def on_odom(self, msg):
        if self.go_time is None or self.finished:
            return
        stamp = msg.header.stamp.to_sec()
        point = np.array([msg.pose.pose.position.x, msg.pose.pose.position.y])
        arc, dist = self.project(point)
        if self.last is not None and stamp > self.last[0]:
            step = arc - self.last[1]
            if step < -0.5 * self.length:   # crossed s = 0 forwards
                gap = self.length - self.last[1]
                self.crossings.append(self.last[0] + (stamp - self.last[0]) * gap / max(gap + arc, 1e-9))
                count = len(self.crossings)
                if count > 1:
                    lap = self.crossings[-1] - self.crossings[-2]
                    kind = "standing-start lap" if count == 2 else "flying lap %d" % (count - 2)
                    print("[demo] %s: %.3f s" % (kind, lap), flush=True)
                self.finished = count == self.laps + 2
        self.last = (stamp, arc)
        self.rows.append((stamp, point[0], point[1], arc, dist, msg.twist.twist.linear.x, self.slip))

    def run(self):
        pose_deadline = rospy.Time.now() + rospy.Duration(120)
        while self.commands < 40 and not rospy.is_shutdown():    # planner built and control loop running
            if rospy.Time.now() > pose_deadline:
                print("[demo] planner did not start", flush=True)
                return
            rospy.sleep(0.1)
        rospy.sleep(2.0)
        goal = PoseStamped()
        goal.header.frame_id = "map"
        goal.pose.orientation.w = 1.0
        self.go_time = rospy.Time.now().to_sec()
        self.goal.publish(goal)
        limit = self.go_time + 45.0 * (self.laps + 2)
        while not (self.finished or self.collisions or rospy.is_shutdown()):
            if rospy.Time.now().to_sec() > limit:
                print("[demo] time limit reached", flush=True)
                break
            rospy.sleep(0.05)

    def report(self, out):
        data = np.array(self.rows)
        laps = np.diff(self.crossings)
        flying = laps[1:]
        limit_lap = float(np.sum(2 * self.seg_len / (self.ref_v[1:] + self.ref_v[:-1])))
        summary = {"mode": os.environ["MODE"], "laps_s": laps.tolist(), "collisions": self.collisions,
                   "reference_length_m": float(self.length), "reference_lap_s": limit_lap}
        print("[demo] reference line %.2f m (paper %.1f), its velocity profile %.2f s (paper %.2f)"
              % (self.length, PAPER_LENGTH, limit_lap, PAPER_LIMIT_LAP))
        if len(data):
            np.savetxt(os.path.join(out, "trajectory.csv"), data, "%.5f", ",",
                       header="time,x,y,s,dist_to_reference,speed,slip_angle", comments="")
            last = self.crossings[1] if len(self.crossings) > 1 else data[0, 0]
            part = data[data[:, 0] >= last]
            summary.update(max_speed=float(part[:, 5].max()), max_deviation_m=float(part[:, 4].max()),
                           max_slip_rad=float(np.abs(part[:, 6]).max()), end_xy=data[-1, 1:3].tolist(),
                           pose_rate_hz=float((len(data) - 1) / (data[-1, 0] - data[0, 0])),
                           max_pose_gap_s=float(np.diff(data[:, 0]).max()))
            print("[demo] max speed %.2f m/s, max distance to reference %.3f m, max |slip| %.3f rad, "
                  "pose %.1f Hz (longest gap %.3f s), last position (%.2f, %.2f)"
                  % (summary["max_speed"], summary["max_deviation_m"], summary["max_slip_rad"],
                     summary["pose_rate_hz"], summary["max_pose_gap_s"], data[-1, 1], data[-1, 2]))
        checks = {"reference": abs(limit_lap / PAPER_LIMIT_LAP - 1) < 0.005
                  and abs(self.length / PAPER_LENGTH - 1) < 0.005,
                  "all_laps_no_collision": self.collisions == 0 and len(flying) >= self.laps}
        if len(flying):
            mean = float(flying.mean())
            summary.update(flying_mean_s=mean, flying_std_s=float(flying.std()), flying_min_s=float(flying.min()),
                           flying_max_s=float(flying.max()), percent_of_limits=100 * limit_lap / mean)
            checks["lap_time"] = abs(mean / PAPER_SIM_LAP - 1) <= LAP_TOLERANCE
            print("[demo] %d flying laps: mean %.3f s, std %.3f, min %.3f, max %.3f (paper: %.2f simulation, "
                  "%.2f car)" % (len(flying), mean, flying.std(), flying.min(), flying.max(), PAPER_SIM_LAP,
                                 PAPER_CAR_LAP))
            print("[demo] mean projected velocity %.2f m/s, %.2f %% of the vehicle limits (paper, car: 3.68, "
                  "93.18 %%)" % (self.length / mean, 100 * limit_lap / mean))
        else:
            checks["lap_time"] = False
        print("[demo] wall collisions: %d" % self.collisions)
        summary["checks"] = {key: bool(value) for key, value in checks.items()}
        return summary


def add_solver_times(summary, path):
    with open(path, encoding="utf-8") as handle:
        rows = list(csv.DictReader(handle))[1:]   # the first solve starts cold
    ms = np.array([float(row["solve_ms"]) for row in rows])
    failed = sum(row["success"] == "0" for row in rows)
    summary.update(solves=len(ms), solve_mean_ms=float(ms.mean()), solve_std_ms=float(ms.std()),
                   solve_max_ms=float(ms.max()), solves_not_converged=failed)
    summary["checks"]["real_time"] = bool(ms.mean() < CONTROL_PERIOD_MS)
    print("[demo] %d MPC solves: mean %.2f ms, std %.2f, max %.1f (paper: %.2f ms, std 4.64); %d not converged"
          % (len(ms), ms.mean(), ms.std(), ms.max(), PAPER_SOLVE_MS, failed))


def main():
    out = os.environ["DEMO_OUT"]
    rospy.init_node("lap_monitor", disable_signals=True)
    monitor = Monitor(int(sys.argv[1]))
    monitor.run()
    summary = monitor.report(out)
    subprocess.run(["rosnode", "kill", "/mpc_node"], stdout=subprocess.DEVNULL, check=False)
    solves = os.path.join(out, "solves.csv")
    for _ in range(100):
        if os.path.exists(solves):
            break
        time.sleep(0.1)
    time.sleep(1.0)
    if os.path.exists(solves):
        add_solver_times(summary, solves)
    summary["pass"] = len(summary["checks"]) == 4 and all(summary["checks"].values())
    print("[demo] checks: %s" % summary["checks"], flush=True)
    with open(os.path.join(out, "summary.json"), "w", encoding="utf-8") as handle:
        json.dump(summary, handle, indent=1)


if __name__ == "__main__":
    main()
