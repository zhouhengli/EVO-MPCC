#!/usr/bin/env python3
"""Run the upstream planner node unchanged, recording wall time, IPOPT status and cost of every solve."""
import atexit
import csv
import os
import sys
import time

import rospkg
import rospy

sys.path.insert(0, os.path.join(rospkg.RosPack().get_path("nonlinear_mpc_casadi"), "scripts"))
import Nonlinear_MPC  # noqa: E402
import Nonlinear_MPC_node  # noqa: E402

ROWS = []
UPSTREAM_SOLVE = Nonlinear_MPC.MPC.solve


def timed_solve(self, state, obstacles):
    start = time.perf_counter()
    result = UPSTREAM_SOLVE(self, state, obstacles)
    elapsed = 1e3 * (time.perf_counter() - start)
    stats = self.solver.stats()
    ROWS.append((rospy.Time.now().to_sec(), elapsed, int(stats["success"]), stats["iter_count"], result[3]))
    return result


def save():
    with open(os.path.join(os.environ["DEMO_OUT"], "solves.csv"), "w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(["time", "solve_ms", "success", "iterations", "cost"])
        writer.writerows(ROWS)


if __name__ == "__main__":
    Nonlinear_MPC.MPC.solve = timed_solve
    atexit.register(save)
    Nonlinear_MPC_node.MPCKinematicNode()
    rospy.on_shutdown(save)
    rospy.spin()
