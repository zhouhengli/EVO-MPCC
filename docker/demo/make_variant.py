#!/usr/bin/env python3
"""Write parameter and track files for the comparison runs, in the layout the planner expects.

no_vp: BO_params_icra.json with the velocity-prediction weight q_v set to 0.
mpcc:  the MPCC baseline parameters printed in Section V-B of the paper,
       theta = [Np, q_v, gamma, e_con, e_lag, q_dv, q_d_delta, q_dvp, xi]
             = [13, 0, 39.0, 5.8, 0.6, 2.8, 0.2, 0.5, 0.02],
       with the track centreline as reference line. The authors did not release this baseline. Here it runs in
       their planner, where v and v_p stay separate variables, and the centreline is the midpoint of the
       released left and right boundaries: an approximation.
"""
import json
import os
import shutil
import sys

import numpy as np

MPCC = {"vel_scale": 1.0, "overtaking": False, "N_p": 13, "q_v": 0, "gamma": 39.0, "q_cte": 5.8,
        "q_lag": 0.6, "q_dv": 2.8, "q_d_delta": 0.2, "q_dvp": 0.5, "alpha": 0.02}


def main():
    mode, workspace, home = sys.argv[1:4]
    params_dir = os.path.join(home, "f1tenth_ws/params/mpc")
    tracks = os.path.join(home, "f1tenth_ws/toolkit/tracks")
    os.makedirs(params_dir)
    shutil.copytree(os.path.join(workspace, "toolkit/tracks"), tracks)

    if mode == "no_vp":
        with open(os.path.join(workspace, "params/mpc/BO_params_icra.json"), encoding="utf-8") as handle:
            params = json.load(handle)
        params["q_v"] = 0
    elif mode == "mpcc":
        params = MPCC
        source = os.path.join(tracks, "trackwheV1racing/trackwheV1racing_")
        target = os.path.join(tracks, "trackwheV1center")
        os.makedirs(target)
        target = os.path.join(target, "trackwheV1center_")
        line = np.loadtxt(source + "centerline_waypoints.csv", delimiter=",")
        left = np.loadtxt(source + "left_waypoints.csv", delimiter=",")[:, :2]
        right = np.loadtxt(source + "right_waypoints.csv", delimiter=",")[:, :2]
        center = 0.5 * (left + right)
        loop = np.vstack((center[-2], center, center[1]))  # closed line: first point == last point
        np.savetxt(target + "centerline_waypoints.csv", np.column_stack((center, line[:, 2])), "%.6f", ",")
        np.savetxt(target + "center_derivates.csv", 0.5 * (loop[2:] - loop[:-2]), "%.6f", ",")
        np.savetxt(target + "left_waypoints.csv", left, "%.6f", ",")
        np.savetxt(target + "right_waypoints.csv", right, "%.6f", ",")
    else:
        sys.exit("unknown MODE " + mode)
    with open(os.path.join(params_dir, "BO_params_" + mode + ".json"), "w", encoding="utf-8") as handle:
        json.dump(params, handle)


if __name__ == "__main__":
    main()
