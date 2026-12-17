#!/usr/bin/env python3
"""Headless monitor for the AutoTrans simulation (payload_planner/replan.launch).

Waits for the simulator, the global map and the NMPC, sends one 2D goal on
/move_base_simple/goal (what RViz "2D Nav Goal" does in the README), then
records the drone and payload trajectories until the payload reaches the goal.
Reports flight time, the NMPC's own tracking RMSE (mpc/rmse_info), and the
minimum clearance of drone and payload to the obstacle point cloud.
"""
import json
import os
import sys

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from scipy.spatial import cKDTree
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Float64MultiArray


class Monitor:
    def __init__(self):
        self.goal = np.array([float(os.environ.get("DEMO_GOAL_X", "13.0")),
                              float(os.environ.get("DEMO_GOAL_Y", "-1.0"))])
        self.timeout = float(os.environ.get("DEMO_TIMEOUT", "120"))
        self.tol = float(os.environ.get("DEMO_GOAL_TOL", "0.5"))
        self.out_dir = os.environ.get("DEMO_OUT_DIR", ".")
        self.drone = None
        self.payload = None
        self.drone_hist = []
        self.payload_hist = []
        self.tree = None
        self.n_obs_pts = 0
        self.rmse = None
        self.recording = False
        rospy.Subscriber("/visual_slam/odom", Odometry, self.on_drone)
        rospy.Subscriber("/payload_odom", Odometry, self.on_payload)
        rospy.Subscriber("/map_generator/global_cloud", PointCloud2, self.on_map)
        rospy.Subscriber("/mpc_controller_node/mpc/rmse_info", Float64MultiArray, self.on_rmse)
        self.goal_pub = rospy.Publisher("/move_base_simple/goal", PoseStamped,
                                        queue_size=1, latch=True)

    @staticmethod
    def _pos(msg):
        p = msg.pose.pose.position
        return np.array([p.x, p.y, p.z])

    def on_drone(self, msg):
        self.drone = self._pos(msg)
        if self.recording:
            self.drone_hist.append(self.drone)

    def on_payload(self, msg):
        self.payload = self._pos(msg)
        if self.recording:
            self.payload_hist.append(self.payload)

    def on_map(self, msg):
        if self.tree is None:
            pts = np.array(list(point_cloud2.read_points(
                msg, field_names=("x", "y", "z"), skip_nans=True)))
            if len(pts):
                self.n_obs_pts = len(pts)
                self.tree = cKDTree(pts)

    def on_rmse(self, msg):
        self.rmse = list(msg.data)

    def wait_for(self, what, cond, limit):
        start = rospy.get_time()
        while not rospy.is_shutdown() and not cond():
            if rospy.get_time() - start > limit:
                print("[demo] timeout waiting for %s" % what, flush=True)
                return False
            rospy.sleep(0.1)
        print("[demo] got %s" % what, flush=True)
        return True

    def clearance(self, hist):
        if not hist or self.tree is None:
            return float("nan")
        d, _ = self.tree.query(np.array(hist))
        return float(d.min())

    def run(self):
        if not (self.wait_for("drone odom", lambda: self.drone is not None, 60)
                and self.wait_for("payload odom", lambda: self.payload is not None, 60)
                and self.wait_for("global map", lambda: self.tree is not None, 60)):
            return self.finish(False, "simulator not up")
        # let the planner's grid map and the NMPC hover settle
        rospy.sleep(5.0)
        start_xy = self.payload[:2].copy()
        print("[demo] payload start (%.2f, %.2f, %.2f), goal (%.2f, %.2f)" %
              (*self.payload, *self.goal), flush=True)
        msg = PoseStamped()
        msg.header.frame_id = "world"
        msg.header.stamp = rospy.Time.now()
        msg.pose.position.x, msg.pose.position.y = self.goal
        msg.pose.position.z = 0.0
        msg.pose.orientation.w = 1.0
        self.recording = True
        t0 = rospy.get_time()
        self.goal_pub.publish(msg)

        reached = False
        t_reach = None
        last_print = t0
        while not rospy.is_shutdown():
            now = rospy.get_time()
            dist = float(np.linalg.norm(self.payload[:2] - self.goal))
            if now - last_print >= 5.0:
                last_print = now
                print("[demo] t=%5.1f s payload (%.2f, %.2f, %.2f) dist-to-goal %.2f m" %
                      (now - t0, *self.payload, dist), flush=True)
            if not reached and dist < self.tol:
                reached = True
                t_reach = now - t0
                print("[demo] payload within %.2f m of goal at t=%.1f s" % (self.tol, t_reach),
                      flush=True)
            if reached and (self.rmse is not None or now - t0 > t_reach + 10.0):
                break
            if now - t0 > self.timeout:
                break
            rospy.sleep(0.05)
        self.recording = False

        drone_clear = self.clearance(self.drone_hist)
        payload_clear = self.clearance(self.payload_hist)
        path_len = float(np.sum(np.linalg.norm(np.diff(np.array(self.payload_hist), axis=0),
                                               axis=1))) if len(self.payload_hist) > 1 else 0.0
        summary = {
            "goal": self.goal.tolist(),
            "start_xy": start_xy.tolist(),
            "reached": reached,
            "time_to_goal_s": t_reach,
            "payload_path_length_m": path_len,
            "final_payload_dist_m": float(np.linalg.norm(self.payload[:2] - self.goal)),
            "min_clearance_drone_m": drone_clear,
            "min_clearance_payload_m": payload_clear,
            "obstacle_points": self.n_obs_pts,
            "mpc_rmse_info": self.rmse,
        }
        print("[demo] summary: " + json.dumps(summary), flush=True)
        if self.rmse:
            print("[demo] NMPC tracking RMSE drone %.3f m, payload %.3f m; max drone %.3f m, "
                  "payload %.3f m" % (self.rmse[0], self.rmse[1], self.rmse[4], self.rmse[5]),
                  flush=True)
        with open(os.path.join(self.out_dir, "result.json"), "w") as f:
            json.dump(summary, f, indent=2)
        ok = reached and payload_clear > 0.05 and drone_clear > 0.05
        why = ("payload reached goal in %.1f s over %.1f m, min clearance drone %.2f m / "
               "payload %.2f m" % (t_reach, path_len, drone_clear, payload_clear)) if reached \
            else "goal not reached within %.0f s" % self.timeout
        return self.finish(ok, why)

    @staticmethod
    def finish(ok, why):
        print("[demo] RESULT: %s (%s)" % ("PASS" if ok else "FAIL", why), flush=True)
        return 0 if ok else 1


def main():
    rospy.init_node("autotrans_demo", anonymous=True, disable_signals=True)
    sys.exit(Monitor().run())


if __name__ == "__main__":
    main()
