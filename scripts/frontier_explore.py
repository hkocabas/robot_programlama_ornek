#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
frontier_explore.py

A from-scratch implementation of Frontier-Based Exploration (Yamauchi, 1997)
for the TurtleBot3 running gmapping SLAM + move_base.

Pipeline (repeated at ``exploration_rate`` Hz):

  1. Read the OccupancyGrid coming from gmapping on /map.
  2. Mark "frontier" cells: free cells (value 0) that touch unknown cells (-1).
  3. Cluster adjacent frontier cells into regions with an 8-connected flood fill.
  4. Pick the best region (nearest to the robot, or the largest one).
  5. Send its centroid to move_base as a navigation goal.
  6. Repeat until no frontiers remain -> the whole map has been covered.

Everything is plain Python + numpy, so the algorithm stays transparent and easy
to follow. The frontiers are published as an RViz MarkerArray on /frontiers.
"""

import math
import os
import subprocess

import numpy as np
import rospy
import actionlib
import tf

from geometry_msgs.msg import Pose, Point, Quaternion
from nav_msgs.msg import OccupancyGrid
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from visualization_msgs.msg import Marker, MarkerArray


def yaw_to_quaternion(yaw):
    """Return a geometry_msgs/Quaternion that rotates about Z by ``yaw``."""
    return Quaternion(x=0.0, y=0.0,
                      z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))


class FrontierExplorer(object):
    """Frontier-based autonomous explorer for a differential-drive robot."""

    # Values used inside nav_msgs/OccupancyGrid.data
    OCC_UNKNOWN = -1
    OCC_FREE = 0

    def __init__(self):
        # ---------------------------- Parameters --------------------------- #
        self.map_topic = rospy.get_param("~map_topic", "/map")
        self.map_frame = rospy.get_param("~map_frame", "map")
        self.robot_base_frame = rospy.get_param("~robot_base_frame", "base_footprint")

        self.min_frontier_size = int(rospy.get_param("~minimum_frontier_size", 10))
        self.strategy = str(rospy.get_param("~selection_strategy", "nearest")).lower()
        self.exploration_rate = float(rospy.get_param("~exploration_rate", 1.0))
        self.goal_timeout = float(rospy.get_param("~goal_timeout", 60.0))
        self.blacklist_radius = float(rospy.get_param("~blacklist_radius", 0.5))
        # A frontier counts as "explored" once the robot is this close (m) to it.
        # Frontier centroids often sit in the inflated band around a wall, where
        # move_base can never satisfy its tight (5 cm) xy_goal_tolerance, so we
        # stop waiting for the action server and move to the next frontier.
        self.goal_reached_tolerance = float(
            rospy.get_param("~goal_reached_tolerance", 0.5))
        # Stuck detection: cancel a goal if the robot moves less than
        # ``stuck_distance`` (m) during ``stuck_timeout`` (s).
        self.stuck_timeout = float(rospy.get_param("~stuck_timeout", 15.0))
        self.stuck_distance = float(rospy.get_param("~stuck_distance", 0.1))
        self.auto_save = bool(rospy.get_param("~auto_save", False))
        self.save_map_path = str(rospy.get_param("~save_map_path", ""))

        # ------------------------------ State ------------------------------ #
        self.latest_map = None        # last received nav_msgs/OccupancyGrid
        self.navigating = False       # is move_base currently driving?
        self.goal_sent_time = None
        self.active_frontier = None   # frontier we are currently driving to
        self.blacklist = []           # list of (x, y) goals that failed
        self.ever_found_frontier = False
        self.exploration_done = False

        # Progress / proximity bookkeeping for the currently active goal.
        self._proximity_reached = False   # cancelled because we were close enough
        self._last_progress_pose = None   # (x, y) when progress was last seen
        self._last_progress_time = None   # rospy.Time of that progress

        # ---------------------------- ROS I/O ------------------------------ #
        self.tf_listener = tf.TransformListener()

        self.map_sub = rospy.Subscriber(self.map_topic, OccupancyGrid,
                                        self.map_callback, queue_size=1)
        self.marker_pub = rospy.Publisher("/frontiers", MarkerArray, queue_size=1)

        self.nav_client = actionlib.SimpleActionClient("move_base", MoveBaseAction)
        rospy.loginfo("Waiting for the move_base action server ...")
        self.nav_client.wait_for_server()
        rospy.loginfo("Connected to move_base.")

        rospy.loginfo("Frontier explorer ready (strategy=%s, min_frontier_size=%d).",
                      self.strategy, self.min_frontier_size)

    # ------------------------------------------------------------------ #
    def map_callback(self, msg):
        """Cache the most recent occupancy grid."""
        self.latest_map = msg

    # ------------------------------------------------------------------ #
    def get_robot_pose(self):
        """Return the robot (x, y) in the map frame, or ``None`` if unknown."""
        try:
            self.tf_listener.waitForTransform(
                self.map_frame, self.robot_base_frame, rospy.Time(0),
                rospy.Duration(1.0))
            trans, _rot = self.tf_listener.lookupTransform(
                self.map_frame, self.robot_base_frame, rospy.Time(0))
            return trans[0], trans[1]
        except (tf.Exception, tf.LookupException,
                tf.ConnectivityException, tf.ExtrapolationException):
            return None

    # ------------------------------------------------------------------ #
    @staticmethod
    def detect_frontier_cells(grid):
        """
        Vectorised frontier detection.

        ``grid`` is a 2-D int numpy array of occupancy values (rows x cols).
        Returns a boolean array that is True wherever a *free* cell is
        8-connected to at least one *unknown* cell.
        """
        free = grid == FrontierExplorer.OCC_FREE
        unknown = grid == FrontierExplorer.OCC_UNKNOWN

        # Pad by one cell so the neighbour comparisons stay inside the array.
        padded = np.pad(unknown, 1, mode="constant", constant_values=False)
        rows, cols = grid.shape

        touches_unknown = np.zeros_like(unknown, dtype=bool)
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                if dr == 0 and dc == 0:
                    continue
                touches_unknown |= padded[1 + dr:1 + dr + rows,
                                          1 + dc:1 + dc + cols]

        return free & touches_unknown

    # ------------------------------------------------------------------ #
    @staticmethod
    def cluster_cells(cells):
        """
        Group (row, col) tuples into 8-connected clusters with an iterative
        flood fill (BFS). Returns a list of clusters (each a list of tuples).
        """
        remaining = set(cells)
        clusters = []

        while remaining:
            seed = remaining.pop()
            stack = [seed]
            cluster = [seed]
            while stack:
                r, c = stack.pop()
                for dr in (-1, 0, 1):
                    for dc in (-1, 0, 1):
                        if dr == 0 and dc == 0:
                            continue
                        neighbour = (r + dr, c + dc)
                        if neighbour in remaining:
                            remaining.remove(neighbour)
                            stack.append(neighbour)
                            cluster.append(neighbour)
            clusters.append(cluster)
        return clusters

    # ------------------------------------------------------------------ #
    def find_frontiers(self):
        """
        Detect and cluster frontiers from the latest map.

        Returns a list of dicts::

            {'centroid': (wx, wy), 'size': n_cells, 'cells': [(r, c), ...]}
        """
        if self.latest_map is None:
            return []

        info = self.latest_map.info
        width, height = info.width, info.height
        resolution = info.resolution
        origin = info.origin.position

        grid = np.array(self.latest_map.data, dtype=np.int16).reshape((height, width))

        frontier_mask = self.detect_frontier_cells(grid)
        cell_coords = np.argwhere(frontier_mask)          # (row, col) pairs
        if cell_coords.size == 0:
            return []

        clusters = self.cluster_cells([tuple(map(int, rc)) for rc in cell_coords])

        frontiers = []
        for cluster in clusters:
            if len(cluster) < self.min_frontier_size:
                continue
            rows = [cell[0] for cell in cluster]
            cols = [cell[1] for cell in cluster]
            cx = origin.x + (sum(cols) / float(len(cols)) + 0.5) * resolution
            cy = origin.y + (sum(rows) / float(len(rows)) + 0.5) * resolution
            frontiers.append({
                "centroid": (cx, cy),
                "size": len(cluster),
                "cells": cluster,
            })
        return frontiers


    # ------------------------------------------------------------------ #
    def is_blacklisted(self, point):
        """True if ``point`` is close to a frontier we already failed to reach."""
        for bx, by in self.blacklist:
            if math.hypot(point[0] - bx, point[1] - by) < self.blacklist_radius:
                return True
        return False

    # ------------------------------------------------------------------ #
    def select_frontier(self, frontiers, robot_pose):
        """Return the best frontier dict according to ``self.strategy``."""
        if not frontiers:
            return None

        candidates = [f for f in frontiers if not self.is_blacklisted(f["centroid"])]
        if not candidates:
            # Every frontier is blacklisted -> clear the list so we do not
            # get permanently stuck, then try again with all of them.
            rospy.loginfo("All frontiers blacklisted; clearing blacklist to recover.")
            self.blacklist = []
            candidates = frontiers

        if self.strategy == "largest":
            return max(candidates, key=lambda f: f["size"])

        # Default: choose the frontier nearest to the robot.
        if robot_pose is None:
            return candidates[0]
        rx, ry = robot_pose
        return min(candidates,
                   key=lambda f: math.hypot(f["centroid"][0] - rx,
                                            f["centroid"][1] - ry))

    # ------------------------------------------------------------------ #
    def publish_markers(self, frontiers, goal):
        """Visualise every frontier (blue spheres) and the chosen goal (green)."""
        marker_array = MarkerArray()

        clear = Marker()
        clear.action = Marker.DELETEALL
        marker_array.markers.append(clear)

        now = rospy.Time.now()
        for i, frontier in enumerate(frontiers):
            m = Marker()
            m.header.frame_id = self.map_frame
            m.header.stamp = now
            m.ns = "frontiers"
            m.id = i
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position = Point(x=frontier["centroid"][0],
                                    y=frontier["centroid"][1], z=0.05)
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.15
            m.color.r, m.color.g, m.color.b, m.color.a = 0.0, 0.4, 1.0, 0.8
            marker_array.markers.append(m)

        if goal is not None:
            m = Marker()
            m.header.frame_id = self.map_frame
            m.header.stamp = now
            m.ns = "goal"
            m.id = 0
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position = Point(x=goal["centroid"][0],
                                    y=goal["centroid"][1], z=0.1)
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.30
            m.color.r, m.color.g, m.color.b, m.color.a = 0.0, 1.0, 0.0, 0.9
            marker_array.markers.append(m)

        self.marker_pub.publish(marker_array)

    # ------------------------------------------------------------------ #
    def send_goal(self, frontier, robot_pose):
        """Send the frontier centroid to move_base as a navigation goal."""
        gx, gy = frontier["centroid"]

        # Face from the robot toward the frontier (cosmetic for exploration).
        if robot_pose is not None:
            yaw = math.atan2(gy - robot_pose[1], gx - robot_pose[0])
        else:
            yaw = 0.0

        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = self.map_frame
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose = Pose(position=Point(x=gx, y=gy, z=0.0),
                                     orientation=yaw_to_quaternion(yaw))

        # Mark as navigating *before* sending, so a very fast done callback
        # cannot be overwritten by a late assignment.
        self.navigating = True
        self.active_frontier = frontier
        self.goal_sent_time = rospy.Time.now()
        self._proximity_reached = False
        self._last_progress_pose = robot_pose
        self._last_progress_time = self.goal_sent_time
        self.nav_client.send_goal(goal, done_cb=self._goal_done_cb)

        rospy.loginfo("Exploring -> goal (%.2f, %.2f), frontier size=%d",
                      gx, gy, frontier["size"])

    # ------------------------------------------------------------------ #
    def _goal_done_cb(self, state, result):
        """Called by actionlib when the current navigation goal finishes."""
        self.navigating = False
        frontier = self.active_frontier
        self.active_frontier = None
        self._last_progress_pose = None
        self._last_progress_time = None

        # We cancelled the goal because the robot was already close enough to
        # the frontier: treat it as explored (and blacklist so we do not pick
        # the same spot again immediately).
        if self._proximity_reached:
            self._proximity_reached = False
            if frontier is not None:
                rospy.loginfo(
                    "Frontier (%.2f, %.2f) reached within tolerance; blacklisting.",
                    frontier["centroid"][0], frontier["centroid"][1])
                self.blacklist.append(frontier["centroid"])
            return

        if state == actionlib.GoalStatus.SUCCEEDED:
            rospy.loginfo("Reached exploration goal.")
        elif frontier is not None:
            rospy.logwarn("Goal (%.2f, %.2f) ended with state=%d; blacklisting it.",
                          frontier["centroid"][0], frontier["centroid"][1], state)
            self.blacklist.append(frontier["centroid"])
        else:
            rospy.logwarn("Goal ended with state=%d.", state)


    # ------------------------------------------------------------------ #
    def save_map(self):
        """Save the current map with map_server's map_saver."""
        path = self.save_map_path
        if not path:
            path = os.path.join(os.path.expanduser("~"), "frontier_map")
        try:
            rospy.loginfo("Saving map to %s.{pgm,yaml} ...", path)
            subprocess.call(["rosrun", "map_server", "map_saver", "-f", path])
        except Exception as exc:  # noqa: BLE001 - report any failure to the user
            rospy.logwarn("Could not save map: %s", exc)

    # ------------------------------------------------------------------ #
    def run(self):
        """Main exploration loop."""
        rate = rospy.Rate(self.exploration_rate)

        while not rospy.is_shutdown():
            # 0) Wait until gmapping has published a first map.
            if self.latest_map is None:
                rospy.loginfo_throttle(5.0, "Waiting for a map on %s ...",
                                       self.map_topic)
                rate.sleep()
                continue

            # 1) Perception: where are the frontiers, and where am I?
            frontiers = self.find_frontiers()
            robot_pose = self.get_robot_pose()
            if frontiers:
                self.ever_found_frontier = True

            # 2) If a goal is being executed, supervise it and keep drawing.
            if self.navigating:
                now = rospy.Time.now()

                # (a) Proximity completion: once the robot is close enough to the
                #     frontier it has served its purpose, so stop waiting for the
                #     action server and move on to the next frontier. Without this
                #     the robot hovers next to goals whose centroid lies in the
                #     costmap's inflated band (move_base can't reach them within
                #     its 5 cm xy_goal_tolerance) until the full goal_timeout.
                if robot_pose is not None and self.active_frontier is not None:
                    gx, gy = self.active_frontier["centroid"]
                    dist = math.hypot(gx - robot_pose[0], gy - robot_pose[1])
                    if dist <= self.goal_reached_tolerance:
                        rospy.loginfo(
                            "Within %.2fm of goal (%.2f, %.2f); moving to next frontier.",
                            dist, gx, gy)
                        self._proximity_reached = True
                        self.nav_client.cancel_goal()
                    else:
                        # (b) Stuck detection: cancel if we stop making progress.
                        moved = (None if self._last_progress_pose is None else
                                 math.hypot(
                                     robot_pose[0] - self._last_progress_pose[0],
                                     robot_pose[1] - self._last_progress_pose[1]))
                        if moved is None or moved > self.stuck_distance:
                            self._last_progress_pose = robot_pose
                            self._last_progress_time = now
                        elif (now - self._last_progress_time).to_sec() > self.stuck_timeout:
                            rospy.logwarn("No progress for %.1fs; cancelling goal.",
                                          self.stuck_timeout)
                            self.nav_client.cancel_goal()
                            self._last_progress_pose = None

                # (c) Hard timeout as a last-resort backstop.
                if (now - self.goal_sent_time).to_sec() > self.goal_timeout:
                    rospy.logwarn("Goal timed out after %.1fs; cancelling.",
                                  self.goal_timeout)
                    self.nav_client.cancel_goal()
                self.publish_markers(frontiers, self.active_frontier)
                rate.sleep()
                continue

            # 3) Completion check: no frontiers left AND we saw some before.
            if not frontiers:
                if self.ever_found_frontier and not self.exploration_done:
                    rospy.loginfo("No frontiers remain -> MAP COMPLETE.")
                    self.exploration_done = True
                    if self.auto_save:
                        self.save_map()
                self.publish_markers([], None)
                rate.sleep()
                continue

            self.exploration_done = False

            # 4) Decision: pick the best frontier and drive to it.
            best = self.select_frontier(frontiers, robot_pose)
            self.publish_markers(frontiers, best)
            if best is not None:
                self.send_goal(best, robot_pose)

            rate.sleep()


def main():
    rospy.init_node("frontier_explore")
    explorer = FrontierExplorer()
    try:
        explorer.run()
    except rospy.ROSInterruptException:
        pass


if __name__ == "__main__":
    main()

