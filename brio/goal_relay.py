#!/usr/bin/env python3
"""Takes each Brio test's goal to Nav2.

Brio publishes one PoseStamped a test, in odom, on `brio_goal`. Between tests it
moves the robot to the next test's start and odom starts again from zero, so the
SLAM map and the costmaps of the test before are wrong. For each goal this node:
cancels what Nav2 was doing, resets slam_toolbox, waits for the new map, clears
the costmaps, then sends the goal to Nav2's NavigateToPose (and again if Nav2
gives up early).
"""
import subprocess
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap

try:
    from slam_toolbox.srv import Reset as SlamReset
except Exception:  # an older slam_toolbox has no reset service
    SlamReset = None

RETRY_FOR_S = 40.0   # keep sending the goal again this long after it arrived


class GoalRelay(Node):
    def __init__(self):
        super().__init__('brio_goal_relay')
        self.cb = ReentrantCallbackGroup()
        goal_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                              durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST)
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(PoseStamped, 'brio_goal', self.on_goal, goal_qos, callback_group=self.cb)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, map_qos, callback_group=self.cb)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=self.cb)
        self.clear_global = self.create_client(
            ClearEntireCostmap, 'global_costmap/clear_entirely_global_costmap', callback_group=self.cb)
        self.clear_local = self.create_client(
            ClearEntireCostmap, 'local_costmap/clear_entirely_local_costmap', callback_group=self.cb)
        self.slam_reset = (self.create_client(SlamReset, 'slam_toolbox/reset', callback_group=self.cb)
                           if SlamReset else None)
        self.map_count = 0
        self.generation = 0      # one per goal from Brio
        self.goal_handle = None
        self.lock = threading.Lock()
        self.get_logger().info('goal relay up, waiting for brio_goal')

    def on_map(self, _msg):
        self.map_count += 1

    def on_goal(self, msg):
        with self.lock:
            self.generation += 1
            gen = self.generation
        p = msg.pose.position
        self.get_logger().info(f'goal {gen} from Brio: ({p.x:.2f}, {p.y:.2f}) in {msg.header.frame_id!r}')
        threading.Thread(target=self.run_goal, args=(gen, msg), daemon=True).start()

    def call(self, client, request, timeout=3.0):
        if client is None or not client.wait_for_service(timeout_sec=1.0):
            return None
        future = client.call_async(request)
        end = time.monotonic() + timeout
        while not future.done() and time.monotonic() < end:
            time.sleep(0.02)
        return future.result() if future.done() else None

    def wait(self, future, timeout):
        end = time.monotonic() + timeout
        while not future.done() and time.monotonic() < end:
            time.sleep(0.02)
        return future.result() if future.done() else None

    def stale(self, gen):
        return gen != self.generation

    def run_goal(self, gen, msg):
        log = self.get_logger()
        t0 = time.monotonic()
        # 1. stop what the test before left running
        if self.goal_handle is not None:
            try:
                self.wait(self.goal_handle.cancel_goal_async(), 2.0)
            except Exception as e:  # noqa: BLE001
                log.warning(f'cancel failed: {e}')
            self.goal_handle = None
        # 2. a fresh SLAM map: the robot has been moved and odom is back at zero
        maps_before = self.map_count
        done = self.call(self.slam_reset, SlamReset.Request()) if self.slam_reset else None
        if done is None:
            log.warning('no slam_toolbox/reset service: restarting slam_toolbox')
            subprocess.run(['pkill', '-f', 'async_slam_toolbox_node'], check=False)
        else:
            log.info('slam_toolbox reset')
        end = time.monotonic() + 8.0
        while self.map_count == maps_before and time.monotonic() < end and not self.stale(gen):
            time.sleep(0.05)
        log.info(f'new map: {self.map_count != maps_before} after {time.monotonic() - t0:.1f} s')
        # 3. costmaps of the place before are wrong too
        self.call(self.clear_global, ClearEntireCostmap.Request())
        self.call(self.clear_local, ClearEntireCostmap.Request())
        time.sleep(1.2)   # one global costmap update with the new map
        # 4. the goal, as it came (odom), stamped "latest"
        goal = NavigateToPose.Goal()
        goal.pose = msg
        goal.pose.header.frame_id = msg.header.frame_id or 'odom'
        goal.pose.header.stamp.sec = 0
        goal.pose.header.stamp.nanosec = 0
        attempt = 0
        while not self.stale(gen) and time.monotonic() - t0 < RETRY_FOR_S:
            attempt += 1
            if not self.nav.wait_for_server(timeout_sec=5.0):
                log.warning('navigate_to_pose not up yet')
                continue
            handle = self.wait(self.nav.send_goal_async(goal), 5.0)
            if handle is None or not handle.accepted:
                log.warning(f'goal {gen} try {attempt}: not accepted')
                time.sleep(1.0)
                continue
            self.goal_handle = handle
            log.info(f'goal {gen} try {attempt}: accepted {time.monotonic() - t0:.1f} s after it arrived')
            result_future = handle.get_result_async()
            while not result_future.done() and not self.stale(gen):
                time.sleep(0.05)
            if self.stale(gen):
                return
            status = result_future.result().status
            if status == GoalStatus.STATUS_SUCCEEDED:
                log.info(f'goal {gen}: reached, {time.monotonic() - t0:.1f} s after it arrived')
                return
            log.warning(f'goal {gen} try {attempt}: Nav2 ended with status {status}; clearing costmaps, sending again')
            self.call(self.clear_global, ClearEntireCostmap.Request())
            self.call(self.clear_local, ClearEntireCostmap.Request())
            time.sleep(1.0)


def main():
    rclpy.init()
    node = GoalRelay()
    node.set_parameters([Parameter('use_sim_time', value=True)])
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
