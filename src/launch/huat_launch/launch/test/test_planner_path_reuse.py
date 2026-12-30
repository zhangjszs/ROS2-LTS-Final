#!/usr/bin/env python3

import json
import math
import os
import threading
import time
import unittest

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from common_msgs.msg import (
    HuatCarstate,
    HuatCone,
    HuatMap,
    HuatPathLimits,
    HuatStop,
    HuatVehicleCmd,
)
from builtin_interfaces.msg import Time
from rosgraph_msgs.msg import Clock


MODES = ("straight", "skidpad")
INPUT_RATE = 20
DEGRADED_FRAMES = 5 * INPUT_RATE
REUSE_TIMEOUT = 0.5
CLOCK_STEP_NS = 10_000_000
MAP_DELAY_MS = 250
WATCHDOG_PERIOD = 0.02
CONTROL_PERIOD = 0.02



def stamp_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def time_msg(ns):
    stamp = Time()
    stamp.sec, stamp.nanosec = divmod(int(ns), 1_000_000_000)
    return stamp

def topic(mode, suffix):
    return "/test/planning/{}/{}".format(mode, suffix)


def cone(global_x, global_y, track_id=0):
    result = HuatCone()
    result.id = track_id
    result.position_global.x = global_x
    result.position_global.y = global_y
    result.position_base_link.x = global_x
    result.position_base_link.y = global_y
    return result


def two_rows(mode):
    length = 6 if mode == "straight" else 15
    return [cone(float(station), side, 2 * station + index)
            for station in range(1, length + 1) for index, side in enumerate((-1.5, 1.5))]


def straight_single_side():
    return [entry for entry in two_rows("straight") if entry.position_global.y > 0.0]


class PlannerPathReuseTest(unittest.TestCase):
    def setUp(self):
        rclpy.init()
        self.node = Node("planner_path_reuse_test")
        self.node.set_parameters([rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)])
        self.now_ns = 100_000_000_000
        self.phase = "startup"
        self.events = []
        self.path_counts = dict.fromkeys(MODES, 0)
        self.condition = threading.Condition()
        qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        stop_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
        )
        clock_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        self.clock_pub = self.node.create_publisher(Clock, "/clock", clock_qos)
        self.state_pub = self.node.create_publisher(HuatCarstate, "/test/planning/vehicle_state", qos)
        self.cone_pubs = {
            mode: self.node.create_publisher(HuatMap, topic(mode, "cones"), qos) for mode in MODES
        }
        self.subscribers = []
        self.addCleanup(self.save_trace)
        for mode in MODES:
            self.subscribers.append(self.node.create_subscription(
                HuatPathLimits, topic(mode, "pathlimits"), lambda msg, mode=mode: self.on_path(msg, mode), qos))
            self.subscribers.append(self.node.create_subscription(
                HuatVehicleCmd, topic(mode, "command"), lambda msg, mode=mode: self.on_command(msg, mode), qos))
            self.subscribers.append(self.node.create_subscription(
                HuatStop, topic(mode, "stop"), lambda msg, mode=mode: self.on_stop(msg, mode), stop_qos))
        self.spin_thread = threading.Thread(target=self.spin, daemon=True)
        self.spin_thread.start()
        self.addCleanup(self.disconnect)
        deadline = time.monotonic() + 20.0
        while time.monotonic() < deadline:
            if (
                self.clock_pub.get_subscription_count() >= 1
                and self.state_pub.get_subscription_count() >= 6
                and all(pub.get_subscription_count() >= 1 for pub in self.cone_pubs.values())
                and all(sub.get_publisher_count() >= 1 for sub in self.subscribers)
            ):
                self.publish_clock()
                return
            time.sleep(0.05)
        self.fail("Timed out connecting to both planners, controllers and watchdogs")

    def spin(self):
        while rclpy.ok():
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def disconnect(self):
        self.node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    def save_trace(self):
        path = os.environ.get("FSAC_PLANNER_TRACE")
        if path is not None:
            with open(path, "w") as stream:
                json.dump({"input_rate_hz": INPUT_RATE, "reuse_timeout": REUSE_TIMEOUT, "events": self.events},
                          stream, separators=(",", ":"))
                stream.write("\n")
            self.node.get_logger().info("Planner and controller trace saved to %s" % path)

    def add_event(self, kind, mode, **fields):
        with self.condition:
            self.events.append({
                "kind": kind, "mode": mode, "phase": self.phase,
                "time": round(stamp_seconds(self.node.get_clock().now().to_msg()), 6), **fields,
            })
            if kind == "path":
                self.path_counts[mode] += 1
                self.condition.notify_all()

    def on_path(self, msg, mode):
        self.add_event("path", mode, source=round(stamp_seconds(msg.header.stamp), 6), replan=msg.replan,
                       points=[[point.x, point.y] for point in msg.path])

    def on_command(self, msg, mode):
        self.add_event("command", mode, throttle=msg.pedal_ratio, brake=msg.brake_force)

    def on_stop(self, msg, mode):
        self.add_event("stop", mode, source=round(stamp_seconds(msg.header.stamp), 6), stop=msg.stop)

    def select(self, phase, kind, mode):
        with self.condition:
            return [record for record in self.events
                    if (record["phase"], record["kind"], record["mode"]) == (phase, kind, mode)]

    def publish_clock(self):
        stamp = time_msg(self.now_ns)
        clock = Clock()
        clock.clock = stamp
        self.clock_pub.publish(clock)
        deadline = time.monotonic() + 2.0
        while stamp_seconds(self.node.get_clock().now().to_msg()) + 1e-9 < stamp_seconds(stamp) and time.monotonic() < deadline:
            time.sleep(0.001)
        self.assertAlmostEqual(stamp_seconds(self.node.get_clock().now().to_msg()), stamp_seconds(stamp), places=6)

    def send(self, mode, phase, cones, frames, pose=(0.0, 0.0, 0.0), stamp_cones=False, *,
             map_delay_ms=0, publish_state=True):
        with self.condition:
            self.phase = phase
        for _ in range(frames):
            for _ in range(5):
                self.now_ns += CLOCK_STEP_NS
                self.publish_clock()
                time.sleep(0.004)
            stamp = time_msg(self.now_ns)
            if publish_state:
                state = HuatCarstate()
                state.header.stamp = stamp
                state.header.frame_id = "map"
                state.car_state.x, state.car_state.y, state.car_state.theta = pose
                state.v = 0.25
                self.state_pub.publish(state)
            time.sleep(0.01)
            msg = HuatMap()
            msg.header.stamp = time_msg(self.now_ns - map_delay_ms * 1_000_000)
            msg.header.frame_id = "map"
            if stamp_cones:
                for entry in cones:
                    entry.header.stamp = msg.header.stamp
            msg.cone = cones
            with self.condition:
                previous_count = self.path_counts[mode]
            self.add_event("input", mode, source=round(stamp_seconds(msg.header.stamp), 6), cone_count=len(cones), pose=pose,
                           cone_ids=[entry.id for entry in cones],
                           cone_sources=[round(stamp_seconds(entry.header.stamp), 6) for entry in cones],
                           state_source=round(stamp_seconds(stamp), 6) if publish_state else None)
            self.cone_pubs[mode].publish(msg)
            with self.condition:
                delivered = self.condition.wait_for(lambda: self.path_counts[mode] > previous_count, timeout=2.0)
            self.assertTrue(delivered, "{} did not publish a path for {}".format(mode, phase))
        time.sleep(0.02)
        return self.select(phase, "path", mode)

    def check_driving(self, phase, mode, valid, source_delay=0.0):
        self.assertTrue(valid, phase)
        self.assertTrue(all(record["points"] and record["replan"] for record in valid))
        for record in valid:
            self.assertAlmostEqual(record["time"] - record["source"], source_delay, places=6)
        settled = [record for record in self.select(phase, "command", mode)
                   if record["time"] >= valid[0]["time"] + 0.15]
        self.assertTrue(settled, phase)
        self.assertTrue(all(record["throttle"] > 0 and record["brake"] == 0 for record in settled), phase)

    def check_degraded(self, phase, mode, valid, degraded):
        last_valid = valid[-1]
        last_stamp = last_valid["source"]
        deadline = last_stamp + REUSE_TIMEOUT
        self.assertEqual(len(degraded), DEGRADED_FRAMES)
        reused = [record for record in degraded if record["points"]]
        self.assertTrue(reused, phase + " did not exercise short reuse")
        false_solutions = [record for record in reused if record["replan"] or record["source"] != last_stamp]
        self.assertEqual(len(false_solutions), 0, "{} renewed the cached observation at {:.3f} s".format(
            phase, false_solutions[0]["time"] if false_solutions else 0.0
        ))
        self.assertTrue(all(record["time"] <= deadline + 1e-6 for record in reused), phase)
        empty = [record for record in degraded if not record["points"]]
        self.assertTrue(empty, phase + " kept a cached path for the full five seconds")
        self.assertGreater(empty[0]["time"], deadline)
        self.assertLessEqual(empty[0]["time"], deadline + 0.050001)
        self.assertTrue(all(not record["replan"] for record in empty), phase)
        self.assertTrue(all(not record["points"] for record in degraded if record["time"] >= empty[0]["time"]), phase)

        commands = self.select(phase, "command", mode)
        braking = [record for record in commands if record["brake"] > 0]
        self.assertTrue(braking, phase)
        self.assertLessEqual(braking[0]["time"], deadline + 0.040001)
        after_deadline = [record for record in commands if record["time"] > deadline + 0.03]
        self.assertTrue(after_deadline, phase)
        self.assertTrue(all(record["throttle"] == 0 and record["brake"] in (40, 80)
                            for record in after_deadline), phase)

        stops = self.select(phase, "stop", mode)
        self.assertTrue(stops and all(record["stop"] for record in stops), phase)
        self.assertLessEqual(stops[0]["source"], deadline + 0.040001)
        latched = [record for record in commands if record["time"] > stops[0]["time"] + 0.04]
        self.assertTrue(latched and all(record["throttle"] == 0 and record["brake"] == 80 for record in latched), phase)

    def check_reprojected(self, original, reused, pose):
        offset_x, offset_y, yaw = pose
        self.assertEqual(len(reused["points"]), len(original["points"]))
        for (global_x, global_y), (local_x, local_y) in zip(original["points"], reused["points"]):
            self.assertAlmostEqual(offset_x + math.cos(yaw) * local_x - math.sin(yaw) * local_y, global_x, places=5)
            self.assertAlmostEqual(offset_y + math.sin(yaw) * local_x + math.cos(yaw) * local_y, global_y, places=5)

    def check_sparse_then_single_track(self):
        mode = "straight"
        full_side = [cone(x, 1.5, track_id) for x, track_id in ((1.0, 41), (3.0, 42), (5.0, 43))]
        valid = self.send(mode, "sparse_seed", full_side, frames=10, stamp_cones=True)
        for frame in range(DEGRADED_FRAMES):
            pair = [full_side[frame % 3], full_side[(frame + 1) % 3]]
            self.send(mode, "sparse_pairs", pair, frames=1, stamp_cones=True)
        sparse = self.select("sparse_pairs", "path", mode)
        singleton = self.send(mode, "sparse_to_single_track", [full_side[1]], frames=DEGRADED_FRAMES,
                              stamp_cones=True)
        recovered = self.send(mode, "sparse_full_side_recovery", full_side, frames=10, stamp_cones=True)

        self.check_driving("sparse_seed", mode, valid)
        self.assertEqual(len(sparse), DEGRADED_FRAMES)
        self.assertEqual([record["source"] for record in sparse],
                         [record["source"] for record in self.select("sparse_pairs", "input", mode)])
        self.check_driving("sparse_pairs", mode, sparse)
        commands = self.select("sparse_pairs", "command", mode)
        self.assertTrue(commands and all(record["throttle"] > 0 and record["brake"] == 0 for record in commands))
        self.assertFalse(self.select("sparse_pairs", "stop", mode))
        self.check_degraded("sparse_to_single_track", mode, sparse, singleton)
        self.check_reprojected(sparse[-1], singleton[0], (0.0, 0.0, 0.0))
        self.check_first_recovery("sparse_full_side_recovery", mode, recovered, source_delay=0.0)
        self.assertTrue(all(len(record["points"]) == 21 for record in valid + sparse + recovered))

    def check_first_recovery(self, phase, mode, recovered, source_delay=MAP_DELAY_MS / 1000.0):
        self.check_driving(phase, mode, recovered, source_delay=source_delay)
        first_arrival = recovered[0]["time"]
        stops = self.select(phase, "stop", mode)
        self.assertEqual([record["stop"] for record in stops], [False], phase)
        tick = CLOCK_STEP_NS / 1e9
        self.assertGreaterEqual(stops[0]["source"], first_arrival - 1e-6, phase)
        self.assertLessEqual(stops[0]["source"], first_arrival + WATCHDOG_PERIOD + tick + 1e-6, phase)
        driving = [record for record in self.select(phase, "command", mode) if record["throttle"] > 0]
        self.assertTrue(driving, phase)
        self.assertEqual(driving[0]["brake"], 0, phase)
        self.assertGreaterEqual(driving[0]["time"], stops[0]["source"] - 1e-6, phase)
        self.assertLessEqual(driving[0]["time"],
                             first_arrival + WATCHDOG_PERIOD + CONTROL_PERIOD + tick + 1e-6, phase)

    def check_delayed_map_recovery(self, mode):
        phase = mode + "_delayed"
        cones = two_rows(mode)
        delayed = {"stamp_cones": True, "map_delay_ms": MAP_DELAY_MS}
        # Bring the delayed stream past the preceding test's zero-lag source stamps.
        self.send(mode, phase + "_setup", cones, frames=MAP_DELAY_MS * INPUT_RATE // 1000 + 1, **delayed)
        valid = self.send(mode, phase + "_valid", cones, frames=16, **delayed)
        invalid = self.send(mode, phase + "_empty", [], frames=20, **delayed)
        recovered = self.send(mode, phase + "_recovery", cones, frames=14, **delayed)
        self.check_driving(phase + "_valid", mode, valid, source_delay=MAP_DELAY_MS / 1000.0)
        self.assertEqual(len(invalid), 20)
        deadline = valid[-1]["source"] + REUSE_TIMEOUT
        inputs = self.select(phase + "_empty", "input", mode)
        for path, observation in zip(invalid, inputs):
            self.assertFalse(path["replan"], phase)
            if observation["time"] <= deadline + 1e-6:
                self.assertTrue(path["points"], phase)
                self.assertEqual(path["source"], valid[-1]["source"], phase)
            else:
                self.assertFalse(path["points"], phase)
                self.assertEqual(path["source"], observation["source"], phase)
        self.assertEqual([record["stop"] for record in self.select(phase + "_empty", "stop", mode)], [True], phase)
        self.assertAlmostEqual(recovered[0]["source"] - invalid[-1]["source"], 1 / INPUT_RATE, places=6)
        self.check_first_recovery(phase + "_recovery", mode, recovered)

        invalid = self.send(mode, phase + "_invalidated_again", [], frames=20, **delayed)
        stale_phase = phase + "_older_and_equal_map"
        rejected = self.send(mode, stale_phase, cones, frames=2, stamp_cones=True,
                             map_delay_ms=MAP_DELAY_MS + 2 * 1000 // INPUT_RATE)
        accepted_stamp = invalid[-1]["source"]
        self.assertEqual([record["source"] for record in self.select(stale_phase, "input", mode)],
                         [round(accepted_stamp - 1 / INPUT_RATE, 6), accepted_stamp])
        self.assertEqual(len(rejected), 2)
        self.assertTrue(all(not path["points"] and not path["replan"] and path["source"] == accepted_stamp
                            for path in rejected), stale_phase)
        self.assertFalse(self.select(stale_phase, "stop", mode), stale_phase)
        commands = self.select(stale_phase, "command", mode)
        self.assertTrue(commands and all(record["throttle"] == 0 and record["brake"] == 80
                                         for record in commands), stale_phase)
        recovered = self.send(mode, phase + "_after_rejected_maps", cones, frames=8, **delayed)
        self.check_first_recovery(phase + "_after_rejected_maps", mode, recovered)

        # The last fresh pose stays valid for six 50 ms steps. The next map
        # reaches the planner with a stale pose and a newer source timestamp.
        aging = self.send(mode, phase + "_aging_pose", cones, frames=6, publish_state=False, **delayed)
        stale_phase = phase + "_stale_pose"
        local = self.send(mode, stale_phase, cones, frames=1, publish_state=False, stamp_cones=True)
        recovered = self.send(mode, phase + "_pose_recovery", cones, frames=8, **delayed)
        self.assertEqual(len(local), 1)
        self.assertFalse(local[0]["points"], stale_phase)
        self.assertFalse(local[0]["replan"], stale_phase)
        self.assertTrue(aging[-1]["points"] and aging[-1]["replan"], stale_phase)
        self.assertEqual(local[0]["source"], aging[-1]["source"], stale_phase)
        self.assertLess(local[0]["source"], recovered[0]["source"], stale_phase)
        self.assertLess(recovered[0]["source"], self.select(stale_phase, "input", mode)[0]["source"], stale_phase)
        self.assertEqual([record["stop"] for record in self.select(stale_phase, "stop", mode)], [True], stale_phase)
        self.check_first_recovery(phase + "_pose_recovery", mode, recovered)

    def test_planner_path_reuse(self):
        moved_pose = (1.0, 0.0, 0.0)
        cases = (
            ("straight_axis", "straight", [cone(3.0, 0.0)], moved_pose),
            ("straight_empty", "straight", [], (0.0, 0.0, 0.0)),
            ("skidpad_side", "skidpad", [cone(float(station), -1.5) for station in range(1, 16)], moved_pose),
        )
        traces = []
        for phase, mode, cones, pose in cases:
            valid = self.send(mode, phase + "_valid", two_rows(mode), frames=8)
            degraded = self.send(mode, phase, cones, frames=DEGRADED_FRAMES, pose=pose)
            recovered = self.send(mode, phase + "_recovery", two_rows(mode), frames=8)
            traces.append((phase, mode, pose, valid, degraded, recovered))
        for mode in MODES:
            phase = mode + "_retained_cones"
            cones = two_rows(mode)
            valid = self.send(mode, phase + "_valid", cones, frames=8)
            last_observation = time_msg(int(round(valid[-1]["source"] * 1_000_000_000)))
            for entry in cones:
                if mode == "straight" or entry.position_global.y > 0.0:
                    entry.header.stamp = last_observation
            degraded = self.send(mode, phase, cones, frames=DEGRADED_FRAMES)
            recovered = self.send(mode, phase + "_recovery", two_rows(mode), frames=8)
            traces.append((phase, mode, (0.0, 0.0, 0.0), valid, degraded, recovered))
        self.send("straight", "straight_single_side_reset", [], frames=12)
        single_side = self.send("straight", "straight_valid_single_side",
                                [entry for entry in two_rows("straight") if entry.position_global.y < 0.0], frames=8)

        phase = "single_id_jitter"
        valid = self.send("straight", phase + "_valid", two_rows("straight"), frames=8, stamp_cones=True)
        for frame in range(DEGRADED_FRAMES):
            x = 3.01 if frame % 2 == 0 else 2.99
            self.send("straight", phase, [cone(x, 1.5, 42)], frames=1, stamp_cones=True)
        degraded = self.select(phase, "path", "straight")
        jitter_recovery = self.send("straight", phase + "_recovery", straight_single_side(), frames=8,
                                    stamp_cones=True)
        traces.append((phase, "straight", (0.0, 0.0, 0.0), valid, degraded, jitter_recovery))

        failures = []
        for phase, mode, pose, valid, degraded, recovered in traces:
            try:
                self.check_driving(phase + "_valid", mode, valid)
                self.check_degraded(phase, mode, valid, degraded)
                self.check_reprojected(valid[-1], degraded[0], pose)
                self.assertGreater(recovered[0]["source"], valid[-1]["source"])
                stops = self.select(phase + "_recovery", "stop", mode)
                self.assertTrue(stops and all(not record["stop"] for record in stops), phase)
                self.check_driving(phase + "_recovery", mode, recovered)
            except AssertionError as error:
                failures.append("{}: {}".format(phase, error))
        try:
            self.assertTrue(all(len(record["points"]) == 21 and record["replan"] for record in single_side),
                            "single-side observations did not generate a fresh 21-point path")
            self.assertTrue(all(abs(record["points"][0][1]) < 0.1 for record in single_side))
            self.check_driving("straight_valid_single_side", "straight", single_side)
            self.assertTrue(all(len(record["points"]) == 21 for record in jitter_recovery),
                            "multiple right-side tracks did not recover the single-side path")
        except AssertionError as error:
            failures.append("straight_valid_single_side: {}".format(error))
        if failures:
            self.fail("\n".join(failures))
        self.check_sparse_then_single_track()
        for mode in MODES:
            self.check_delayed_map_recovery(mode)


if __name__ == "__main__":
    unittest.main()
