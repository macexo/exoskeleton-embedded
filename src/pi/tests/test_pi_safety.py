"""SW-EMCO-017 safety fixes: latch check, IMU-only joints, dropout handling and the hip gate ramp.

Mocks only, no CAN hardware. Loop tests run control_loop() against a bus that
records frames, with readiness, window assembly and inference patched.
"""

import argparse
import contextlib
import io
import math
import struct
import sys
import time
import unittest
from pathlib import Path
from unittest.mock import patch

import can

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import pi_inference_loop as loop

# Joint node IDs, as in can_common.
LEFT_HIP, RIGHT_HIP, LEFT_KNEE, RIGHT_KNEE = 1, 2, 3, 4

# A raw 75 Nm prediction at assist 0.2 is a 15 Nm target on every joint.
RAW_15_NM = [75.0] * 4


class FakeBus:
    """Record every frame the loop sends."""

    def __init__(self):
        self.sent = []

    def send(self, msg, timeout=None):
        self.sent.append(msg)

    def torques(self, node):
        return [struct.unpack("<h", bytes(msg.data))[0] / 1000 for msg in self.sent if msg.arbitration_id == 0x80 + node]

    def estops(self):
        return [msg for msg in self.sent if msg.arbitration_id == 0x000]


class SafetyTest(unittest.TestCase):
    def setUp(self):
        loop.loop_stop_evt.clear()
        loop.estop_latched.clear()
        self.addCleanup(loop.loop_stop_evt.clear)
        self.addCleanup(loop.estop_latched.clear)

        for node in loop.NODES:
            loop.joints[node] = loop.make_joint_state()

        with loop.loop_state_lock:
            loop.loop_stats["last_fault"] = None

        self.messages = []
        patches = (
            patch.object(loop, "say", side_effect=lambda message, key=None: self.messages.append(message)),
            patch.object(loop, "reset_reason", None),
            patch.object(loop, "loop_thread", None),
            patch.object(loop, "IMU_ONLY_JOINTS", set()),
            patch.object(loop, "ALLOW_DEGRADED", False),
            patch.object(loop, "DRY_RUN", False),
            patch.object(loop, "ASSIST_SCALE", 0.2),
            patch.object(loop, "ZERO_HOLD_S", 0.0),  # only the zero sent at exit, so frame counts are exact
            patch.object(loop, "input_after_s", 0.0),
            patch.object(loop, "imu_receiver", loop.can_v3.ImuReceiver()),
        )

        for item in patches:
            item.start()
            self.addCleanup(item.stop)

    def receive(self, kind, node, data, timestamp):
        loop.process_msg(can.Message(arbitration_id=(kind << 7) | (node << 4), is_extended_id=False, data=data, timestamp=timestamp))

    def output(self, command, *args):
        """Run a REPL command and return what it printed."""

        buffer = io.StringIO()

        with contextlib.redirect_stdout(buffer):
            command(*args)

        return buffer.getvalue()

    def run_loop(self, preds, cycles, ranges=None, online=None, encoder=None, unready=None, window=None, output_hz=loop.CONTROL_HZ):
        """Run control_loop for up to `cycles` predictions, sending every cycle by default; return the bus.

        Each callback takes n, the number of predictions so far: ranges(n) is
        both hips' encoder range in degrees (default: moving), online(n, nid)
        the IMU state, encoder(n, nid) the encoder state, unready(n, nid) the
        joint's unready reason and window(n) whether a full window assembles.
        The last frame per joint is the zero sent at exit.
        """

        loop.loop_stop_evt.clear()
        bus = FakeBus()
        count = [0]
        ranges = ranges or (lambda n: 50.0)
        online = online or (lambda n, nid: True)
        encoder = encoder or (lambda n, nid: True)
        unready = unready or (lambda n, nid: None)
        window = window or (lambda n: True)
        flat = [0.0] * (loop.WINDOW_SIZE * loop.FEATURE_COUNT)

        def predict(window):
            count[0] += 1

            if count[0] >= cycles:
                loop.loop_stop_evt.set()

            return list(preds), 1.0

        with (patch.object(loop, "predict_msgpack", side_effect=predict),
              patch.object(loop, "buffers_ready", return_value=(True, "ready")),
              patch.object(loop, "assemble_window", side_effect=lambda min_start_t_s=0.0, skip=frozenset(): flat if window(count[0]) else None),
              patch.object(loop, "hip_encoder_ranges_deg", side_effect=lambda min_start_t_s=0.0: {nid: ranges(count[0]) for nid in loop.HIP_GATED_NODES}),
              patch.object(loop, "joint_is_online", side_effect=lambda nid: online(count[0], nid)),
              patch.object(loop, "encoder_is_ready", side_effect=lambda nid: encoder(count[0], nid)),
              patch.object(loop, "_joint_unready", side_effect=lambda nid, min_start_t_s: unready(count[0], nid)),
              patch.object(loop, "OUTPUT_HZ", output_hz),
              patch.object(loop, "HIP_GATE_COOLDOWN_S", 0)):
            loop.control_loop(bus)

        return bus

    def assert_zero_at_exit(self, bus):
        for node in loop.NODES:
            self.assertEqual(bus.torques(node)[-1], 0.0)

    # ── Part 1: latch check and reset before start ──

    def test_latch_count_ignores_zero_crossings_and_clears_on_nonzero_setpoint(self):
        zero_s = {nid: 0.0 for nid in loop.NODES}
        sent = {LEFT_HIP: 5.0}
        loop.joints[LEFT_HIP]["current_setpoint"] = (0.0, 100.0)

        for _ in range(30):
            self.assertIsNone(loop.latched_joint(sent, zero_s, 0.01, 100.0))

        # A zero crossing under 1 Nm neither counts nor clears.
        sent[LEFT_HIP] = 0.2
        loop.latched_joint(sent, zero_s, 0.01, 100.0)
        self.assertAlmostEqual(zero_s[LEFT_HIP], 0.30)

        # A healthy board's nonzero setpoint clears the count.
        loop.joints[LEFT_HIP]["current_setpoint"] = (0.5, 100.0)
        loop.latched_joint(sent, zero_s, 0.01, 100.0)
        self.assertEqual(zero_s[LEFT_HIP], 0.0)

        sent[LEFT_HIP] = -5.0
        loop.joints[LEFT_HIP]["current_setpoint"] = (0.0, 100.0)
        results = [loop.latched_joint(sent, zero_s, 0.01, 100.0) for _ in range(51)]
        self.assertTrue(all(result is None for result in results[:45]))
        self.assertEqual(results[-1], LEFT_HIP)

    def test_latch_skips_missing_and_old_setpoints(self):
        zero_s = {nid: 0.0 for nid in loop.NODES}
        sent = {LEFT_KNEE: 15.0, RIGHT_KNEE: 15.0}
        loop.joints[RIGHT_KNEE]["current_setpoint"] = (0.0, 99.0)  # 1 s old at now = 100

        for _ in range(100):
            self.assertIsNone(loop.latched_joint(sent, zero_s, 0.01, 100.0))

    def test_latched_board_stops_loop_and_requires_reset(self):
        now = time.monotonic()
        loop.joints[LEFT_HIP]["current_setpoint"] = (0.0, now)    # latched
        loop.joints[RIGHT_HIP]["current_setpoint"] = (3.0, now)   # healthy
        loop.joints[RIGHT_KNEE]["current_setpoint"] = (3.0, now)  # healthy
        # The left knee never sends setpoints (older firmware), though it gets 15 Nm.

        with patch.object(loop, "LATCH_SETPOINT_FRESH_S", 60.0):
            bus = self.run_loop(RAW_15_NM, 300)

        self.assertIn("[LATCHED] left_hip: torque sent but board setpoint is 0 A; run reset", self.messages)
        self.assertLess(len(bus.torques(LEFT_HIP)), 150)
        self.assertFalse(bus.estops())
        self.assert_zero_at_exit(bus)
        self.assertIn("left_hip", loop.reset_reason)
        self.assertIn("start refused", self.output(loop.cmd_start, bus))

    def test_start_refused_until_reset_after_launch(self):
        bus = FakeBus()

        with (patch.object(loop, "reset_reason", "no reset sent since launch"),
              patch.object(loop, "control_loop") as control):
            self.assertIn("start refused: no reset sent since launch", self.output(loop.cmd_start, bus))
            control.assert_not_called()
            self.output(loop.cmd_reset, bus)
            self.assertEqual(bus.sent[-1].arbitration_id, loop.GLOBAL_RESET_CAN_ID)
            self.assertIsNone(loop.reset_reason)
            self.assertIn("loop started", self.output(loop.cmd_start, bus))
            loop.loop_thread.join(timeout=1.0)
            control.assert_called_once()

    def test_every_estop_requires_reset(self):
        bus = FakeBus()
        stops = {
            "estop": lambda: self.output(loop.cmd_estop, bus),
            "trip_estop": lambda: loop.trip_estop(bus, "test fault"),
            "received": lambda: self.receive(0, 0, bytes([3]), time.time()),
        }

        for name, stop in stops.items():
            with self.subTest(name):
                loop.reset_reason = None
                loop.estop_latched.clear()
                stop()
                self.assertIsNotNone(loop.reset_reason)
                self.assertIn("start refused", self.output(loop.cmd_start, bus))

    # ── Part 2: IMU-only joints ──

    def test_parse_imu_only(self):
        self.assertEqual(loop.parse_imu_only("left_knee,right_knee"), {LEFT_KNEE, RIGHT_KNEE})
        self.assertEqual(loop.parse_imu_only(" right_knee "), {RIGHT_KNEE})

        for text in ("", "left_knee,knee", "4"):
            with self.assertRaises(argparse.ArgumentTypeError):
                loop.parse_imu_only(text)

    def test_imu_only_joint_needs_no_encoder_and_zero_fills_angle(self):
        now = time.time()

        with patch.object(loop, "IMU_ONLY_JOINTS", {RIGHT_KNEE}):
            self.assertTrue(loop.encoder_is_ready(RIGHT_KNEE))
            self.assertFalse(loop.encoder_is_ready(LEFT_KNEE))

            # Both have fresh 30 deg motor feedback; only the IMU-only angle is zero-filled.
            for node in (RIGHT_HIP, RIGHT_KNEE):
                self.receive(2, node, struct.pack("<hhhbB", 300, 2, 0, 40, 0), now)

                for kind in (3, 4):
                    self.receive(kind, node, struct.pack("<Hhhh", 7, 1, 2, 3), now)

        self.assertAlmostEqual(loop.joints[RIGHT_HIP]["samples"][-1][3], math.radians(30))
        self.assertFalse(loop.joints[RIGHT_HIP]["encoder_fallback"])
        self.assertEqual(loop.joints[RIGHT_KNEE]["samples"][-1][3], 0.0)
        self.assertTrue(loop.joints[RIGHT_KNEE]["encoder_fallback"])

    def test_imu_only_knees_get_zero_torque_and_stale_imu_stops_loop(self):
        with patch.object(loop, "IMU_ONLY_JOINTS", {LEFT_KNEE, RIGHT_KNEE}):
            bus = self.run_loop(RAW_15_NM, 200, online=lambda n, nid: not (nid == RIGHT_KNEE and n >= 30))

        self.assertTrue(all(torque == 0.0 for torque in bus.torques(LEFT_KNEE) + bus.torques(RIGHT_KNEE)))
        self.assertTrue(any(abs(torque) > 1.0 for torque in bus.torques(LEFT_HIP)))
        self.assertTrue(any((message.startswith("[DROPOUT]") and "right_knee" in message) for message in self.messages))
        self.assertLess(len(bus.torques(LEFT_HIP)), 40)
        self.assertFalse(bus.estops())
        self.assertIsNone(loop.reset_reason)  # no motor, so no reset needed
        self.assert_zero_at_exit(bus)

    def test_allow_degraded_with_torque_warns_at_start(self):
        with (patch.object(loop, "ALLOW_DEGRADED", True), patch.object(loop, "control_loop")):
            self.assertIn(loop.DEGRADED_TORQUE_WARNING, self.output(loop.cmd_start, FakeBus()))
            loop.loop_thread.join(timeout=1.0)

            with patch.object(loop, "DRY_RUN", True):
                self.assertNotIn(loop.DEGRADED_TORQUE_WARNING, self.output(loop.cmd_start, FakeBus()))

            loop.loop_thread.join(timeout=1.0)

    # ── Part 3: dropout handling ──

    def test_dropout_sends_zero_torque_and_stops_without_estop(self):
        # Sending every cycle, the check before each send sees the dropout first;
        # at 30 Hz the check at the start of the next cycle does.
        for output_hz, check in ((loop.CONTROL_HZ, "unavailable during inference"), (30, "missing or stale")):
            with self.subTest(output_hz=output_hz):
                self.messages.clear()
                loop.reset_reason = None
                bus = self.run_loop(RAW_15_NM, 200, online=lambda n, nid: not (nid == RIGHT_HIP and n >= 20), output_hz=output_hz)

                self.assertGreater(bus.torques(LEFT_KNEE)[-2], 1.0)  # under torque until the dropout
                self.assertLess(len(bus.torques(LEFT_KNEE)), 30)
                self.assert_zero_at_exit(bus)
                self.assertFalse(bus.estops())
                self.assertIn("right_hip", loop.reset_reason)  # its board may have rebooted and moved its zero
                self.assertIn("start refused", self.output(loop.cmd_start, bus))
                self.assertTrue(loop.loop_stats["last_fault"].startswith("dropout"))
                self.assertTrue(any((message.startswith("[DROPOUT]") and check in message) for message in self.messages))

    def test_cleared_window_stops_without_zero_fill_or_estop(self):
        # A right hip IMU restart clears its window while the IMU stays online.
        bus = self.run_loop(RAW_15_NM, 200, unready=lambda n, nid: "IMU buffer empty" if (nid == RIGHT_HIP and n >= 20) else None, window=lambda n: n < 20)

        self.assertIn("[DROPOUT] input window incomplete: ['right_hip']; zero torque to every joint, loop stopped without ESTOP", self.messages)
        self.assertLess(len(bus.torques(LEFT_KNEE)), 30)
        self.assert_zero_at_exit(bus)
        self.assertFalse(bus.estops())

    def test_motor_fault_still_trips_estop(self):
        loop.joints[RIGHT_HIP]["motor"] = {"received_at": time.monotonic(), "timestamp": time.time() * 1000.0, "error": 3}
        bus = self.run_loop(RAW_15_NM, 200, encoder=lambda n, nid: not (nid == RIGHT_HIP and n >= 5))

        self.assertTrue(bus.estops())
        self.assertIn("motor fault", loop.reset_reason)

    def test_non_finite_prediction_still_trips_estop(self):
        bus = self.run_loop([math.nan] * 4, 10)

        self.assertTrue(bus.estops())
        self.assertIsNotNone(loop.reset_reason)

    def test_degraded_input_zeroes_every_joint(self):
        # --allow-degraded with the right knee zero-filled for cycles 21-40.
        with patch.object(loop, "ALLOW_DEGRADED", True):
            bus = self.run_loop(RAW_15_NM, 61, unready=lambda n, nid: "missing/stale V3 IMU pairs" if (nid == RIGHT_KNEE and 20 <= n < 40) else None)

        for node in loop.NODES:
            self.assertTrue(all(torque == 0.0 for torque in bus.torques(node)[20:40]))

        self.assertTrue(all(torque > 1.0 for torque in bus.torques(LEFT_KNEE)[:20]))
        self.assertTrue(all(torque > 1.0 for torque in bus.torques(LEFT_KNEE)[40:-1]))

    # ── Part 4: hip gate ramp ──

    def test_gate_release_ramps_without_steps(self):
        # Hips gated for cycles 1-10, released for 11-80, gated again from 81.
        bus = self.run_loop(RAW_15_NM, 121, ranges=lambda n: 50.0 if (10 < n <= 80) else 0.0)
        hip = bus.torques(LEFT_HIP)[:-1]
        steps = [abs(after - before) for before, after in zip([0.0] + hip, hip)]
        ramp_down_step = 15.0 / (loop.HIP_GATE_RAMP_DOWN_S * loop.CONTROL_HZ)

        self.assertEqual(hip[:10], [0.0] * 10)
        self.assertLessEqual(max(steps[:80]), 0.5)
        self.assertAlmostEqual(min(hip), -15.0, delta=0.002)  # hip sign is -1; full output reached
        self.assertLessEqual(max(steps), ramp_down_step + 0.002)
        self.assertEqual(hip[-1], 0.0)

        # Release reaches full output in about HIP_GATE_RAMP_UP_S, gating reaches zero in about HIP_GATE_RAMP_DOWN_S.
        full = next(i for i, torque in enumerate(hip) if torque <= -14.998)
        zero = next(i for i, torque in enumerate(hip) if (i > 80 and torque == 0.0))
        self.assertAlmostEqual(full - 10, loop.HIP_GATE_RAMP_UP_S * loop.CONTROL_HZ, delta=2)
        self.assertAlmostEqual(zero - 80, loop.HIP_GATE_RAMP_DOWN_S * loop.CONTROL_HZ, delta=2)

    def test_ramp_gate_gain_limits(self):
        self.assertEqual(loop.ramp_gate_gain(0.0, True), 0.0)
        self.assertEqual(loop.ramp_gate_gain(1.0, False), 1.0)
        self.assertAlmostEqual(loop.ramp_gate_gain(0.0, False), 1.0 / (loop.HIP_GATE_RAMP_UP_S * loop.CONTROL_HZ))
        self.assertAlmostEqual(loop.ramp_gate_gain(1.0, True), 1.0 - 1.0 / (loop.HIP_GATE_RAMP_DOWN_S * loop.CONTROL_HZ))


if __name__ == "__main__":
    unittest.main()
