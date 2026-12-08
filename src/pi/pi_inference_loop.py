"""
pi_inference_loop.py

Closed-loop ML torque controller for the McMaster Exoskeleton Pi, with V3 input.

V3 IMUs are raw sequence-paired SPI streams at 417 Hz. Encoder positions come
from independent forwarded motor status, never from the gyro payload.

Reuses the IMU/motor buffering and CAN listener pattern from pi_imu_torque.py,
but replaces the human prompt with an automated control loop:

    collect IMU window  ->  POST /predict_msgpack  ->  send torque per joint

The REPL only exposes operator-level commands:
    health   - probe the inference server (/health) and verify model is loaded
    start    - launch the closed-loop control loop in a background thread;
               refused until `reset` is sent after launch, after any ESTOP and
               after a joint with a motor drops out
    estop    - broadcast ESTOP and stop the loop
    reset    - stop the loop and request a board reset (clears the ESTOP latch)
    status   - print last prediction, cycle stats, and joint liveness
    watch    - live view redrawn in place until Enter; a typed command then runs
    quit     - exit (broadcasts ESTOP first)

Every stop of a live run sends zero torque to every joint for 3 s, or until the
next `start`. Quitting waits for it.

Background threads print through say(): on a terminal each message lands above
the prompt and the typed text is redrawn; repeats fold into one summary. The
loop prints nothing while healthy; use status or watch to see it running.

Window assembly follows ml_control_interface.md v1.0.0:
    indices 0-5    left thigh IMU  (accel xyz m/s^2, gyro xyz rad/s)
    indices 6-11   left shank IMU
    indices 12-17  right thigh IMU
    indices 18-23  right shank IMU
    indices 24-27  encoder angles [hip_l, knee_l, hip_r, knee_r] (rad)

Hardware mapping assumption: each joint node carries one IMU. The hip joints
host the thigh IMUs; the knee joints host the shank IMUs. If the wiring is
different, only JOINT_TO_IMU_SLOT below needs to change.

Model output is treated as Nm directly (no body-mass denormalization), per the
operator decision for current bring-up. The STM32 still enforces its 15 A
current clamp.

Setup (run once on the Pi):
    sudo ip link set can1 up type can bitrate 1000000
    # Inference server must be reachable at http://127.0.0.1:8000
    # See exoskeleton-ai/docs/inference.md (Mode A) to start it.

Usage:
    python3 pi_inference_loop.py [can_interface] [assist_scale]
    # can_interface defaults to can1
    # assist_scale is a fraction in [0.0, 1.0] applied to every torque output
    # (e.g. 0.2 = 20% assistance). Defaults to ASSIST_SCALE (0.2).
    python3 pi_inference_loop.py can1 0.2 --imu-only left_knee,right_knee
    # Knee motors off: the knees need only their IMUs; their angle is zero-filled
    # and they get zero torque. Any stale IMU stops the loop with zero torque.
    python3 pi_inference_loop.py can1 0.2 --allow-degraded
    # Bench data only: missing/stale joints are zero-filled instead of stopping
    # the loop, and every joint gets zero torque while any input is zero-filled.
"""

import argparse
import csv
import datetime
import math
import select
import shutil
import sys
import threading
import time
import urllib.error
import urllib.request
from collections import deque
from pathlib import Path
from time import sleep

import can
import msgpack

try:
    import can_common
    import can_v3
    import can_motor
    import can_system
except ImportError:
    REPO_ROOT = Path(__file__).resolve().parents[2]
    if str(REPO_ROOT) not in sys.path:
        sys.path.insert(0, str(REPO_ROOT))
    from apis.can.python import can_common, can_v3, can_motor, can_system

# ── Inference server ──
SERVER_BASE   = "http://127.0.0.1:8000"
PREDICT_URL   = f"{SERVER_BASE}/predict_msgpack"
HEALTH_URL    = f"{SERVER_BASE}/health"
WINDOW_SIZE   = 187          # alias of WINDOW_LEN, kept for code that
                             # references the flat tensor size
FEATURE_COUNT = 28
HTTP_TIMEOUT  = 0.050        # 50 ms ceiling per request

# ── Control loop ──
CONTROL_HZ          = 100
CONTROL_PERIOD_S    = 1.0 / CONTROL_HZ
INFERENCE_BUDGET_MS = 10.0   # docs target; overruns trigger hold-last
MAX_CONSECUTIVE_FAILS = 10   # auto-ESTOP after this many bad cycles in a row

# Fraction of model output applied as torque, in [0.0, 1.0]. Overridden by the
# 2nd CLI argument. 1.0 = full assistance, 0.2 = 20%, 0.0 = no torque.
ASSIST_SCALE = 0.2

# Hard safety clamp on the torque actually sent over CAN. Applied AFTER
# ASSIST_SCALE, so the motor never sees |tau| > TORQUE_CLAMP_NM regardless of
# what the model predicts or how the scale is set. Matches the STM32 current
# clamp at the nominal conversion: 15 A * 1.431 Nm/A = 21.465 Nm.
TORQUE_CLAMP_NM = round(can_v3.NOMINAL_KT_NM_PER_A * can_v3.FIRMWARE_CURRENT_LIMIT_A, 3)

# When True, the loop runs inference and updates stats/logs as normal but
# does NOT transmit any TORQUE_CMD frames. Useful for bench validation
# without actuating the motors. Toggle at runtime with the `dryrun` REPL cmd.
DRY_RUN = False

# Bench data collection (--allow-degraded): keep running when joints are
# missing or stale instead of stopping the loop. Missing IMU windows are
# zero-filled as in dry-run; a live IMU without motor feedback keeps its real
# data with a zero-filled angle. Every joint gets zero torque while any input
# is zero-filled, and degraded_joints is logged. Never use it with a pilot.
ALLOW_DEGRADED = False

# Printed when --allow-degraded runs with torque on.
DEGRADED_TORQUE_WARNING = "WARNING: --allow-degraded is for bench data only, never with a pilot; use --imu-only for joints without motors"

# Joints run without their motor (--imu-only, e.g. the knees while their motors
# are off). Each still needs a live IMU; its angle is always zero-filled and it
# always gets zero torque.
IMU_ONLY_JOINTS: set[int] = set()

# EMA smoothing of the final torque (post scale, post clamp). Set to None to
# disable. y_t = alpha*x_t + (1-alpha)*y_{t-1}; lower alpha = smoother/laggier.
# Updated every inference cycle (~100 Hz), independent of OUTPUT_HZ.
EMA_ALPHA: float | None = 0.2

# How often torque frames are actually sent on CAN. The loop still runs
# inference + EMA at CONTROL_HZ; only the send is downsampled. Best with a
# divisor of CONTROL_HZ for an even cadence. Default 30 Hz at CONTROL_HZ=100
# rounds to send-every-3 -> ~33.3 Hz effective.
OUTPUT_HZ = 30

# How often the background logger writes a sample to the session CSV.
LOG_INTERVAL_S = 0.200

# Directory where per-session CSVs land. Created on first write.
LOG_DIR = Path(__file__).resolve().parent / "logs"

# ── IMU resampling onto the model's 10 ms grid ──
# The model expects 187 samples spaced exactly 10 ms apart (1.87 s window).
# The STM32 streams paired accel+gyro frames at some rate that does not match
# this grid (V3 nominal rate: 417 Hz). Rather
# than relying on index-based downsampling, we buffer raw timestamped samples
# and linearly interpolate onto the target grid every time we assemble a
# window. This is robust to changes in the input rate and to host jitter.
WINDOW_LEN    = 187                          # samples per model window
WINDOW_DT_S   = 0.010                        # 10 ms per tick (100 Hz grid)
WINDOW_SPAN_S = WINDOW_LEN * WINDOW_DT_S     # 1.87 s total span
# Maximum raw samples kept per joint. Sized to safely cover WINDOW_SPAN_S even
# if the STM32 streams at 1 kHz, with margin for stalls and jitter.
RAW_BUFFER_LEN = 4096

# ── Joint topology ──
NODES = {
    can_common.NODE_LEFT_HIP:   "left_hip",
    can_common.NODE_RIGHT_HIP:  "right_hip",
    can_common.NODE_LEFT_KNEE:  "left_knee",
    can_common.NODE_RIGHT_KNEE: "right_knee",
}

# Maps each CAN node to its slot in the 24-element IMU portion of the feature
# vector. Hip joints host thigh IMUs, knee joints host shank IMUs. If the
# wiring differs, change only this table.
JOINT_TO_IMU_SLOT = {
    can_common.NODE_LEFT_HIP:    0,   # left thigh   -> features 0..5
    can_common.NODE_LEFT_KNEE:   6,   # left shank   -> features 6..11
    can_common.NODE_RIGHT_HIP:  12,   # right thigh  -> features 12..17
    can_common.NODE_RIGHT_KNEE: 18,   # right shank  -> features 18..23
}

# Order in which the 4 model outputs map back to CAN nodes.
# Model order (per ml_control_interface.md): [hip_l, knee_l, hip_r, knee_r]
OUTPUT_NODE_ORDER = [
    can_common.NODE_LEFT_HIP,
    can_common.NODE_LEFT_KNEE,
    can_common.NODE_RIGHT_HIP,
    can_common.NODE_RIGHT_KNEE,
]

# Per-joint sign applied to the final torque before send. Hips are inverted
# because the model's positive-torque convention opposed the pilot's motion
# during bring-up; knees stay as-is.
TORQUE_SIGN = {
    can_common.NODE_LEFT_HIP:   -1.0,
    can_common.NODE_LEFT_KNEE:  +1.0,
    can_common.NODE_RIGHT_HIP:  -1.0,
    can_common.NODE_RIGHT_KNEE: +1.0,
}

# Hip motion gate. Each cycle we look at the last WINDOW_SPAN_S of encoder
# samples per hip; if the peak-to-peak range stays within +/- HIP_MOTION_GATE_DEG
# (i.e. total range <= 2 * HIP_MOTION_GATE_DEG), the hip is treated as "still"
# and its torque is forced to 0. Prevents the assist from pushing the pilot
# into hip flexion when they're standing still. Per-hip; knees are not gated.
HIP_MOTION_GATE_DEG = 5.0
HIP_GATED_NODES = {can_common.NODE_LEFT_HIP, can_common.NODE_RIGHT_HIP}

# Cooldown after a hip gets gated. Once gated, the hip stays gated for AT
# LEAST this long even if encoder range subsequently exceeds the threshold.
# Prevents flicker when the pilot's hip drifts right at the gate boundary
# (range oscillating in the 9-11 deg band would otherwise toggle every cycle
# and cause stop/start jitter on the motor).
HIP_GATE_COOLDOWN_S = 2

# Hip gate ramp. A released hip ramps its torque from 0 to the model output
# over HIP_GATE_RAMP_UP_S, and a gated hip ramps down over HIP_GATE_RAMP_DOWN_S,
# instead of stepping (Dec 3 run F: 13-14 Nm steps at assist 0.7). The ramp
# steps once per control cycle, so a slow loop ramps more slowly, never faster.
HIP_GATE_RAMP_UP_S = 0.5
HIP_GATE_RAMP_DOWN_S = 0.2

# Encoder slot per joint within features 24..27.
# Order: [hip_l (24), knee_l (25), hip_r (26), knee_r (27)]
JOINT_TO_ENCODER_SLOT = {
    can_common.NODE_LEFT_HIP:   24,
    can_common.NODE_LEFT_KNEE:  25,
    can_common.NODE_RIGHT_HIP:  26,
    can_common.NODE_RIGHT_KNEE: 27,
}

DEG_TO_RAD = math.pi / 180.0

# V3 gyro frames contain sequence + raw XYZ, never motor position. Live
# operation requires fresh selected motor feedback for every joint. Synthetic
# encoders are permitted only for explicit dry-run diagnostics.
ALLOW_ENCODER_FALLBACK_ZERO = False
imu_receiver = can_v3.ImuReceiver()
motor_map = dict(can_v3.DEFAULT_MOTOR_MAP)
feedback_source = "forwarded"

# Explicit dry-run diagnostic: force selected encoder columns to zero.
# Live mode ignores these overrides and always requires actual feedback.
FORCE_ZERO_ENCODERS: set[int] = set()

# Dry-run diagnostic: mirror fresh hip feedback onto knee columns.
# A missing hip stays missing unless an explicit zero override is enabled.
MIRROR_KNEE_TO_HIP = False

# Pairing used by MIRROR_KNEE_TO_HIP: knee node -> hip node to copy from.
KNEE_TO_HIP_MIRROR = {
    can_common.NODE_LEFT_KNEE:  can_common.NODE_LEFT_HIP,
    can_common.NODE_RIGHT_KNEE: can_common.NODE_RIGHT_HIP,
}


def make_joint_state():
    return {
        # Raw timestamped samples: deque of (t_s, accel, gyro_rad, enc_rad).
        # t_s is the later host receive timestamp of the two V3 halves.
        # assemble_window() linearly interpolates onto a
        # fixed 10 ms grid from this buffer.
        "samples":         deque(maxlen=RAW_BUFFER_LEN),
        "motor":           None,
        "current_setpoint": None,  # (A, monotonic s) of the latest STM32 setpoint
        "encoder_fallback": False,  # --allow-degraded: samples hold a zero-filled angle
        # Diagnostics: track recent inter-arrival times so we can verify the
        # actual incoming rate at runtime. ~1 s of history is plenty.
        "intervals_ms":    deque(maxlen=256),
        "last_pair_t_s":   None,
    }


joints      = {nid: make_joint_state() for nid in NODES}
state_lock  = threading.Lock()

# ── Liveness tracking ──
STALE_THRESHOLD_S   = 1.0
WATCHDOG_INTERVAL_S = 0.5
last_seen           = {nid: None for nid in NODES}
last_imu_timestamp  = {nid: None for nid in NODES}
stale_state         = {nid: False for nid in NODES}
status_lock         = threading.Lock()
# Watchdog-only: liveness last announced, and stale transitions this session.
# process_msg clears stale_state on every pair, so it never showed [ALIVE].
stale_announced     = {nid: False for nid in NODES}
stale_drops         = {nid: 0 for nid in NODES}

# ── Latch check ──
# A board latched by an earlier ESTOP ignores torque and reports a 0 A setpoint
# (Dec 3 runs C and E). The live loop stops once a joint has been sent at least
# LATCH_TORQUE_NM for LATCH_HOLD_S in total while its fresh setpoint stayed at
# 0 A; a nonzero setpoint clears the count. Joints that never send setpoint
# frames (the left knee's older firmware) are skipped.
LATCH_TORQUE_NM        = 1.0
LATCH_HOLD_S           = 0.5
LATCH_SETPOINT_FRESH_S = 0.1   # setpoint frames arrive at 100 Hz per board

# ── Zero torque after a stop ──
# Every stop sends zero torque to every joint, then a background thread repeats
# it. A hip board that reboots under torque misses the first one: it is off the
# bus for 0.53 s (left) or 1.03 s (right), Dec 3. It comes back not knowing it was
# pushing, so it tells its motor nothing, and its 200 ms timeout never runs,
# until a command arrives.
ZERO_REPEAT_S = 0.05
ZERO_HOLD_S   = 3.0
zero_thread:    threading.Thread | None = None
zero_stop_evt   = threading.Event()   # set by `start`, so no zero lands in a new run

# ── Loop state ──
loop_thread:    threading.Thread | None = None
loop_stop_evt   = threading.Event()
estop_latched   = threading.Event()
# Boards stay latched after any ESTOP until `reset`, and a board that reboots
# zeroes its joint angle wherever the leg is. `start` refuses while this holds a
# reason: set at launch, by every ESTOP sent or received, by the latch check and
# when a joint with a motor drops out; cleared only by a sent `reset`.
reset_reason: str | None = "no reset sent since launch"
# Serialize reset cache invalidation with the single CAN listener.
input_lock = threading.Lock()
input_after_s = 0.0
loop_state_lock = threading.Lock()
loop_stats = {
    "cycles":          0,
    "infer_fails":     0,
    "overruns":        0,
    "last_pred_nm":    None,  # tuple of 4 Nm, post scale/clamp/sign/gate (sent)
    "last_raw_nm":     None,  # tuple of 4 Nm, raw model output before everything
    "last_cycle_ms":   None,
    "last_infer_ms":   None,
    "running":         False,
    "last_fault":      None,
    "hip_l_range_deg": None,  # peak-to-peak left-hip enc range over last 1.87 s
    "hip_r_range_deg": None,
    "hip_l_gated":     False, # True when the hip motion gate zeroed this hip
    "hip_r_gated":     False,
    "hip_l_cooldown_s": None, # seconds remaining before this hip can un-gate
    "hip_r_cooldown_s": None,
    "degraded_joints": None,  # --allow-degraded: "joint: reason; ..." this cycle
}


# ─────────────────────────── Console output ───────────────────────────

# Background messages: up to REPEAT_BURST per key print within REPEAT_WINDOW_S;
# later ones fold into one summary that shows the latest, so no state is hidden.
REPEAT_WINDOW_S = 10.0
REPEAT_BURST    = 2

# `watch` view: redraw period, recent messages shown and the fixed frame height.
WATCH_PERIOD_S    = 0.5
WATCH_EVENT_LINES = 3
WATCH_LINES       = 4 + len(NODES) + 1 + WATCH_EVENT_LINES

# Short forms of _joint_unready() reasons, so a watch row fits 80 columns.
WATCH_REASONS = {
    "missing/stale V3 IMU pairs": "no IMU pairs",
    "missing/stale/faulted motor encoder": "no encoder",
}

# Shutdown waits out the listener's bus.recv(timeout=1.0) before closing the bus.
LISTENER_JOIN_S = 1.5


class ConsoleOutput:
    """Serialize background messages with the operator prompt and the `watch` view.

    On a terminal with readline, a message goes above the prompt and the typed
    text is redrawn, so the submitted line is always the visible one. Otherwise
    each message is a plain line. Terminal errors never reach worker threads.
    """

    def __init__(self, stream=None, clock=time.monotonic, interactive=False, line_buffer=None, columns=None):
        self.stream = stream
        self.clock = clock
        self.interactive = interactive
        self.line_buffer = line_buffer or (lambda: "")
        self.columns = columns or (lambda: shutil.get_terminal_size().columns)
        self.lock = threading.Lock()
        self.prompt = "> "
        self.reading = False
        self.watch_lines = None  # lines drawn by `watch`; None when not watching
        self.held = []  # messages that arrived during `watch`
        self.events = deque(maxlen=WATCH_EVENT_LINES)
        self.repeats = {}  # key -> [window start, printed, folded, latest message]

    def attach_terminal(self):
        """Redraw the prompt only with a terminal on both ends and readline available."""

        if not (sys.stdin.isatty() and sys.stdout.isatty()):
            return

        try:
            import readline  # input() then edits lines and exposes the typed text.
        except ImportError:
            return

        with self.lock:
            self.interactive = True
            self.line_buffer = readline.get_line_buffer

    def read_command(self, prompt="> ", read=None):
        """input() with the prompt known to say(), so a message can redraw it."""

        with self.lock:
            self.prompt = prompt
            self.reading = True

        try:
            return (read or input)(prompt)
        finally:
            with self.lock:
                self.reading = False

    def say(self, message, key=None):
        """Print from any thread; past REPEAT_BURST per key and window, fold into a summary."""

        with self.lock:
            if key is not None:
                now = self.clock()
                self._close_window(key, now)
                entry = self.repeats.setdefault(key, [now, 0, 0, None])

                if entry[1] >= REPEAT_BURST:
                    entry[2] += 1
                    entry[3] = message

                    return

                entry[1] += 1

            self._emit(message)

    def flush_repeats(self):
        """Print one summary per key whose window ended with folded messages."""

        with self.lock:
            now = self.clock()

            for key in list(self.repeats):
                self._close_window(key, now)

    def _close_window(self, key, now):
        entry = self.repeats.get(key)

        if (entry is None or now - entry[0] < REPEAT_WINDOW_S):
            return

        del self.repeats[key]

        if entry[2]:
            # Still repeating: keep folding, at most one summary per window.
            self.repeats[key] = [now, REPEAT_BURST, 0, None]
            self._emit(f"{entry[3]} (+{entry[2]} more in {REPEAT_WINDOW_S:.0f} s, latest shown)")

    def _emit(self, message):
        self.events.append(f"{datetime.datetime.now():%H:%M:%S} {message}")

        if self.watch_lines is not None:
            self.held.append(message)
        elif (self.interactive and self.reading):
            self._write(f"\r\x1b[K{message}\n{self.prompt}{self.line_buffer()}")
        else:
            self._write(f"{message}\n")

    def _write(self, text):
        stream = sys.stdout if self.stream is None else self.stream

        try:
            stream.write(text)
            stream.flush()
        except (OSError, ValueError):
            pass  # A hung-up or closed terminal must not stop a worker thread.

    def recent_events(self):
        with self.lock:
            return list(self.events)

    def begin_watch(self):
        with self.lock:
            self.watch_lines = 0

    def draw_watch(self, lines):
        """Draw the frame and a prompt once, then redraw only the frame above the typed line."""

        width = max(20, self.columns() - 1)
        lines = [line[:width] for line in lines]

        with self.lock:
            if self.watch_lines:
                body = "".join(f"\x1b[2K{line}\n" for line in lines)
                self._write(f"\x1b7\x1b[{self.watch_lines}A\r{body}\x1b8")
            else:
                self._write("".join(f"{line}\n" for line in lines) + self.prompt)

            self.watch_lines = len(lines)

    def end_watch(self):
        """Leave watch and print the messages held meanwhile, so the scrollback stays complete."""

        with self.lock:
            held, self.held = self.held, []
            self.watch_lines = None

            if held:
                self._write("\r\x1b[K" + "".join(f"{message}\n" for message in held))


console_out = ConsoleOutput()


def say(message: str, key: str | None = None):
    """Print a background message through console_out; `key` folds repeats."""

    console_out.say(message, key)


# ─────────────────────────── CAN listener ───────────────────────────

def _encoder_for_pair(node, now):
    """Resolve a fresh encoder; caller holds state_lock. No live zero fallback."""
    if DRY_RUN and node in FORCE_ZERO_ENCODERS:
        return 0.0
    source = KNEE_TO_HIP_MIRROR.get(node, node) if DRY_RUN and MIRROR_KNEE_TO_HIP else node
    motor = joints[source]["motor"]
    if can_v3.fresh_motor(motor, now) and motor["error"] == 0:
        return motor["position"] * DEG_TO_RAD
    if DRY_RUN and ALLOW_ENCODER_FALLBACK_ZERO:
        return 0.0
    return None


def process_msg(msg: can.Message):
    with input_lock:
        if can_v3.receive_timestamp(msg) <= input_after_s:
            return
        _process_msg(msg)


def _process_msg(msg: can.Message):
    """Use V3 sequence pairing and motor feedback, converting to model SI units."""
    feedback = can_v3.decode_motor_feedback(msg, motor_map, feedback_source)
    if feedback is not None:
        node, motor = feedback
        with state_lock:
            joints[node]["motor"] = motor
        return
    setpoint = can_v3.decode_current_setpoint(msg)
    if setpoint is not None:
        # Requested current only: never motor feedback or IMU liveness.
        node, current_ma = setpoint
        with state_lock:
            joints[node]["current_setpoint"] = (current_ma / 1000.0, time.monotonic())
        return
    if (not msg.is_extended_id and msg.arbitration_id == 0 and msg.dlc == 1
            and len(msg.data) == 1 and not msg.is_remote_frame
            and not msg.is_error_frame and not msg.is_fd):
        # A software ESTOP from another Pi must stop this sender too.
        estop_latched.set()
        loop_stop_evt.set()
        require_reset(f"ESTOP received (reason {msg.data[0]})")
        say(f"[ESTOP] reason {msg.data[0]}; control loop stopped", key="estop-rx")
        return
    pair = imu_receiver.process(msg)
    if pair is None:
        return
    node = pair.node
    now = time.monotonic()
    with state_lock:
        joint = joints[node]
        if pair.discontinuity:
            joint["samples"].clear()
            joint["intervals_ms"].clear()
            joint["last_pair_t_s"] = None
        encoder = _encoder_for_pair(node, now)
        if node in IMU_ONLY_JOINTS:
            # --imu-only: never use this joint's encoder; its angle is always zero-filled.
            encoder = None

        if (ALLOW_DEGRADED or node in IMU_ONLY_JOINTS):
            # Keep a live IMU without motor feedback: zero-fill its angle while the
            # joint stays degraded or is IMU-only (zero torque either way).
            # Switching between real and zero-filled angles starts a fresh
            # window rather than a mixed one.
            fallback = encoder is None
            if fallback != joint["encoder_fallback"]:
                joint["samples"].clear()
                joint["intervals_ms"].clear()
                joint["last_pair_t_s"] = None
                joint["encoder_fallback"] = fallback
            if fallback:
                encoder = 0.0
        if encoder is None:
            # Refill a complete window after an encoder dropout; never bridge
            # that gap with interpolation or pretend missing feedback is zero.
            joint["samples"].clear()
            joint["intervals_ms"].clear()
            joint["last_pair_t_s"] = None
        else:
            joint["samples"].append(
                (pair.timestamp, pair.accel_mps2, pair.gyro_rads, encoder))
            if joint["last_pair_t_s"] is not None:
                joint["intervals_ms"].append(
                    (pair.timestamp - joint["last_pair_t_s"]) * 1000.0)
            joint["last_pair_t_s"] = pair.timestamp
    # Only complete validated IMU pairs count as IMU liveness. Motor traffic,
    # wrong destinations, malformed frames and lone halves cannot mask loss.
    with status_lock:
        last_seen[node] = now
        last_imu_timestamp[node] = pair.timestamp
        stale_state[node] = False


listener_stop_evt = threading.Event()  # set by close_can() before bus.shutdown()


def can_listener(bus: can.Bus):
    while not listener_stop_evt.is_set():
        try:
            msg = bus.recv(timeout=1.0)
        except (can.CanError, OSError, ValueError) as e:
            # A closed socketcan bus raises ValueError (select) or EBADF (recvmsg).
            if listener_stop_evt.is_set():
                return

            if not isinstance(e, can.CanError):
                raise

            say(f"[CAN] bus recv error: {e} (retry in 0.5 s)", key="can-recv")
            sleep(0.5)

            continue
        if msg is None:
            continue
        try:
            process_msg(msg)
        except Exception as e:
            say(f"[CAN] error processing frame 0x{msg.arbitration_id:X}: {e}", key="can-frame")


def close_can(bus: can.Bus, listener: threading.Thread):
    """Stop the listener before closing the bus, so it never reads a closed socket."""

    listener_stop_evt.set()
    listener.join(timeout=LISTENER_JOIN_S)
    bus.shutdown()
    print("CAN bus closed")


def stale_watchdog():
    while True:
        sleep(WATCHDOG_INTERVAL_S)
        _watchdog_tick(time.monotonic())


def _watchdog_tick(now: float):
    """Mark stale joints as before, announce each stale/resumed change, flush folded repeats."""

    messages = []

    with status_lock:
        for nid, last in last_seen.items():
            if last is None:
                continue
            age = now - last
            is_stale = age > STALE_THRESHOLD_S
            if is_stale and not stale_state[nid]:
                stale_state[nid] = True
            elif not is_stale and stale_state[nid]:
                stale_state[nid] = False

            if is_stale != stale_announced[nid]:
                stale_announced[nid] = is_stale

                if is_stale:
                    stale_drops[nid] += 1

                messages.append((NODES[nid], f"[STALE] {NODES[nid]} silent for {age:.1f}s" if is_stale
                                 else f"[ALIVE] {NODES[nid]} traffic resumed"))

    # Print outside status_lock so a slow terminal cannot hold up the CAN listener.
    for name, message in messages:
        say(message, key=f"stale:{name}")

    console_out.flush_repeats()


# ─────────────────────────── Inference HTTP ───────────────────────────

def server_health() -> tuple[bool, str]:
    """Return (ok, message). ok=True only if /health returns 200 {status:ok}."""
    try:
        with urllib.request.urlopen(HEALTH_URL, timeout=2.0) as resp:
            if resp.status != 200:
                return False, f"HTTP {resp.status}"
            body = resp.read()
            try:
                data = msgpack.unpackb(body, raw=False)
            except Exception:
                import json
                data = json.loads(body.decode("utf-8"))
            return (data.get("status") == "ok"), str(data)
    except urllib.error.URLError as e:
        return False, f"unreachable: {e.reason}"
    except Exception as e:
        return False, f"error: {e}"


def predict_msgpack(flat_window: list[float]) -> tuple[list[float], float]:
    """POST /predict_msgpack. Returns (4 Nm/kg outputs in model order, inference_ms).

    Raises on transport, decode, or shape error."""
    body = msgpack.packb(flat_window, use_single_float=True)
    req = urllib.request.Request(
        PREDICT_URL,
        data=body,
        headers={"Content-Type": "application/x-msgpack"},
        method="POST",
    )
    with urllib.request.urlopen(req, timeout=HTTP_TIMEOUT) as resp:
        if resp.status != 200:
            raise RuntimeError(f"predict HTTP {resp.status}")
        result = msgpack.unpackb(resp.read(), raw=False)
    out = [
        float(result["hip_left"]),
        float(result["knee_left"]),
        float(result["hip_right"]),
        float(result["knee_right"]),
    ]
    infer_ms = float(result.get("inference_ms", 0.0))
    return out, infer_ms


# ─────────────────────────── Window assembly ───────────────────────────

def joint_is_online(nid: int) -> bool:
    """Check paired-IMU freshness directly, independent of watchdog print cadence."""
    with status_lock:
        last = last_seen[nid]
        stamp = last_imu_timestamp[nid]
        return (last is not None and stamp is not None
                and 0 <= time.monotonic() - last < STALE_THRESHOLD_S
                and 0 <= time.time() - stamp < STALE_THRESHOLD_S)


def encoder_is_ready(nid: int) -> bool:
    if nid in IMU_ONLY_JOINTS:
        # --imu-only: the angle is zero-filled by design, but a motor error still counts.
        return not motor_faulted(nid)

    with state_lock:
        return _encoder_for_pair(nid, time.monotonic()) is not None


def motor_faulted(nid: int) -> bool:
    """True when the joint's fresh motor feedback reports an error: a real fault, not a dropout."""

    with state_lock:
        motor = joints[nid]["motor"]

    return (can_v3.fresh_motor(motor) and motor["error"] != 0)


def _joint_unready(nid: int, min_start_t_s: float) -> str | None:
    """Why a joint cannot supply a full fresh window, or None when it can."""

    if not joint_is_online(nid):
        return "missing/stale V3 IMU pairs"
    if not encoder_is_ready(nid):
        return "missing/stale/faulted motor encoder"

    with state_lock:
        fresh = [sample for sample in joints[nid]["samples"] if sample[0] >= min_start_t_s]

    if len(fresh) < 2:
        return "IMU buffer empty"

    span_s = fresh[-1][0] - fresh[0][0]

    if span_s < WINDOW_SPAN_S:
        return f"IMU span {span_s:.2f}s/{WINDOW_SPAN_S:.2f}s"

    return None


def buffers_ready(min_start_t_s: float = 0.0) -> tuple[bool, str]:
    """Live control requires four fresh IMUs, four encoders and a full new window.

    --imu-only joints need no encoder; their IMU and window are still required.

    Only explicit dry-run diagnostics may omit joints or use encoder overrides.
    With --allow-degraded, one joint with a full window is enough to start.
    """
    online = [nid for nid in NODES if joint_is_online(nid)]
    if not online:
        return False, "no complete V3 IMU pairs received recently"
    if ALLOW_DEGRADED:
        reasons = {nid: _joint_unready(nid, min_start_t_s) for nid in online}
        if any(reason is None for reason in reasons.values()):
            return True, "ready"
        return False, f"{NODES[online[0]]} {reasons[online[0]]}"
    required = online if DRY_RUN else list(NODES)
    for nid in required:
        reason = _joint_unready(nid, min_start_t_s)
        if reason is not None:
            return False, f"{NODES[nid]} {reason}"
    return True, "ready"


def _resample_to_grid(samples: list[tuple]) -> list[tuple] | None:
    """Linear-interpolate raw timestamped samples onto the model's grid.

    Input:  list of (t_s, (ax, ay, az), (gx, gy, gz), enc_rad), monotonic in t.
    Output: list of WINDOW_LEN entries, each ((ax, ay, az), (gx, gy, gz),
            enc_rad), at times t_end - (WINDOW_LEN-1-i)*WINDOW_DT_S for i in
            0..WINDOW_LEN-1. The newest grid tick is the most recent sample's
            timestamp; the oldest is WINDOW_SPAN_S - WINDOW_DT_S before that.
    Returns None if samples don't cover the full span."""
    if len(samples) < 2:
        return None
    t_end = samples[-1][0]
    t_start = t_end - (WINDOW_LEN - 1) * WINDOW_DT_S
    if samples[0][0] > t_start:
        return None    # not enough history

    out: list[tuple] = []
    j = 0   # index into samples; advance monotonically since grid is sorted
    n = len(samples)
    for i in range(WINDOW_LEN):
        t = t_start + i * WINDOW_DT_S
        # Advance j so that samples[j].t <= t < samples[j+1].t (or j == n-1).
        while j + 1 < n and samples[j + 1][0] <= t:
            j += 1
        if j + 1 >= n:
            # t is at or past the last sample; just use it.
            _, accel, gyro, enc = samples[-1]
            out.append((accel, gyro, enc))
            continue
        t0, a0, g0, e0 = samples[j]
        t1, a1, g1, e1 = samples[j + 1]
        dt = t1 - t0
        if dt <= 0:
            # Duplicate or out-of-order timestamps -- use the older sample.
            out.append((a0, g0, e0))
            continue
        u = (t - t0) / dt
        accel = (a0[0] + u * (a1[0] - a0[0]),
                 a0[1] + u * (a1[1] - a0[1]),
                 a0[2] + u * (a1[2] - a0[2]))
        gyro  = (g0[0] + u * (g1[0] - g0[0]),
                 g0[1] + u * (g1[1] - g0[1]),
                 g0[2] + u * (g1[2] - g0[2]))
        enc   = e0 + u * (e1 - e0)
        out.append((accel, gyro, enc))
    return out


def hip_encoder_ranges_deg(min_start_t_s: float = 0.0) -> dict[int, float | None]:
    """For each hip joint, return the peak-to-peak encoder range (degrees)
    over its last WINDOW_SPAN_S of post-`start` samples.

    Returns None for a hip if it has no usable samples (offline, or not yet
    enough history). Caller decides what None means."""
    out: dict[int, float | None] = {}
    horizon_s = WINDOW_SPAN_S
    with state_lock:
        for nid in HIP_GATED_NODES:
            samples = joints[nid]["samples"]
            if len(samples) < 2:
                out[nid] = None
                continue
            t_end = samples[-1][0]
            t_cut = max(min_start_t_s, t_end - horizon_s)
            encs_rad = [s[3] for s in samples if s[0] >= t_cut]
            if len(encs_rad) < 2:
                out[nid] = None
                continue
            rng_rad = max(encs_rad) - min(encs_rad)
            out[nid] = rng_rad / DEG_TO_RAD
    return out


def assemble_window(min_start_t_s: float = 0.0, skip: frozenset = frozenset()) -> list[float] | None:
    """Build a row-major flat list of WINDOW_LEN * FEATURE_COUNT = 5236 float32s.

    Each online joint's raw timestamped samples are linearly interpolated onto
    the model's 10 ms grid (187 ticks spanning 1.87 s, ending at the joint's
    most recent sample). Samples older than `min_start_t_s` are discarded so
    the first inference can never use pre-`start` history. Offline joints get
    zero IMU and zero encoder only during explicit dry-run diagnostics or with
    --allow-degraded, where `skip` joints are also zero-filled and a live IMU
    with a zero-filled angle is kept.
    Live mode otherwise requires all four joints, encoders and complete windows."""
    lenient = DRY_RUN or ALLOW_DEGRADED
    if not lenient and any(not joint_is_online(nid) or not encoder_is_ready(nid)
                           for nid in NODES):
        return None
    flat = [0.0] * (WINDOW_SIZE * FEATURE_COUNT)
    any_filled = False

    with state_lock:
        snapshots: dict[int, list[tuple] | None] = {}
        for nid in NODES:
            if nid in skip or not joint_is_online(nid):
                snapshots[nid] = None
                continue
            snapshots[nid] = [s for s in joints[nid]["samples"]
                              if s[0] >= min_start_t_s]

    for nid, raw in snapshots.items():
        if raw is None:
            continue
        grid = _resample_to_grid(raw)
        if grid is None:
            if not lenient:
                return None
            continue   # Explicit dry-run or --allow-degraded only.
        any_filled = True
        imu_slot = JOINT_TO_IMU_SLOT[nid]
        enc_slot = JOINT_TO_ENCODER_SLOT[nid]
        for t, (accel, gyro_rad, enc_rad) in enumerate(grid):
            base = t * FEATURE_COUNT + imu_slot
            flat[base + 0] = accel[0]
            flat[base + 1] = accel[1]
            flat[base + 2] = accel[2]
            flat[base + 3] = gyro_rad[0]
            flat[base + 4] = gyro_rad[1]
            flat[base + 5] = gyro_rad[2]
            flat[t * FEATURE_COUNT + enc_slot] = enc_rad

    return flat if any_filled else None


# ─────────────────────────── Control loop ───────────────────────────

def latched_joint(sent_nm: dict[int, float], zero_s: dict[int, float], dt_s: float, now: float) -> int | None:
    """Latch check: add dt_s for each joint sent >= LATCH_TORQUE_NM at a fresh 0 A setpoint; return one past LATCH_HOLD_S.

    A nonzero setpoint clears the joint's count. A missing or old setpoint
    leaves it unchanged, so joints without setpoint frames never trip.
    """

    with state_lock:
        setpoints = {nid: joints[nid]["current_setpoint"] for nid in sent_nm}

    for nid, torque in sent_nm.items():
        setpoint = setpoints[nid]

        if (setpoint is None or not 0 <= now - setpoint[1] < LATCH_SETPOINT_FRESH_S):
            continue

        if setpoint[0] != 0:
            zero_s[nid] = 0.0
        elif abs(torque) >= LATCH_TORQUE_NM:
            zero_s[nid] += dt_s

        if zero_s[nid] >= LATCH_HOLD_S:
            return nid

    return None


def ramp_gate_gain(gain: float, gated: bool) -> float:
    """Gate ramp: step a hip's torque gain one control cycle toward 0 (gated) or 1 (released)."""

    if gated:
        return max(0.0, gain - 1.0 / (HIP_GATE_RAMP_DOWN_S * CONTROL_HZ))

    return min(1.0, gain + 1.0 / (HIP_GATE_RAMP_UP_S * CONTROL_HZ))


def send_zero_torque(bus: can.Bus):
    """Send zero torque to every joint; a failed send never skips the others."""

    for nid in OUTPUT_NODE_ORDER:
        try:
            can_motor.send_torque_cmd(bus, nid, 0.0)
        except (OSError, can.CanError):
            pass


def repeat_zero_torque(bus: can.Bus):
    """Background thread: repeat zero torque for ZERO_HOLD_S after a stop, or until the next `start`."""

    end = time.monotonic() + ZERO_HOLD_S

    while (not zero_stop_evt.wait(ZERO_REPEAT_S) and time.monotonic() < end):
        send_zero_torque(bus)


def start_zero_torque(bus: can.Bus):
    """Send zero torque now and keep repeating it, without holding up the loop's exit (`reset` waits for it)."""

    global zero_thread
    send_zero_torque(bus)
    zero_stop_evt.clear()
    zero_thread = threading.Thread(target=repeat_zero_torque, args=(bus,), daemon=True)
    zero_thread.start()


def control_loop(bus: can.Bus):
    period = CONTROL_PERIOD_S
    next_tick = time.monotonic()
    last_torques = [0.0, 0.0, 0.0, 0.0]
    ema_state: list[float] | None = None    # None until first prediction lands
    consecutive_fails = 0
    cycle_counter = 0
    # --allow-degraded: joints zero-filled and zero-torqued this/last cycle.
    degraded: dict[int, str] = {}
    was_degraded: set[int] = set()
    # Per-hip monotonic timestamp of when the gate was last engaged. None when
    # the hip is currently un-gated. Used to enforce HIP_GATE_COOLDOWN_S.
    hip_gated_since: dict[int, float | None] = {
        nid: None for nid in HIP_GATED_NODES
    }
    # Gate ramp: per-hip torque gain, 0 when gated and 1 when released. It
    # starts at 0, so the first output after start ramps up as well.
    hip_gate_gain = {nid: 0.0 for nid in HIP_GATED_NODES}
    # Latch check: last torque sent per joint and its time under torque at a
    # 0 A setpoint; the previous cycle's start gives the elapsed time.
    sent_nm = {nid: 0.0 for nid in NODES}
    zero_setpoint_s = {nid: 0.0 for nid in NODES}
    last_cycle_start: float | None = None
    # >=1; how many inference cycles per CAN send. Snapshotted per cycle so
    # runtime knob changes apply on the next tick.
    def _send_every() -> int:
        hz = max(1, int(OUTPUT_HZ))
        return max(1, CONTROL_HZ // hz)

    # Discard any samples buffered before this moment. Without this, sitting
    # at the prompt for a few seconds would let the wait below complete
    # instantly using pre-`start` data, causing inference to fire on a
    # window the operator never expected.
    start_t_s = time.time()
    say(f"[loop] waiting for {WINDOW_SPAN_S:.2f} s of fresh data...")
    last_why = None
    last_print = 0.0
    while not loop_stop_evt.is_set():
        ok, why = buffers_ready(min_start_t_s=start_t_s)
        if ok:
            break
        now = time.monotonic()
        if why != last_why or (now - last_print) > 5.0:
            say(f"[loop] {why}")
            last_why = why
            last_print = now
        if loop_stop_evt.wait(0.5):
            return
    if loop_stop_evt.is_set():
        return

    # Live startup requires all four joints. A partial topology is allowed
    # only in dry-run, which emits no torque requests, or with --allow-degraded,
    # which sends zero torque to the missing joints.
    expected_joints = {nid for nid in NODES if joint_is_online(nid)}
    offline = sorted(NODES[nid] for nid in NODES if nid not in expected_joints)
    if offline:
        say(f"[loop] WARNING: degraded mode -- offline joints (zero-filled): "
            f"{', '.join(offline)}")
        say("[loop] --allow-degraded: every joint gets zero torque while any input is zero-filled" if ALLOW_DEGRADED
            else "[loop] dry-run only: no torque requests are transmitted")
    say("[loop] buffers ready; entering control loop at "
        f"{CONTROL_HZ} Hz (quiet while healthy; 'watch' or 'status' to check)")

    with loop_state_lock:
        loop_stats["running"] = True
        loop_stats["last_fault"] = None

    try:
        while not loop_stop_evt.is_set():
            cycle_start = time.monotonic()

            if ALLOW_DEGRADED:
                # Bench data collection: zero-fill and zero-torque unavailable
                # joints instead of stopping; announce changes, log every cycle.
                was_degraded = set(degraded)
                degraded = {nid: reason for nid in NODES
                            if (reason := _joint_unready(nid, start_t_s)) is not None}
                if set(degraded) != was_degraded:
                    names = ", ".join(NODES[nid] for nid in degraded)
                    say(f"[loop] degraded: {names} -- zero-filled input, zero torque on every joint" if degraded
                        else "[loop] all joints ready; full output resumed", key="degraded")
            else:
                # Recheck both IMU pairing and independent motor feedback.
                required = expected_joints if DRY_RUN else set(NODES)
                stale_now = {nid for nid in required
                             if not joint_is_online(nid) or not encoder_is_ready(nid)}
                if stale_now:
                    stop_for_dropout(bus, stale_now, "joint IMU/encoder missing or stale")
                    return

            # Zero-fill degraded joints unless their IMU is still streaming with
            # a zero-filled angle (live IMU, no motor feedback).
            with state_lock:
                skip = frozenset(nid for nid in degraded if not joints[nid]["encoder_fallback"])
            window = assemble_window(min_start_t_s=start_t_s, skip=skip)
            if window is None and not ALLOW_DEGRADED:
                # A joint's window was cleared (e.g. an IMU restart); never zero-fill it.
                stop_for_dropout(bus, {nid for nid in NODES if _joint_unready(nid, start_t_s)}, "input window incomplete")
                return

            infer_ms: float | None = None
            raw_preds: list[float] | None = None
            if window is None:
                # --allow-degraded with no usable joint: no inference, zero output.
                torques = [0.0, 0.0, 0.0, 0.0]
            else:
                try:
                    preds, infer_ms = predict_msgpack(window)
                    consecutive_fails = 0
                    if any((not math.isfinite(v)) for v in preds):
                        trip_estop(bus, f"non-finite prediction {preds}")
                        return
                    if infer_ms > INFERENCE_BUDGET_MS:
                        with loop_state_lock:
                            loop_stats["overruns"] += 1
                    scaled_clamped = [
                        max(-TORQUE_CLAMP_NM, min(TORQUE_CLAMP_NM, v * ASSIST_SCALE))
                        for v in preds
                    ]
                    # EMA smoothing (post scale, post clamp). Disabled when
                    # EMA_ALPHA is None -- pass values through unchanged.
                    alpha = EMA_ALPHA
                    if alpha is None:
                        ema_state = None
                        torques = scaled_clamped
                    else:
                        if ema_state is None:
                            ema_state = list(scaled_clamped)
                        else:
                            ema_state = [
                                alpha * x + (1.0 - alpha) * y
                                for x, y in zip(scaled_clamped, ema_state)
                            ]
                        # Restart smoothing on every joint after zero-filled
                        # input, so no output blends predictions made from it.
                        if (degraded or was_degraded):
                            ema_state = list(scaled_clamped)

                        torques = list(ema_state)
                    # Hold after EMA, before sign/gating; reapply each exactly once per cycle.
                    last_torques = torques
                    raw_preds = preds
                except Exception as e:
                    consecutive_fails += 1
                    with loop_state_lock:
                        loop_stats["infer_fails"] += 1
                    say(f"[loop] inference failed ({consecutive_fails}/"
                        f"{MAX_CONSECUTIVE_FAILS}): {e}", key="infer-fail")
                    if consecutive_fails >= MAX_CONSECUTIVE_FAILS:
                        trip_estop(bus, "inference failed repeatedly")
                        return
                    torques = last_torques   # hold-last
                    raw_preds = None

            # Apply per-joint sign convention. Flipped values are what the
            # motor actually sees and what we log as `*_nm`.
            torques = [TORQUE_SIGN[nid] * t
                       for nid, t in zip(OUTPUT_NODE_ORDER, torques)]

            # Hip motion gate. Ramp hip torques to zero when the hip encoder has
            # been still (peak-to-peak <= 2 * HIP_MOTION_GATE_DEG over the
            # last 1.87 s of post-`start` data) and back up on release. Once
            # gated, a hip stays gated for at least HIP_GATE_COOLDOWN_S to
            # suppress flicker near the threshold. Knees pass through unchanged.
            hip_ranges = hip_encoder_ranges_deg(min_start_t_s=start_t_s)
            hip_gate_threshold = 2.0 * HIP_MOTION_GATE_DEG
            now_mono = time.monotonic()
            gated_hips: set[int] = set()
            for i, nid in enumerate(OUTPUT_NODE_ORDER):
                if nid not in HIP_GATED_NODES:
                    continue
                rng = hip_ranges.get(nid)
                below_threshold = (rng is not None and rng <= hip_gate_threshold)
                in_cooldown = (
                    hip_gated_since[nid] is not None
                    and (now_mono - hip_gated_since[nid]) < HIP_GATE_COOLDOWN_S
                )
                gate_active = below_threshold or in_cooldown
                # Gate ramp: scale by the gain instead of stepping to or from zero.
                hip_gate_gain[nid] = ramp_gate_gain(hip_gate_gain[nid], gate_active)
                torques[i] = torques[i] * hip_gate_gain[nid] if hip_gate_gain[nid] > 0 else 0.0

                if gate_active:
                    gated_hips.add(nid)
                    if hip_gated_since[nid] is None:
                        hip_gated_since[nid] = now_mono   # first cycle gated
                else:
                    hip_gated_since[nid] = None           # release timer

            # --imu-only joints never get torque.
            for i, nid in enumerate(OUTPUT_NODE_ORDER):
                if nid in IMU_ONLY_JOINTS:
                    torques[i] = 0.0

            # --allow-degraded: a zero-filled input skews every joint's prediction
            # (Dec 3: left hip +2-3 Nm while the right knee was zero-filled), so no
            # joint gets torque while any input is zero-filled.
            if degraded:
                torques = [0.0] * len(torques)

            send_every = _send_every()
            do_send = (cycle_counter % send_every == 0)
            if do_send and not DRY_RUN:
                if loop_stop_evt.is_set():
                    return
                unavailable = {nid for nid in NODES if not joint_is_online(nid) or not encoder_is_ready(nid)}
                if unavailable:
                    if not ALLOW_DEGRADED:
                        stop_for_dropout(bus, unavailable, "V3 IMU/encoder became unavailable during inference")
                        return
                    # Lost since the window was assembled; zero it until next cycle.
                    for i, nid in enumerate(OUTPUT_NODE_ORDER):
                        if nid in unavailable:
                            torques[i] = 0.0
                for nid, torque in zip(OUTPUT_NODE_ORDER, torques):
                    if loop_stop_evt.is_set() or estop_latched.is_set():
                        return
                    try:
                        can_motor.send_torque_cmd(bus, nid, float(torque))
                    except can.CanError as e:
                        trip_estop(bus, f"torque send to {NODES[nid]} failed: {e}")
                        return
                    sent_nm[nid] = float(torque)
            cycle_counter += 1

            # Latch check (live only). One stalled cycle counts as two periods at most.
            if not DRY_RUN:
                dt_s = 0.0 if last_cycle_start is None else min(cycle_start - last_cycle_start, 2 * CONTROL_PERIOD_S)
                latched = latched_joint(sent_nm, zero_setpoint_s, dt_s, time.monotonic())

                if latched is not None:
                    stop_for_latch(latched)
                    return

            last_cycle_start = cycle_start

            cycle_ms = (time.monotonic() - cycle_start) * 1000.0
            with loop_state_lock:
                loop_stats["cycles"] += 1
                loop_stats["degraded_joints"] = ("; ".join(f"{NODES[nid]}: {reason}" for nid, reason in degraded.items())
                                                 if ALLOW_DEGRADED else None)
                loop_stats["last_pred_nm"]  = tuple(torques)
                loop_stats["last_raw_nm"]   = (tuple(raw_preds)
                                               if raw_preds is not None else None)
                loop_stats["last_cycle_ms"] = cycle_ms
                loop_stats["last_infer_ms"] = infer_ms
                loop_stats["hip_l_range_deg"] = hip_ranges.get(
                    can_common.NODE_LEFT_HIP)
                loop_stats["hip_r_range_deg"] = hip_ranges.get(
                    can_common.NODE_RIGHT_HIP)
                loop_stats["hip_l_gated"] = (can_common.NODE_LEFT_HIP
                                             in gated_hips)
                loop_stats["hip_r_gated"] = (can_common.NODE_RIGHT_HIP
                                             in gated_hips)
                for nid, key in ((can_common.NODE_LEFT_HIP,  "hip_l_cooldown_s"),
                                 (can_common.NODE_RIGHT_HIP, "hip_r_cooldown_s")):
                    since = hip_gated_since[nid]
                    if since is None:
                        loop_stats[key] = None
                    else:
                        remaining = HIP_GATE_COOLDOWN_S - (now_mono - since)
                        loop_stats[key] = max(0.0, remaining)

            # Pace to fixed cadence. If we already missed the deadline, fire
            # immediately and re-anchor next_tick to now to avoid catch-up
            # storms.
            next_tick += period
            sleep_for = next_tick - time.monotonic()
            if sleep_for > 0:
                if loop_stop_evt.wait(sleep_for):
                    break
            else:
                with loop_state_lock:
                    loop_stats["overruns"] += 1
                next_tick = time.monotonic()
    finally:
        # Always zero torques on exit (skip in dry-run -- we never sent any).
        if not DRY_RUN:
            start_zero_torque(bus)

        with loop_state_lock:
            loop_stats["running"] = False
        say("[loop] stopped"
            + ("" if DRY_RUN else "; zero torque requests attempted"))


# Joint order used for all per-joint log columns. Stable so column indices
# don't shift if NODES dict iteration order ever changes.
_LOG_JOINT_ORDER = [
    can_common.NODE_LEFT_HIP,
    can_common.NODE_LEFT_KNEE,
    can_common.NODE_RIGHT_HIP,
    can_common.NODE_RIGHT_KNEE,
]


def _per_joint_cols(suffixes: list[str]) -> list[str]:
    cols = []
    for nid in _LOG_JOINT_ORDER:
        label = NODES[nid]
        for s in suffixes:
            cols.append(f"{label}_{s}")
    return cols


_LOG_COLUMNS = (
    [
        "monotonic_s", "wall_iso",
        "running", "dry_run",
        "cycles", "infer_fails", "overruns",
        "last_cycle_ms", "last_infer_ms",
        "assist_scale", "clamp_nm",
        "ema_alpha", "output_hz",
        "force_zero", "mirror_knee",
        "hip_l_raw", "knee_l_raw", "hip_r_raw", "knee_r_raw",
        "hip_l_nm",  "knee_l_nm",  "hip_r_nm",  "knee_r_nm",
        "hip_l_range_deg", "hip_r_range_deg",
        "hip_l_gated", "hip_r_gated",
        "hip_l_cooldown_s", "hip_r_cooldown_s",
    ]
    + _per_joint_cols(["status", "age_s", "samples", "span_s", "input_hz"])
    + _per_joint_cols(["ax", "ay", "az", "gx", "gy", "gz", "enc_rad"])
    + _per_joint_cols(["motor_pos_deg", "motor_speed_erpm",
                       "motor_phase_current_a", "motor_temp_c", "motor_error",
                       "motor_status", "motor_age_s"])
    + ["last_fault"]
    # Current comparisons, appended so existing column positions are unchanged.
    # current_setpoint_a matches the joint-controller README's CSV field name.
    + ["current_calc_kt_nm_per_a"]
    + _per_joint_cols(["raw_pred_current_calc_a"])
    + _per_joint_cols(["current_setpoint_a", "current_setpoint_age_s"])
    + ["degraded_joints"]
)


def _log_row() -> list:
    with loop_state_lock:
        stats = dict(loop_stats)
    raw  = stats["last_raw_nm"]  or (None, None, None, None)
    sent = stats["last_pred_nm"] or (None, None, None, None)

    # Snapshot per-joint live state under state_lock; everything we read here
    # is mutated in process_msg.
    per_joint: dict[int, dict] = {}
    with state_lock:
        for nid in _LOG_JOINT_ORDER:
            j = joints[nid]
            samples = j["samples"]
            if len(samples) > 0:
                t_s, accel, gyro, enc = samples[-1]
                latest_imu = (accel, gyro)
                # A zero-filled angle is not a measurement; log it as missing.
                latest_enc = None if j["encoder_fallback"] else enc
                span_s = (samples[-1][0] - samples[0][0]
                          if len(samples) > 1 else 0.0)
            else:
                latest_imu = None
                latest_enc = None
                span_s = 0.0
            intervals = list(j["intervals_ms"])
            mean_dt_ms = (sum(intervals) / len(intervals)) if intervals else None
            input_hz = (1000.0 / mean_dt_ms) if mean_dt_ms else None
            per_joint[nid] = {
                "samples":  len(samples),
                "span_s":   span_s,
                "input_hz": input_hz,
                "imu":      latest_imu,
                "enc_rad":  latest_enc,
                "motor":    dict(j["motor"]) if j["motor"] is not None else None,
                "current_setpoint": j["current_setpoint"],
            }

    now = time.monotonic()
    with status_lock:
        joint_status: dict[int, str] = {}
        joint_age: dict[int, float | None] = {}
        for nid in _LOG_JOINT_ORDER:
            last = last_seen[nid]
            joint_status[nid] = (
                "stale" if stale_state[nid]
                else ("ok" if last is not None else "absent")
            )
            joint_age[nid] = (now - last) if last is not None else None

    force_zero_str = "|".join(
        sorted(NODES[nid] for nid in FORCE_ZERO_ENCODERS)
    )
    wall = datetime.datetime.now(datetime.timezone.utc).isoformat(
        timespec="milliseconds")

    row: list = [
        f"{now:.3f}", wall,
        stats["running"], DRY_RUN,
        stats["cycles"], stats["infer_fails"], stats["overruns"],
        stats["last_cycle_ms"], stats["last_infer_ms"],
        ASSIST_SCALE, TORQUE_CLAMP_NM,
        EMA_ALPHA, OUTPUT_HZ,
        force_zero_str, MIRROR_KNEE_TO_HIP,
        raw[0], raw[1], raw[2], raw[3],
        sent[0], sent[1], sent[2], sent[3],
        stats["hip_l_range_deg"], stats["hip_r_range_deg"],
        stats["hip_l_gated"], stats["hip_r_gated"],
        stats["hip_l_cooldown_s"], stats["hip_r_cooldown_s"],
    ]

    # status / age / raw buffer counts + measured input rate, joint-major
    for nid in _LOG_JOINT_ORDER:
        pj  = per_joint[nid]
        age = joint_age[nid]
        row += [
            joint_status[nid],
            f"{age:.3f}" if age is not None else None,
            pj["samples"],
            f"{pj['span_s']:.3f}",
            f"{pj['input_hz']:.1f}" if pj["input_hz"] is not None else None,
        ]

    # latest IMU sample + encoder per joint
    for nid in _LOG_JOINT_ORDER:
        pj = per_joint[nid]
        if pj["imu"] is not None:
            accel, gyro = pj["imu"]
            row += [accel[0], accel[1], accel[2], gyro[0], gyro[1], gyro[2]]
        else:
            row += [None, None, None, None, None, None]
        row += [pj["enc_rad"]]

    # motor status per joint
    for nid in _LOG_JOINT_ORDER:
        m = per_joint[nid]["motor"]
        if m is not None:
            row += [m["position"], m["speed"], m["phase_current"],
                    m["temperature"], m["error"],
                    "fresh" if can_v3.fresh_motor(m, now) else "stale",
                    max(0.0, now - m["received_at"],
                        (time.time() * 1000.0 - m["timestamp"]) / 1000.0)]
        else:
            row += [None, None, None, None, None, "missing", None]

    row.append(stats["last_fault"])

    # Calculated from the raw prediction, requested by the STM32 and reported by
    # the driver (motor_phase_current_a): separate quantities, never merged.
    # Missing values stay blank; the last setpoint is kept with its age.
    row.append(can_v3.NOMINAL_KT_NM_PER_A)
    raw_by_node = dict(zip(OUTPUT_NODE_ORDER, raw))

    for nid in _LOG_JOINT_ORDER:
        predicted = raw_by_node[nid]
        row.append(predicted / can_v3.NOMINAL_KT_NM_PER_A if predicted is not None else None)

    for nid in _LOG_JOINT_ORDER:
        current = per_joint[nid]["current_setpoint"]

        if current is None:
            row += [None, None]
        else:
            row += [current[0], f"{max(0.0, now - current[1]):.3f}"]

    row.append(stats["degraded_joints"])

    return row


def session_logger(log_path: Path, stop_evt: threading.Event):
    """Append one CSV row every LOG_INTERVAL_S until stop_evt is set."""
    LOG_DIR.mkdir(parents=True, exist_ok=True)
    with open(log_path, "w", newline="") as fh:
        writer = csv.writer(fh)
        writer.writerow(_LOG_COLUMNS)
        fh.flush()
        next_tick = time.monotonic()
        while not stop_evt.is_set():
            try:
                writer.writerow(_log_row())
                fh.flush()
            except Exception as e:
                say(f"[log] write failed: {e}", key="log")
            next_tick += LOG_INTERVAL_S
            sleep_for = next_tick - time.monotonic()
            if sleep_for > 0:
                if stop_evt.wait(sleep_for):
                    break
            else:
                next_tick = time.monotonic()


def require_reset(reason: str):
    """Make `start` refuse until `reset`, which unlatches every board and zeroes the joint angles."""

    global reset_reason
    reset_reason = reason


def stop_for_latch(nid: int):
    """Latch check: stop the loop (its exit sends zero torque) and require `reset` before the next start."""

    reason = f"{NODES[nid]}: torque sent but board setpoint is 0 A; run reset"
    loop_stop_evt.set()
    require_reset(f"{NODES[nid]} setpoint stayed at 0 A under torque")
    say(f"[LATCHED] {reason}")

    with loop_state_lock:
        loop_stats["last_fault"] = f"latched {reason}"


def stop_for_dropout(bus: can.Bus, nids, what: str):
    """Dropout with a pilot: stop the loop without ESTOP; its exit sends zero torque to every joint.

    No input is zero-filled while torque is sent. If a zero frame is lost, the
    board's 200 ms command timeout stops its motor, unless the board rebooted:
    then the repeated zeros do, once it is back (see ZERO_HOLD_S). If it stays
    dead, only the motor driver's own timeout is left. A joint with a motor needs
    `reset` before the next start, because its board may have rebooted mid-stride
    and zeroed its angle there; an --imu-only joint does not. A motor reporting
    an error is a real fault and still trips ESTOP.
    """

    faulted = sorted(NODES[nid] for nid in nids if motor_faulted(nid))

    if faulted:
        trip_estop(bus, f"motor fault: {faulted}")

        return

    motors = sorted(NODES[nid] for nid in nids if nid not in IMU_ONLY_JOINTS)

    if motors:
        require_reset(f"{', '.join(motors)} dropped out, so the zero angle may be wrong")

    reason = f"{what}: {sorted(NODES[nid] for nid in nids)}"
    loop_stop_evt.set()
    say(f"[DROPOUT] {reason}; zero torque to every joint, loop stopped without ESTOP")

    with loop_state_lock:
        loop_stats["last_fault"] = f"dropout, {reason}"


def trip_estop(bus: can.Bus, reason: str):
    estop_latched.set()
    loop_stop_evt.set()
    require_reset(f"ESTOP sent: {reason}")
    say(f"[FAULT] {reason} -- broadcasting ESTOP")
    with loop_state_lock:
        loop_stats["last_fault"] = reason
    try:
        can_system.send_estop(bus, can_common.NODE_PI,
                              can_system.ESTOP_SOFTWARE)
    except can.CanError as e:
        say(f"[FAULT] ESTOP send failed: {e}")
    loop_stop_evt.set()


# ─────────────────────────── REPL ───────────────────────────

def cmd_health() -> bool:
    ok, msg = server_health()
    print(f"  /health: {'OK' if ok else 'FAIL'} - {msg}")
    if not ok:
        return False
    print("  probing /predict_msgpack with zero window...")
    try:
        zeros = [0.0] * (WINDOW_SIZE * FEATURE_COUNT)
        preds, infer_ms = predict_msgpack(zeros)
        print(f"  predict OK: outputs={['%.4f' % v for v in preds]}  "
              f"inference_ms={infer_ms:.2f}")
        return True
    except Exception as e:
        print(f"  predict FAIL: {e}")
        return False


def cmd_start(bus: can.Bus):
    global loop_thread
    if loop_thread is not None and loop_thread.is_alive():
        print("loop already running")
        return
    with input_lock:
        if reset_reason is not None:
            print(f"start refused: {reset_reason}; run reset first, with the pilot standing straight")

            return

        if estop_latched.is_set():
            print("ESTOP is latched locally; send reset, then collect fresh input before restart")
            return
        loop_stop_evt.clear()

    # End the last stop's zeros before this run can send torque.
    zero_stop_evt.set()

    if zero_thread is not None:
        zero_thread.join(timeout=1.0)

        if zero_thread.is_alive():
            print("start refused: still sending zero torque from the last stop; try again")

            return

    if (ALLOW_DEGRADED and not DRY_RUN):
        print(DEGRADED_TORQUE_WARNING)

    with loop_state_lock:
        loop_stats["cycles"] = 0
        loop_stats["infer_fails"] = 0
        loop_stats["overruns"] = 0
    loop_thread = threading.Thread(
        target=control_loop, args=(bus,), daemon=True
    )
    loop_thread.start()
    print("loop started (use 'estop' to stop, 'status' or 'watch' to inspect)")


def cmd_estop(bus: can.Bus):
    # ESTOP goes out before the loop is told to stop, so it is ahead of the loop's zeros.
    error = None

    try:
        can_system.send_estop(bus, can_common.NODE_PI)
    except can.CanError as e:
        error = e
    finally:
        estop_latched.set()
        loop_stop_evt.set()
        require_reset("ESTOP sent by estop")

    print("ESTOP broadcast sent" if error is None else f"ESTOP send failed: {error}")

    if loop_thread is not None and loop_thread.is_alive():
        loop_thread.join(timeout=1.0)


# PR4 retains the last-year reset request, handled by motor-enabled boards.
GLOBAL_RESET_CAN_ID = 0x67


def _clear_telemetry():
    """Discard pre-reset input; caller holds input_lock to exclude the listener."""
    global imu_receiver, input_after_s
    input_after_s = time.time()
    imu_receiver = can_v3.ImuReceiver()
    with state_lock:
        for joint in joints.values():
            joint.update(make_joint_state())
    with status_lock:
        for node in NODES:
            last_seen[node] = None
            last_imu_timestamp[node] = None
            stale_state[node] = False
    with loop_state_lock:
        loop_stats["last_pred_nm"] = None
        loop_stats["last_raw_nm"] = None


def cmd_reset(bus: can.Bus):
    """Cancel the sender before requesting reset; sending is not reset confirmation."""

    global reset_reason
    estop_latched.set()
    loop_stop_evt.set()
    if loop_thread is not None and loop_thread.is_alive():
        loop_thread.join(timeout=1.0)
        if loop_thread.is_alive():
            print("Reset request withheld: controller has not stopped; ESTOP remains latched")
            return False
    # Reuse the previous controller's standard, empty 0x67 frame. Invalidate
    # both cached data and in-flight old receive timestamps around the send.
    with input_lock:
        _clear_telemetry()
        msg = can.Message(arbitration_id=GLOBAL_RESET_CAN_ID, is_extended_id=False, data=[])
        try:
            bus.send(msg)
        except (OSError, can.CanError) as error:
            print(f"Global reset send failed: {error}; ESTOP remains latched locally")
            return False
        _clear_telemetry()
        estop_latched.clear()
        reset_reason = None
    print("Global reset request sent (ID 0x067); board resets are unconfirmed")
    print("  PR4 handles reset only on motor-enabled nodes; start requires fresh input")
    return True


JOINT_NAME_TO_NODE = {name: nid for nid, name in NODES.items()}


def parse_imu_only(text: str) -> set[int]:
    """Parse --imu-only joint names, e.g. left_knee,right_knee."""

    names = [name.strip() for name in text.split(",") if name.strip()]

    if (not names or any(name not in JOINT_NAME_TO_NODE for name in names)):
        raise argparse.ArgumentTypeError(f"expected joint names from {', '.join(sorted(JOINT_NAME_TO_NODE))}, got {text!r}")

    return {JOINT_NAME_TO_NODE[name] for name in names}


def _format_forced_joints() -> str:
    if not FORCE_ZERO_ENCODERS:
        return "{} (no joints forced)"
    names = sorted(NODES[nid] for nid in FORCE_ZERO_ENCODERS)
    return "{" + ", ".join(names) + "}"


def cmd_zeroenc(parts: list[str]):
    """Show or set FORCE_ZERO_ENCODERS (per-joint) at runtime."""
    global FORCE_ZERO_ENCODERS
    if len(parts) == 1:
        print(f"FORCE_ZERO_ENCODERS = {_format_forced_joints()}")
        return
    if not DRY_RUN:
        print("zeroenc overrides require dry-run; live V3 control requires actual feedback")
        return
    args = parts[1:]
    if len(args) == 1 and args[0] in ("none", "clear", "off"):
        FORCE_ZERO_ENCODERS = set()
    elif len(args) == 1 and args[0] in ("all", "on"):
        FORCE_ZERO_ENCODERS = set(NODES.keys())
    else:
        unknown = [a for a in args if a not in JOINT_NAME_TO_NODE]
        if unknown:
            print(f"zeroenc: unknown joint(s): {', '.join(unknown)}")
            print(f"  valid joints: {', '.join(sorted(JOINT_NAME_TO_NODE))}")
            print("  or: all, none")
            return
        FORCE_ZERO_ENCODERS = {JOINT_NAME_TO_NODE[a] for a in args}
    print(f"FORCE_ZERO_ENCODERS = {_format_forced_joints()}")
    if FORCE_ZERO_ENCODERS:
        print("  encoder columns for those joints will be zero on subsequent ticks")
    else:
        print("  encoder columns will reflect real motor position again")


def cmd_mirrorknee(parts: list[str]):
    """Toggle or set MIRROR_KNEE_TO_HIP at runtime."""
    global MIRROR_KNEE_TO_HIP
    if not DRY_RUN:
        print("mirrorknee requires dry-run; live V3 control requires each joint's encoder")
        return
    if len(parts) == 1:
        MIRROR_KNEE_TO_HIP = not MIRROR_KNEE_TO_HIP
    elif len(parts) == 2 and parts[1] in ("on", "off"):
        MIRROR_KNEE_TO_HIP = (parts[1] == "on")
    else:
        print("usage: mirrorknee            (toggle)")
        print("       mirrorknee on | off   (set explicitly)")
        return
    state = "ON" if MIRROR_KNEE_TO_HIP else "OFF"
    print(f"MIRROR_KNEE_TO_HIP = {state}")
    if MIRROR_KNEE_TO_HIP:
        print("  left_knee encoder copies left_hip; right_knee copies right_hip")
        if FORCE_ZERO_ENCODERS:
            print(f"  (FORCE_ZERO_ENCODERS takes precedence for: "
                  f"{_format_forced_joints()})")
    else:
        print("  knees use their own encoder source again")


def cmd_assist(parts: list[str]):
    """Show or set ASSIST_SCALE at runtime."""
    global ASSIST_SCALE
    if len(parts) == 1:
        print(f"ASSIST_SCALE = {ASSIST_SCALE:.2f} "
              f"({ASSIST_SCALE * 100:.0f}% of model output)")
        return
    if len(parts) != 2:
        print("usage: assist             (show current value)")
        print("       assist <0.0..1.0>  (set scale, e.g. 0.2 for 20%)")
        return
    try:
        scale = float(parts[1])
    except ValueError:
        print(f"assist: not a number: {parts[1]!r}")
        return
    if not (0.0 <= scale <= 1.0):
        print(f"assist: must be in [0.0, 1.0], got {scale}")
        return
    ASSIST_SCALE = scale
    print(f"ASSIST_SCALE = {ASSIST_SCALE:.2f} "
          f"({ASSIST_SCALE * 100:.0f}% of model output)")
    print("  takes effect on the next control cycle")


def cmd_ema(parts: list[str]):
    """Show or set EMA_ALPHA at runtime. `ema off` disables smoothing."""
    global EMA_ALPHA
    if len(parts) == 1:
        if EMA_ALPHA is None:
            print("EMA disabled")
        else:
            print(f"EMA_ALPHA = {EMA_ALPHA:.2f}")
        return
    if len(parts) != 2:
        print("usage: ema             (show current value)")
        print("       ema <0.0..1.0>  (set alpha; smaller = smoother)")
        print("       ema off         (disable smoothing)")
        return
    if parts[1] == "off":
        EMA_ALPHA = None
        print("EMA disabled")
        return
    try:
        alpha = float(parts[1])
    except ValueError:
        print(f"ema: not a number: {parts[1]!r}")
        return
    if not (0.0 < alpha <= 1.0):
        print(f"ema: alpha must be in (0.0, 1.0], got {alpha}")
        return
    EMA_ALPHA = alpha
    print(f"EMA_ALPHA = {EMA_ALPHA:.2f}")
    print("  applied on next cycle; state resets if previously disabled")


def cmd_outrate(parts: list[str]):
    """Show or set OUTPUT_HZ at runtime."""
    global OUTPUT_HZ
    if len(parts) == 1:
        send_every = max(1, CONTROL_HZ // max(1, int(OUTPUT_HZ)))
        print(f"OUTPUT_HZ = {OUTPUT_HZ} "
              f"(send every {send_every} cycles of {CONTROL_HZ} Hz loop)")
        return
    if len(parts) != 2:
        print("usage: outrate            (show current value)")
        print(f"       outrate <hz>       (1..{CONTROL_HZ}; divisor of "
              f"{CONTROL_HZ} for even cadence)")
        return
    try:
        hz = int(parts[1])
    except ValueError:
        print(f"outrate: not an integer: {parts[1]!r}")
        return
    if not (1 <= hz <= CONTROL_HZ):
        print(f"outrate: must be in [1, {CONTROL_HZ}], got {hz}")
        return
    OUTPUT_HZ = hz
    send_every = max(1, CONTROL_HZ // OUTPUT_HZ)
    actual_hz = CONTROL_HZ / send_every
    print(f"OUTPUT_HZ = {OUTPUT_HZ} "
          f"(send every {send_every} cycles -> ~{actual_hz:.1f} Hz effective)")
    if actual_hz != hz:
        print(f"  note: {CONTROL_HZ} Hz / {hz} = {CONTROL_HZ / hz:.2f}, "
              "rounded to nearest integer divisor")


def cmd_dryrun(parts: list[str]):
    """Toggle or set DRY_RUN at runtime."""
    global DRY_RUN
    if loop_thread is not None and loop_thread.is_alive():
        print("stop the loop before changing dry-run mode; then collect a fresh input window")
        return
    if len(parts) == 1:
        DRY_RUN = not DRY_RUN
    elif len(parts) == 2 and parts[1] in ("on", "off"):
        DRY_RUN = (parts[1] == "on")
    else:
        print("usage: dryrun            (toggle)")
        print("       dryrun on | off   (set explicitly)")
        return
    state = "ON" if DRY_RUN else "OFF"
    print(f"DRY_RUN = {state}")
    if DRY_RUN:
        print("  inference still runs; no TORQUE_CMD frames will be sent")
    else:
        FORCE_ZERO_ENCODERS.clear()
        with state_lock:
            for joint in joints.values():
                joint["samples"].clear()
                joint["intervals_ms"].clear()
                joint["last_pair_t_s"] = None
        print("  live mode selected; start to collect a full fresh input window")


def cmd_status():
    with loop_state_lock:
        stats = dict(loop_stats)
    print(f"  running:               {stats['running']}")
    print(f"  cycles:                {stats['cycles']}")
    print(f"  infer_fails:           {stats['infer_fails']}")
    print(f"  overruns:              {stats['overruns']}")
    print(f"  FORCE_ZERO_ENCODERS:   {_format_forced_joints()}")
    print(f"  MIRROR_KNEE_TO_HIP:    {'ON' if MIRROR_KNEE_TO_HIP else 'OFF'}")
    print(f"  ASSIST_SCALE:          {ASSIST_SCALE:.2f}")
    print(f"  TORQUE_CLAMP_NM:       +/- {TORQUE_CLAMP_NM:.2f}")
    print(f"  DRY_RUN:               {'ON' if DRY_RUN else 'OFF'}")
    print(f"  ALLOW_DEGRADED:        {'ON' if ALLOW_DEGRADED else 'OFF'}"
          + (f" ({stats['degraded_joints']})" if stats["degraded_joints"] else ""))
    if EMA_ALPHA is None:
        print(f"  EMA_ALPHA:             OFF")
    else:
        print(f"  EMA_ALPHA:             {EMA_ALPHA:.2f}")
    send_every = max(1, CONTROL_HZ // max(1, int(OUTPUT_HZ)))
    print(f"  OUTPUT_HZ:             {OUTPUT_HZ} "
          f"(send every {send_every} cycles -> {CONTROL_HZ / send_every:.1f} Hz)")
    if stats["last_cycle_ms"] is not None:
        print(f"  last_cycle_ms:         {stats['last_cycle_ms']:.2f}")
    if stats["last_infer_ms"] is not None:
        print(f"  last_infer_ms:         {stats['last_infer_ms']:.2f}")
    if stats["last_pred_nm"] is not None:
        labels = ["hip_l", "knee_l", "hip_r", "knee_r"]
        for label, v in zip(labels, stats["last_pred_nm"]):
            print(f"  {label:>8}:              {v:+.4f} Nm")
    gate_thr = 2.0 * HIP_MOTION_GATE_DEG
    for side, rng_key, gated_key, cd_key in (
        ("hip_l", "hip_l_range_deg", "hip_l_gated", "hip_l_cooldown_s"),
        ("hip_r", "hip_r_range_deg", "hip_r_gated", "hip_r_cooldown_s"),
    ):
        rng = stats[rng_key]
        cd = stats[cd_key]
        state_str = ("GATED" if stats[gated_key] else "active")
        if cd is not None and cd > 0:
            state_str += f", cooldown {cd:.2f}s"
        if rng is None:
            print(f"  {side} range:           -- ({state_str})")
        else:
            print(f"  {side} range:           {rng:5.2f} deg "
                  f"(threshold {gate_thr:.1f}, {state_str})")
    if stats["last_fault"]:
        print(f"  last_fault:            {stats['last_fault']}")
    with status_lock:
        joint_marks = {
            nid: ("stale" if stale_state[nid]
                  else ("ok" if last_seen[nid] is not None else "absent"))
            for nid in NODES
        }
    # Per-joint input diagnostics (mean inter-pair interval -> Hz, raw buffer
    # span). The model needs span >= 1.87 s to assemble a window.
    with state_lock:
        diag = {}
        for nid in NODES:
            samples = joints[nid]["samples"]
            intervals = list(joints[nid]["intervals_ms"])
            mean_dt = (sum(intervals) / len(intervals)) if intervals else None
            span_s = (samples[-1][0] - samples[0][0]
                      if len(samples) > 1 else 0.0)
            diag[nid] = (len(samples), span_s, mean_dt)
    for nid, label in NODES.items():
        n_samp, span_s, mean_dt = diag[nid]
        hz_s = f"{1000.0 / mean_dt:5.1f} Hz" if mean_dt else "  -- Hz"
        dt_s = f"{mean_dt:5.2f} ms" if mean_dt else "  -- ms"
        print(f"  {label:>10}:           {joint_marks[nid]:>6}  "
              f"samples={n_samp:4d}  span={span_s:4.2f}s  "
              f"dt={dt_s}  rate={hz_s}")


def _watch_row(nid: int, sent: float | None, degraded: dict[str, str], gates: dict, now: float) -> str:
    online = joint_is_online(nid)

    with status_lock:
        last = last_seen[nid]
        drops = stale_drops[nid]

    with state_lock:
        joint = joints[nid]
        motor = dict(joint["motor"]) if joint["motor"] is not None else None
        setpoint = joint["current_setpoint"]
        intervals = list(joint["intervals_ms"])

    imu = "absent" if last is None else ("ok" if online else "STALE")
    age = "--" if last is None else f"{max(0.0, now - last):.1f}"
    hz = f"{1000.0 * len(intervals) / sum(intervals):.0f}" if (intervals and sum(intervals) > 0) else "--"
    pos = iq = "--"

    if (motor is not None and can_v3.fresh_motor(motor, now)):
        pos, iq = f"{motor['position']:+.1f}", f"{motor['phase_current']:+.2f}"
    elif motor is not None:
        pos = "stale"

    set_a = "--" if setpoint is None else f"{setpoint[0]:+.2f}"
    sent_nm = "--" if sent is None else f"{sent:+.2f}"
    gated, cooldown = gates.get(nid, (False, None))
    name = NODES[nid]

    if name in degraded:
        state = f"degraded: {WATCH_REASONS.get(degraded[name], degraded[name])}"
    elif gated:
        state = "GATED" + (f" {cooldown:.1f}s" if cooldown else "")
    else:
        state = "ok"

    if drops:
        state += f", {drops} drops"

    return f"{name:<10} {imu:<6} {age:>4} {hz:>3} {pos:>6} {iq:>6} {set_a:>6} {sent_nm:>6}  {state}"


def _watch_frame(previous: tuple[float, int] | None = None, now: float | None = None) -> tuple[list[str], tuple[float, int]]:
    """WATCH_LINES of live state; `previous` is the last frame's (time, cycles) for the loop rate."""

    now = time.monotonic() if now is None else now

    with loop_state_lock:
        stats = dict(loop_stats)

    rate = "-- Hz"

    if (previous is not None and now > previous[0]):
        rate = f"{max(0.0, (stats['cycles'] - previous[1]) / (now - previous[0])):.1f} Hz"

    cycle_ms = "--" if stats["last_cycle_ms"] is None else f"{stats['last_cycle_ms']:.1f}"
    infer_ms = "--" if stats["last_infer_ms"] is None else f"{stats['last_infer_ms']:.1f}"
    lines = [
        f"watch {datetime.datetime.now():%H:%M:%S}  Enter: prompt  command+Enter: run it  Ctrl+C: ESTOP and exit",
        f"loop {'RUNNING' if stats['running'] else 'stopped'} {rate}  cycles {stats['cycles']}  "
        f"cycle {cycle_ms} ms  infer {infer_ms} ms",
        f"assist {ASSIST_SCALE:.2f}  {'DRY-RUN' if DRY_RUN else 'live'}  {'ESTOP LATCHED' if estop_latched.is_set() else 'no ESTOP'}  "
        f"fails {stats['infer_fails']}  overruns {stats['overruns']}  fault: {stats['last_fault'] or '-'}",
        f"{'joint':<10} {'imu':<6} {'age':>4} {'Hz':>3} {'pos':>6} {'iq A':>6} {'set A':>6} {'out Nm':>6}  state",
    ]
    degraded = dict(part.split(": ", 1) for part in (stats["degraded_joints"] or "").split("; ") if ": " in part)
    gates = {can_common.NODE_LEFT_HIP: (stats["hip_l_gated"], stats["hip_l_cooldown_s"]),
             can_common.NODE_RIGHT_HIP: (stats["hip_r_gated"], stats["hip_r_cooldown_s"])}

    for nid, sent in zip(OUTPUT_NODE_ORDER, stats["last_pred_nm"] or (None,) * len(OUTPUT_NODE_ORDER)):
        lines.append(_watch_row(nid, sent, degraded, gates, now))

    events = console_out.recent_events()
    lines.append("recent messages:")
    lines += [f"  {event}" for event in events] + [""] * (WATCH_EVENT_LINES - len(events))

    return lines, (now, stats["cycles"])


def cmd_watch(stdin=None) -> str:
    """Redraw the live view in place until Enter; return the line typed meanwhile."""

    if not console_out.interactive:
        print("watch needs an interactive terminal with readline; use status")

        return ""

    stdin = sys.stdin if stdin is None else stdin
    previous = None
    console_out.begin_watch()

    try:
        while True:
            lines, previous = _watch_frame(previous)
            console_out.draw_watch(lines)
            ready, _, _ = select.select([stdin], [], [], WATCH_PERIOD_S)

            if ready:
                return stdin.readline().strip()
    finally:
        console_out.end_watch()


def print_help():
    print("\ncommands:")
    print("  health             probe /health and /predict_msgpack with zeros")
    print("  start              begin closed-loop control (collect -> infer -> torque)")
    print("                     needs reset after launch, any ESTOP or a motor joint dropping out")
    print("  estop              broadcast ESTOP and stop the loop")
    print("  reset              stop loop, request PR4 reset (0x67), discard input history")
    print("  status             show cycle stats, last prediction, joint liveness")
    print("  watch              live view, redrawn until Enter (a typed command then runs)")
    print("  zeroenc [<joint>...|all|none]  show/set which joints force encoder=0")
    print("  mirrorknee [on|off] toggle (or set) MIRROR_KNEE_TO_HIP at runtime")
    print("  assist [<0.0..1.0>] show or set assist scale (fraction of model output)")
    print("  dryrun [on|off]    toggle (or set) dry-run mode (suppress torque sends)")
    print("  ema [<alpha>|off]  show/set EMA smoothing on the output torque")
    print("  outrate [<hz>]     show/set torque send rate (Hz; default 30)")
    print("  h                  show this help")
    print("  quit               exit (broadcasts ESTOP first)")
    print()


def handle_command(bus: can.Bus, raw: str) -> bool:
    parts = raw.strip().lower().split()
    if not parts:
        return True
    cmd = parts[0]
    if cmd in ("quit", "exit"):
        return False
    if cmd == "h" or cmd == "help":
        print_help()
        return True
    if cmd == "health":
        cmd_health()
        return True
    if cmd == "start":
        cmd_start(bus)
        return True
    if cmd == "estop":
        cmd_estop(bus)
        return True
    if cmd == "reset":
        cmd_reset(bus)
        return True
    if cmd == "status":
        cmd_status()
        return True
    if cmd == "watch":
        line = cmd_watch()

        return handle_command(bus, line) if line else True
    if cmd == "zeroenc":
        cmd_zeroenc(parts)
        return True
    if cmd == "mirrorknee":
        cmd_mirrorknee(parts)
        return True
    if cmd == "assist":
        cmd_assist(parts)
        return True
    if cmd == "dryrun":
        cmd_dryrun(parts)
        return True
    if cmd == "ema":
        cmd_ema(parts)
        return True
    if cmd == "outrate":
        cmd_outrate(parts)
        return True
    print("unknown command, type 'h' for help")
    return True


# ─────────────────────────── main ───────────────────────────

def main():
    global ASSIST_SCALE, motor_map, feedback_source, DRY_RUN, ALLOW_DEGRADED, IMU_ONLY_JOINTS
    parser = argparse.ArgumentParser(description="V3 SPI IMU torque-controller Pi application")
    parser.add_argument("channel", nargs="?", default="can1")
    parser.add_argument("assist_scale", nargs="?", type=float, default=ASSIST_SCALE)
    parser.add_argument("--feedback-source", choices=can_v3.FEEDBACK_SOURCES,
                        default="forwarded", help="forwarded PR4 status (default) or raw direct0x29")
    parser.add_argument("--motor-map", type=can_v3.parse_motor_map,
                        default=dict(can_v3.DEFAULT_MOTOR_MAP))
    parser.add_argument("--dry-run", action="store_true", help="run diagnostics without torque output")
    parser.add_argument("--allow-degraded", action="store_true",
                        help="bench data only: keep running with missing/stale joints zero-filled and zero torque on every joint")
    parser.add_argument("--imu-only", type=parse_imu_only, default=set(), metavar="JOINTS", help="joints without motors, e.g. left_knee,right_knee: IMU required, angle zero-filled, zero torque")
    args = parser.parse_args()
    if not math.isfinite(args.assist_scale) or not 0.0 <= args.assist_scale <= 1.0:
        parser.error("assist_scale must be finite and within [0, 1]")
    channel = args.channel
    motor_map = args.motor_map
    feedback_source = args.feedback_source
    ASSIST_SCALE = args.assist_scale
    DRY_RUN = args.dry_run
    ALLOW_DEGRADED = args.allow_degraded
    IMU_ONLY_JOINTS = args.imu_only

    print("Exoskeleton V3 SPI IMU Inference Loop")
    print(f"Motor feedback source: {feedback_source}; configured driver map: {motor_map}")
    print("Driver labels follow firmware JOINT_MOTOR_ID defaults; they do not configure motors")
    print("=" * 50)
    print(f"CAN interface:   {channel}")
    print(f"Inference URL:   {PREDICT_URL}")
    print(f"Control rate:    {CONTROL_HZ} Hz")
    print(f"Window:          {WINDOW_LEN} x {FEATURE_COUNT} float32  "
          f"({WINDOW_DT_S * 1000:.0f} ms grid, {WINDOW_SPAN_S:.2f} s span)")
    print(f"Assist scale:    {ASSIST_SCALE:.2f}  ({ASSIST_SCALE * 100:.0f}% of model output)")
    print(f"Torque clamp:    +/- {TORQUE_CLAMP_NM:.2f} Nm")
    print(f"Hip motion gate: +/- {HIP_MOTION_GATE_DEG:.1f} deg "
          f"(hips zeroed when last {WINDOW_SPAN_S:.2f}s range "
          f"<= {2 * HIP_MOTION_GATE_DEG:.1f} deg; "
          f"cooldown {HIP_GATE_COOLDOWN_S:.1f}s)")
    print(f"Dry run:         {'ON (no torques sent)' if DRY_RUN else 'OFF'}")
    print(f"Degraded joints: {'CONTINUE (zero-filled, zero torque on every joint)' if ALLOW_DEGRADED else 'STOP (zero torque, no ESTOP)'}")
    imu_only = ", ".join(sorted(NODES[nid] for nid in IMU_ONLY_JOINTS))
    print(f"IMU-only joints: {imu_only + ' (angle zero-filled, zero torque)' if imu_only else 'none'}")
    print(f"Gate ramp:       up {HIP_GATE_RAMP_UP_S:.1f}s, down {HIP_GATE_RAMP_DOWN_S:.1f}s")
    if (ALLOW_DEGRADED and not DRY_RUN):
        print(DEGRADED_TORQUE_WARNING)
    print(f"EMA alpha:       {'OFF' if EMA_ALPHA is None else f'{EMA_ALPHA:.2f}'}")
    _send_every_init = max(1, CONTROL_HZ // max(1, int(OUTPUT_HZ)))
    print(f"Output rate:     {OUTPUT_HZ} Hz "
          f"(send every {_send_every_init} cycles)")
    if FORCE_ZERO_ENCODERS:
        print(f"WARNING: FORCE_ZERO_ENCODERS = {_format_forced_joints()} -- "
              "those joints' encoder columns are zero regardless of motor "
              "position")
    if MIRROR_KNEE_TO_HIP:
        print("WARNING: MIRROR_KNEE_TO_HIP=True -- knee encoders copy "
              "their corresponding hip encoder")
    print("=" * 50)

    try:
        bus = can_common.create_bus(channel)
    except (OSError, can.CanError) as e:
        print(f"[FATAL] cannot open CAN interface '{channel}': {e}")
        print(f"  hint: sudo ip link set {channel} up type can bitrate 1000000")
        sys.exit(1)

    console_out.attach_terminal()
    listener = threading.Thread(target=can_listener, args=(bus,), daemon=True)
    listener.start()
    threading.Thread(target=stale_watchdog, daemon=True).start()

    session_ts = datetime.datetime.now(datetime.timezone.utc).strftime(
        "%Y%m%dT%H%M%SZ")
    log_path = LOG_DIR / f"inference_{session_ts}.csv"
    log_stop_evt = threading.Event()
    threading.Thread(
        target=session_logger, args=(log_path, log_stop_evt), daemon=True
    ).start()
    print(f"Session log:     {log_path}")

    print_help()

    try:
        while True:
            try:
                raw = console_out.read_command("> ")
            except EOFError:
                break
            if not handle_command(bus, raw):
                break
    except KeyboardInterrupt:
        print("\nCtrl+C: sending ESTOP...")
    finally:
        # ESTOP goes out before the loop is told to stop, so it is ahead of the loop's zeros.
        try:
            can_system.send_estop(bus, can_common.NODE_PI)
        except can.CanError:
            pass
        finally:
            loop_stop_evt.set()
            log_stop_evt.set()

        if loop_thread is not None and loop_thread.is_alive():
            loop_thread.join(timeout=1.0)

        # The zeros need the bus, so let them finish before closing it.
        if (zero_thread is not None and zero_thread.is_alive()):
            print(f"Sending zero torque for up to {ZERO_HOLD_S:.0f} s before closing CAN...")
            zero_thread.join(timeout=ZERO_HOLD_S + 1.0)

        close_can(bus, listener)


if __name__ == "__main__":
    main()
