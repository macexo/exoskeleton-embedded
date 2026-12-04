"""Synthetic IMU and motor-status data for offline benchmarks of issue #19.

Never runs on the suit. ``fill_buffers`` writes the inference loop's joint
deques directly. ``CanFeeder`` replays standard 11-bit V3 frames through
``process_msg`` (accel ``(3 << 7) | (node << 4)``, gyro ``(4 << 7) | (node << 4)``,
motor status ``(2 << 7) | (node << 4)``).
"""

from __future__ import annotations

import math
import random
import struct
import sys
import threading
import time
from pathlib import Path

import can

# Accel scale: raw count x this factor = g. Same value as can_v3.ACCEL_G_PER_COUNT.
_ACCEL_G_PER_COUNT = 0.000488
_JITTER_S = 0.0002  # +/-0.2 ms on each sample interval
_MIN_STEP_S = 1e-6


class HiresClock:
    # time.time() can be coarse on Windows, and duplicate timestamps make
    # ImuReceiver drop samples as late.
    def __init__(self):
        self._epoch = time.time()
        self._perf = time.perf_counter()

    def now(self) -> float:
        """Epoch seconds: construction-time ``time.time()`` plus the perf-counter delta."""
        return self._epoch + (time.perf_counter() - self._perf)


def fill_buffers(
    loop,
    n_samples: int,
    t_end: float | None = None,
    rate_hz: float = 417.0,
    seed: int = 0,
    gait_hz: float = 1.0,
    hip_amp_deg: float = 20.0,
) -> float:
    """Replace every joint buffer with ``n_samples`` strictly increasing samples.

    Samples end at ``t_end`` (default ``time.time()``). Spacing is ``1/rate_hz``
    plus uniform jitter of +/-0.2 ms. One ``random.Random(seed)`` stream is
    shared across ``loop.NODES`` so the fill is deterministic. Returns ``t_end``.
    """
    if t_end is None:
        t_end = time.time()
    rng = random.Random(seed)
    dt = 1.0 / rate_hz
    amp = math.radians(hip_amp_deg)
    prepared: list[tuple[int, list[tuple]]] = []
    for nid in loop.NODES:
        times = _sample_times(rng, int(n_samples), t_end, dt)
        built = []
        for t in times:
            accel = (rng.gauss(0.0, 1.0), 9.81 + rng.gauss(0.0, 1.0), rng.gauss(0.0, 1.0))
            gyro = (rng.gauss(0.0, 0.5), rng.gauss(0.0, 0.5), rng.gauss(0.0, 0.5))
            enc = amp * math.sin(2.0 * math.pi * gait_hz * t + nid)
            built.append((t, accel, gyro, enc))
        prepared.append((nid, built))

    with loop.state_lock:
        for nid, built in prepared:
            samples = loop.joints[nid]["samples"]
            samples.clear()
            samples.extend(built)
    # joint_is_online reads these under status_lock, not state_lock.
    with loop.status_lock:
        for nid, built in prepared:
            if not built:
                continue
            loop.last_seen[nid] = time.monotonic()
            loop.last_imu_timestamp[nid] = built[-1][0]
    return t_end


def _sample_times(rng: random.Random, n_samples: int, t_end: float, dt: float) -> list[float]:
    """n_samples host timestamps ending exactly at t_end, strictly increasing."""
    if n_samples <= 0:
        return []
    times = [t_end] * n_samples
    for i in range(n_samples - 2, -1, -1):
        step = dt + rng.uniform(-_JITTER_S, _JITTER_S)
        if step <= 0.0:
            step = _MIN_STEP_S
        times[i] = times[i + 1] - step
        if times[i] >= times[i + 1]:
            times[i] = math.nextafter(times[i + 1], -math.inf)
    return times


def _frame(arbitration_id: int, data: bytes, timestamp: float) -> can.Message:
    return can.Message(
        arbitration_id=arbitration_id,
        data=data,
        is_extended_id=False,
        timestamp=timestamp,
    )


def _pack_xyz(seq: int, raw) -> bytes:
    x, y, z = (int(value) for value in raw)
    return struct.pack("<Hhhh", seq & 0xFFFF, x, y, z)


def imu_frames(node: int, seq: int, accel_raw, gyro_raw, timestamp: float):
    """Accel and gyro halves of one sample. Both carry ``seq`` and ``timestamp``."""
    stamp = float(timestamp)
    node = int(node)
    accel = _frame((3 << 7) | (node << 4), _pack_xyz(seq, accel_raw), stamp)
    gyro = _frame((4 << 7) | (node << 4), _pack_xyz(seq, gyro_raw), stamp)
    return accel, gyro


def motor_status_frame(node: int, position_deg: float, timestamp: float) -> can.Message:
    """Forwarded motor status. Position is 0.1 degree units; fault 0 means ok."""
    raw_pos = int(position_deg * 10.0)
    data = struct.pack("<hhhbB", raw_pos, 0, 0, 0, 0)
    return _frame((2 << 7) | (int(node) << 4), data, float(timestamp))


class CanFeeder(threading.Thread):
    """Daemon thread that feeds synthetic V3 frames into ``loop.process_msg``.

    Default motor_nodes=(1, 2) mirrors the Nov 28 suit test, where the knee
    motors were unplugged.
    """

    def __init__(self, loop, motor_nodes=(1, 2), imu_hz=417.0, motor_hz=100.0, seed=0):
        super().__init__(name="can-feeder", daemon=True)
        self.loop = loop
        self.motor_nodes = tuple(motor_nodes)
        self.imu_hz = float(imu_hz)
        self.motor_hz = float(motor_hz)
        self.seed = seed
        self.frames_sent = 0
        # Not named _stop: threading.Thread.join calls Thread._stop().
        self._halt = threading.Event()

    def stop(self):
        """Ask the thread to leave its loop and wait until it does."""
        self._halt.set()
        if self.is_alive() and threading.current_thread() is not self:
            self.join()

    def run(self):
        clock = HiresClock()
        rng = random.Random(self.seed)
        origin = clock.now()
        imu_dt = 1.0 / self.imu_hz
        motor_dt = 1.0 / self.motor_hz
        imu_i = 0
        motor_i = 0
        seq = 0
        while not self._halt.is_set():
            now = clock.now()
            # A tick is due on the hires schedule. Hold it until time.time()
            # reaches that stamp as well: on Windows the wall clock steps in
            # ~15.6 ms, so a hires stamp can sit ahead of it, and
            # joint_is_online / fresh_motor treat a future host stamp as absent.
            wall = time.time()
            while True:
                imu_t = origin + imu_i * imu_dt
                motor_t = origin + motor_i * motor_dt
                imu_due = imu_t <= now and imu_t <= wall
                motor_due = motor_t <= now and motor_t <= wall
                # Motor first when both are due at the same time, so a hip
                # sample is not stored with a zero angle and then wiped.
                if motor_due and (not imu_due or motor_t <= imu_t):
                    self._send_motor(motor_t)
                    motor_i += 1
                elif imu_due:
                    self._send_imu(imu_t, seq, rng)
                    seq = (seq + 1) & 0xFFFF
                    imu_i += 1
                else:
                    break
            self._halt.wait(0.001)

    def _send_imu(self, timestamp: float, seq: int, rng: random.Random) -> None:
        one_g = int(round(1.0 / _ACCEL_G_PER_COUNT))
        for node in self.loop.NODES:
            accel_raw = (
                rng.randint(-5, 5),
                one_g + rng.randint(-5, 5),
                rng.randint(-5, 5),
            )
            gyro_raw = (rng.randint(-5, 5), rng.randint(-5, 5), rng.randint(-5, 5))
            for frame in imu_frames(node, seq, accel_raw, gyro_raw, timestamp):
                self.loop.process_msg(frame)
                self.frames_sent += 1

    def _send_motor(self, timestamp: float) -> None:
        for node in self.motor_nodes:
            position_deg = 20.0 * math.sin(2.0 * math.pi * 1.0 * timestamp + node)
            self.loop.process_msg(motor_status_frame(node, position_deg, timestamp))
            self.frames_sent += 1


def _self_check() -> None:
    src_pi = Path(__file__).resolve().parents[1]
    sys.path.insert(0, str(src_pi))
    import pi_inference_loop as L

    t_end = fill_buffers(L, 4096)
    print(f"fill_buffers t_end={t_end:.6f}")
    with L.state_lock:
        for nid, name in L.NODES.items():
            samples = L.joints[nid]["samples"]
            n = len(samples)
            span = (samples[-1][0] - samples[0][0]) if n > 1 else 0.0
            print(f"  {name}: samples={n} span_s={span:.4f}")

    with L.state_lock:
        for nid in L.NODES:
            L.joints[nid]["samples"].clear()
    # As on the suit: knees without motor status keep IMU samples, angle zero-filled.
    L.ALLOW_DEGRADED = True
    feeder = CanFeeder(L)
    feeder.start()
    time.sleep(3.0)
    feeder.stop()
    print(f"CanFeeder frames_sent={feeder.frames_sent}")
    for nid, name in L.NODES.items():
        with L.state_lock:
            samples = L.joints[nid]["samples"]
            n = len(samples)
            enc = samples[-1][3] if n else None
        online = L.joint_is_online(nid)
        enc_s = "none" if enc is None else f"{enc:+.4f}"
        print(f"  {name}: samples={n} online={online} enc_rad={enc_s}")


if __name__ == "__main__":
    _self_check()
