"""Offline timing of the Pi inference control loop (issue #19).

Never runs on the suit. ``--mode stages`` times each call that
``control_loop()`` makes under ``--allow-degraded`` at several buffer fill
levels, using synthetic joint buffers and a local mock inference server.
``--mode e2e`` runs the real ``control_loop()`` against ``CanFeeder`` so
lock contention with CAN ingest is included.
"""

from __future__ import annotations

import argparse
import math
import platform
import sys
import threading
import time
from pathlib import Path

# src/pi must be first so this file can import the loop and the bench package.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import can
import msgpack
import pi_inference_loop as L
from bench.mock_inference_server import MockInferenceServer
from bench.synthetic_imu import CanFeeder, fill_buffers

_LEFT_HIP = 1
_RUNNING_WAIT_S = 10.0
_POLL_S = 0.002
_LOOP_JOIN_S = 2.0
_WINDOWS_NOTE = (
    "On Windows the cycle rate is limited by timer resolution, "
    "so compare last_cycle_ms only."
)

_STAGE_ROWS = (
    "readiness_ms",
    "assemble_ms",
    "resample_ms",
    "copy_flatten_ms",
    "hip_gate_ms",
    "pack_ms",
    "http_ms",
    "cycle_ms",
)


def _parse_fills(text: str) -> list[int]:
    fills = [int(part.strip()) for part in text.split(",") if part.strip()]
    if not fills:
        raise argparse.ArgumentTypeError("need at least one fill level")
    if any(n <= 0 for n in fills):
        raise argparse.ArgumentTypeError("fill levels must be positive integers")
    return fills


def _percentile(values: list[float], pct: float) -> float:
    """Nearest-rank percentile. ``pct`` is in 0..100."""
    ordered = sorted(values)
    rank = max(1, math.ceil(pct / 100.0 * len(ordered)))
    return ordered[rank - 1]


def _summarize(values: list[float]) -> tuple[float, float, float]:
    mean = sum(values) / len(values)
    return mean, _percentile(values, 95.0), max(values)


def _ms(start: float) -> float:
    return (time.perf_counter() - start) * 1000.0


def _format_report(fill_tables: list[tuple[int, dict[str, list[float]]]], iterations: int) -> str:
    lines = [
        f"Python {platform.python_version()} | {platform.platform()} | {iterations} iterations",
        "",
    ]
    for fill, samples in fill_tables:
        lines.append(f"## fill={fill}")
        lines.append("")
        lines.append("| stage | mean | p95 | max |")
        lines.append("| --- | ---: | ---: | ---: |")
        for name in _STAGE_ROWS:
            mean, p95, mx = _summarize(samples[name])
            lines.append(f"| {name} | {mean:.2f} | {p95:.2f} | {mx:.2f} |")
        lines.append("")
    return "\n".join(lines)


def _time_fill(fill: int, iterations: int, warmup: int) -> dict[str, list[float]]:
    t_end = fill_buffers(L, fill)
    # Every sample counts as post-start: the worst case seen on the suit.
    start = t_end - 60.0

    samples = {name: [] for name in _STAGE_ROWS}
    orig_resample = L._resample_to_grid
    resample_s = [0.0]

    def _timed_resample(raw):
        t0 = time.perf_counter()
        grid = orig_resample(raw)
        resample_s[0] += time.perf_counter() - t0
        return grid

    # Time resampling inside the real assemble_window; never copy the function.
    L._resample_to_grid = _timed_resample
    try:
        total = warmup + iterations
        for i in range(total):
            t0 = time.perf_counter()
            [L._joint_unready(nid, start) for nid in L.NODES]
            readiness_ms = _ms(t0)

            resample_s[0] = 0.0
            t0 = time.perf_counter()
            window = L.assemble_window(min_start_t_s=start)
            assemble_ms = _ms(t0)
            resample_ms = resample_s[0] * 1000.0
            copy_flatten_ms = assemble_ms - resample_ms
            if window is None:
                raise RuntimeError(f"assemble_window returned None at fill={fill}")

            t0 = time.perf_counter()
            L.hip_encoder_ranges_deg(min_start_t_s=start)
            hip_gate_ms = _ms(t0)

            t0 = time.perf_counter()
            msgpack.packb(window, use_single_float=True)
            pack_ms = _ms(t0)

            t0 = time.perf_counter()
            L.predict_msgpack(window)
            http_ms = _ms(t0)

            cycle_ms = readiness_ms + assemble_ms + hip_gate_ms + http_ms

            if i < warmup:
                continue
            samples["readiness_ms"].append(readiness_ms)
            samples["assemble_ms"].append(assemble_ms)
            samples["resample_ms"].append(resample_ms)
            samples["copy_flatten_ms"].append(copy_flatten_ms)
            samples["hip_gate_ms"].append(hip_gate_ms)
            samples["pack_ms"].append(pack_ms)
            samples["http_ms"].append(http_ms)
            samples["cycle_ms"].append(cycle_ms)
    finally:
        L._resample_to_grid = orig_resample

    return samples


def run_stages(fills: list[int], iterations: int, warmup: int, delay_ms: float) -> str:
    orig_online = L.joint_is_online
    orig_encoder = L.encoder_is_ready
    orig_resample = L._resample_to_grid
    orig_url = L.PREDICT_URL
    orig_degraded = L.ALLOW_DEGRADED
    server: MockInferenceServer | None = None
    try:
        L.ALLOW_DEGRADED = True
        # Keep readiness checks independent of the wall clock during timing.
        L.joint_is_online = lambda nid: True
        L.encoder_is_ready = lambda nid: True
        server = MockInferenceServer(delay_s=delay_ms / 1000.0)
        server.start()
        L.PREDICT_URL = server.base_url + "/predict_msgpack"

        fill_tables: list[tuple[int, dict[str, list[float]]]] = []
        for fill in fills:
            fill_tables.append((fill, _time_fill(fill, iterations, warmup)))
        return _format_report(fill_tables, iterations)
    finally:
        if server is not None:
            server.stop()
        L.joint_is_online = orig_online
        L.encoder_is_ready = orig_encoder
        L._resample_to_grid = orig_resample
        L.PREDICT_URL = orig_url
        L.ALLOW_DEGRADED = orig_degraded


def _wait_until_running(timeout_s: float) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        with L.loop_state_lock:
            if L.loop_stats["running"]:
                return
        time.sleep(_POLL_S)
    with L.loop_state_lock:
        fault = L.loop_stats["last_fault"]
        running = L.loop_stats["running"]
    raise RuntimeError(
        f"control loop did not become running within {timeout_s:.0f} s "
        f"(running={running}, last_fault={fault!r})"
    )


def _poll_cycles(seconds: float, t_run: float) -> list[tuple[float, int, float, int]]:
    records: list[tuple[float, int, float, int]] = []
    last_cycles: int | None = None
    deadline = t_run + seconds
    next_poll = t_run
    while True:
        now = time.perf_counter()
        if now >= deadline:
            break
        with L.loop_state_lock:
            cycles = int(L.loop_stats["cycles"])
            last_cycle_ms = L.loop_stats["last_cycle_ms"]
        with L.state_lock:
            n_left = len(L.joints[_LEFT_HIP]["samples"])
        if cycles != last_cycles:
            if last_cycle_ms is not None:
                records.append((now - t_run, cycles, float(last_cycle_ms), n_left))
            last_cycles = cycles
        next_poll += _POLL_S
        sleep_for = next_poll - time.perf_counter()
        if sleep_for > 0.0:
            time.sleep(sleep_for)
    return records


def _format_e2e_report(
    records: list[tuple[float, int, float, int]],
    seconds: float,
    knee_motors: bool,
    final_stats: dict,
) -> str:
    motors = "on" if knee_motors else "off"
    lines = [
        f"Python {platform.python_version()} | {platform.platform()} | "
        f"e2e {seconds:g} s | knee motors {motors}",
        "",
        "## per-second last_cycle_ms",
        "",
        "| second | left_hip_samples | cycles | mean | p95 | max |",
        "| --- | ---: | ---: | ---: | ---: | ---: |",
    ]
    by_second: dict[int, list[tuple[float, int, float, int]]] = {}
    for rec in records:
        by_second.setdefault(int(rec[0]), []).append(rec)
    for second in range(int(math.floor(seconds))):
        bucket = by_second.get(second, [])
        if not bucket:
            lines.append(f"| {second} |  | 0 |  |  |  |")
            continue
        samples_end = bucket[-1][3]
        cycle_ms = [row[2] for row in bucket]
        mean, p95, mx = _summarize(cycle_ms)
        lines.append(
            f"| {second} | {samples_end} | {len(bucket)} | "
            f"{mean:.2f} | {p95:.2f} | {mx:.2f} |"
        )
    lines.append("")
    lines.append(f"## steady-state (after left-hip buffer reached {L.RAW_BUFFER_LEN})")
    lines.append("")
    full_at = next(
        (i for i, rec in enumerate(records) if rec[3] >= L.RAW_BUFFER_LEN),
        None,
    )
    if full_at is None:
        lines.append(
            f"left-hip buffer never reached {L.RAW_BUFFER_LEN} samples "
            f"during this {seconds:g} s run."
        )
    else:
        steady = [rec[2] for rec in records[full_at:]]
        mean, p95, mx = _summarize(steady)
        lines.append(f"samples: {len(steady)}")
        lines.append(f"mean last_cycle_ms: {mean:.2f}")
        lines.append(f"p95 last_cycle_ms: {p95:.2f}")
        lines.append(f"max last_cycle_ms: {mx:.2f}")
    lines.append("")
    lines.append("## loop_stats")
    lines.append("")
    lines.append(f"overruns: {final_stats['overruns']}")
    lines.append(f"infer_fails: {final_stats['infer_fails']}")
    fault = final_stats["last_fault"]
    lines.append(f"last_fault: {fault if fault is not None else 'None'}")
    lines.append("")
    lines.append(_WINDOWS_NOTE)
    lines.append("")
    return "\n".join(lines)


def run_e2e(seconds: float, knee_motors: bool, delay_ms: float) -> str:
    orig_dry = L.DRY_RUN
    orig_degraded = L.ALLOW_DEGRADED
    orig_url = L.PREDICT_URL
    server: MockInferenceServer | None = None
    bus: can.Bus | None = None
    feeder: CanFeeder | None = None
    loop_thread: threading.Thread | None = None
    try:
        L.DRY_RUN = True  # no torque frames; everything else still runs
        L.ALLOW_DEGRADED = True
        L.loop_stop_evt.clear()
        L.estop_latched.clear()

        server = MockInferenceServer(delay_s=delay_ms / 1000.0)
        server.start()
        L.PREDICT_URL = server.base_url + "/predict_msgpack"

        # control_loop only uses the bus for sends and ESTOP; CanFeeder
        # injects through process_msg, the same path as the CAN listener.
        bus = can.Bus(interface="virtual", channel="bench_e2e")
        motor_nodes = (1, 2, 3, 4) if knee_motors else (1, 2)
        feeder = CanFeeder(L, motor_nodes=motor_nodes)
        feeder.start()
        loop_thread = threading.Thread(
            target=L.control_loop, args=(bus,), daemon=True,
        )
        loop_thread.start()

        _wait_until_running(_RUNNING_WAIT_S)
        t_run = time.perf_counter()
        records = _poll_cycles(seconds, t_run)
        with L.loop_state_lock:
            final_stats = {
                "overruns": L.loop_stats["overruns"],
                "infer_fails": L.loop_stats["infer_fails"],
                "last_fault": L.loop_stats["last_fault"],
            }
        return _format_e2e_report(records, seconds, knee_motors, final_stats)
    finally:
        L.loop_stop_evt.set()
        if loop_thread is not None:
            loop_thread.join(timeout=_LOOP_JOIN_S)
        if feeder is not None:
            feeder.stop()
        if bus is not None:
            bus.shutdown()
        if server is not None:
            server.stop()
        L.DRY_RUN = orig_dry
        L.ALLOW_DEGRADED = orig_degraded
        L.PREDICT_URL = orig_url


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Offline benchmarks of the Pi inference control loop (issue #19).",
    )
    parser.add_argument("--mode", choices=["stages", "e2e"], default="stages")
    parser.add_argument("--fills", default="800,1500,2500,3500,4096")
    parser.add_argument("--iterations", type=int, default=1000)
    parser.add_argument("--warmup", type=int, default=50)
    parser.add_argument("--delay-ms", type=float, default=1.0)
    parser.add_argument("--seconds", type=float, default=30.0)
    parser.add_argument("--knee-motors", action="store_true")
    parser.add_argument("--out", type=Path, default=None)
    args = parser.parse_args(argv)

    if args.mode == "stages":
        if args.iterations <= 0:
            parser.error("--iterations must be positive")
        if args.warmup < 0:
            parser.error("--warmup must be >= 0")
        try:
            fills = _parse_fills(args.fills)
        except (ValueError, argparse.ArgumentTypeError) as exc:
            parser.error(str(exc))
        report = run_stages(fills, args.iterations, args.warmup, args.delay_ms)
    else:
        if args.seconds <= 0:
            parser.error("--seconds must be positive")
        try:
            report = run_e2e(args.seconds, args.knee_motors, args.delay_ms)
        except RuntimeError as exc:
            print(str(exc), file=sys.stderr)
            return 1

    print(report, end="")
    if args.out is not None:
        args.out.write_text(report, encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
