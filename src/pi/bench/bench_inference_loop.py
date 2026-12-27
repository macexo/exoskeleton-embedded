"""Offline per-stage timing of the Pi inference control loop (issue #19).

Never runs on the suit. ``--mode stages`` times each call that
``control_loop()`` makes under ``--allow-degraded`` at several buffer fill
levels, using synthetic joint buffers and a local mock inference server.
"""

from __future__ import annotations

import argparse
import math
import platform
import sys
import time
from pathlib import Path

# src/pi must be first so this file can import the loop and the bench package.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import msgpack
import pi_inference_loop as L
from bench.mock_inference_server import MockInferenceServer
from bench.synthetic_imu import fill_buffers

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


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Offline benchmarks of the Pi inference control loop (issue #19).",
    )
    parser.add_argument("--mode", choices=["stages"], default="stages")
    parser.add_argument("--fills", default="800,1500,2500,3500,4096")
    parser.add_argument("--iterations", type=int, default=1000)
    parser.add_argument("--warmup", type=int, default=50)
    parser.add_argument("--delay-ms", type=float, default=1.0)
    parser.add_argument("--out", type=Path, default=None)
    args = parser.parse_args(argv)

    if args.iterations <= 0:
        parser.error("--iterations must be positive")
    if args.warmup < 0:
        parser.error("--warmup must be >= 0")
    try:
        fills = _parse_fills(args.fills)
    except (ValueError, argparse.ArgumentTypeError) as exc:
        parser.error(str(exc))

    report = run_stages(fills, args.iterations, args.warmup, args.delay_ms)
    print(report, end="")
    if args.out is not None:
        args.out.write_text(report, encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
