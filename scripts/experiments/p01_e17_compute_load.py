#!/usr/bin/env python3
"""Generate bounded CPU or CUDA load for one E17 benchmark episode."""

from __future__ import annotations

import argparse
import json
import math
import multiprocessing
from pathlib import Path
import time
from typing import Optional, Sequence


def _cpu_worker(deadline: float, queue: multiprocessing.Queue) -> None:
    iterations = 0
    value = 0.123456789
    while time.monotonic() < deadline:
        value = math.sin(value) * math.cos(value) + 0.000001
        iterations += 1
    queue.put(iterations)


def run_cpu(duration: float, workers: int) -> dict:
    deadline = time.monotonic() + duration
    queue: multiprocessing.Queue = multiprocessing.Queue()
    processes = [
        multiprocessing.Process(target=_cpu_worker, args=(deadline, queue))
        for _ in range(workers)
    ]
    started = time.monotonic()
    for process in processes:
        process.start()
    for process in processes:
        process.join(duration + 5.0)
    if any(process.is_alive() or process.exitcode != 0 for process in processes):
        raise RuntimeError("CPU load worker did not finish cleanly")
    iterations = sum(int(queue.get(timeout=1.0)) for _ in processes)
    return {
        "resource": "cpu",
        "duration_seconds": time.monotonic() - started,
        "workers": workers,
        "iterations": iterations,
    }


def run_gpu(duration: float, matrix_size: int, yield_seconds: float = 0.0) -> dict:
    import torch

    if not torch.cuda.is_available():
        raise RuntimeError("CUDA is unavailable in the selected GPU-load Python environment")
    device = torch.device("cuda:0")
    left = torch.randn((matrix_size, matrix_size), device=device)
    right = torch.randn((matrix_size, matrix_size), device=device)
    torch.cuda.synchronize(device)
    started = time.monotonic()
    deadline = started + duration
    iterations = 0
    while time.monotonic() < deadline:
        result = left @ right
        left = result.mul(1.0e-4).add(left)
        iterations += 1
        if yield_seconds:
            time.sleep(yield_seconds)
    torch.cuda.synchronize(device)
    return {
        "resource": "gpu",
        "duration_seconds": time.monotonic() - started,
        "device": torch.cuda.get_device_name(device),
        "matrix_size": matrix_size,
        "iterations": iterations,
        "yield_seconds": yield_seconds,
    }


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--resource", choices=("cpu", "gpu"), required=True)
    parser.add_argument("--duration", type=float, default=20.0)
    parser.add_argument("--workers", type=int, default=max(1, min(4, multiprocessing.cpu_count())))
    parser.add_argument("--matrix-size", type=int, default=1024)
    parser.add_argument("--yield-seconds", type=float, default=0.0)
    parser.add_argument("--output", required=True, type=Path)
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    arguments = build_parser().parse_args(argv)
    try:
        if arguments.duration <= 0.0 or arguments.duration > 180.0:
            raise ValueError("duration must be in (0, 180] seconds")
        if arguments.workers < 1 or arguments.workers > 32:
            raise ValueError("workers must be in [1, 32]")
        if arguments.matrix_size < 256 or arguments.matrix_size > 4096:
            raise ValueError("matrix size must be in [256, 4096]")
        if arguments.yield_seconds < 0.0 or arguments.yield_seconds > 1.0:
            raise ValueError("yield seconds must be in [0, 1]")
        if arguments.output.exists():
            raise FileExistsError("refusing to overwrite output: " + str(arguments.output))
        result = (
            run_cpu(arguments.duration, arguments.workers)
            if arguments.resource == "cpu"
            else run_gpu(arguments.duration, arguments.matrix_size, arguments.yield_seconds)
        )
        result.update({"schema_version": 1, "status": "completed"})
        arguments.output.parent.mkdir(parents=True, exist_ok=True)
        arguments.output.write_text(
            json.dumps(result, indent=2, sort_keys=True) + "\n", encoding="utf-8"
        )
        print(json.dumps(result, sort_keys=True))
        return 0
    except (FileExistsError, OSError, RuntimeError, ValueError) as exc:
        print("ERROR: " + str(exc))
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
