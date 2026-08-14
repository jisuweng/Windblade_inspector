#!/usr/bin/env python3
"""Run the causal stop-height benchmark and write all result artifacts."""

import argparse
import json
import sys
from pathlib import Path

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from stop_height_experiment.lib.config import (DEFAULT_CONFIG,
                                               EXPECTED_ANGLES_DEG,
                                               METHOD_NAMES, SEEDS)
from stop_height_experiment.lib.data import (config_hash, configuration_payload,
                                             expected_angle_from_path)
from stop_height_experiment.lib.runner import run_benchmark


def _comma_values(value, converter=str):
    return tuple(converter(item.strip()) for item in value.split(",") if item.strip())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path,
                        help="ROS1 stopangle_*.bag files")
    parser.add_argument("--output", type=Path, default=Path("stop_height_results"))
    parser.add_argument("--methods", default=",".join(METHOD_NAMES),
                        help="comma-separated frozen method names")
    parser.add_argument("--seeds", default=",".join(str(value) for value in SEEDS),
                        help="comma-separated integer random seeds")
    parser.add_argument("--timeout-s", type=float, default=DEFAULT_CONFIG.trial_timeout_s,
                        help="wall-time limit for one bag/method/seed trial")
    parser.add_argument("--workers", type=int, default=1,
                        help="number of bags to process in parallel (default: 1)")
    parser.add_argument("--allow-partial", action="store_true",
                        help="allow fewer than five bags/methods/seeds (for smoke tests)")
    args = parser.parse_args()

    methods = _comma_values(args.methods)
    seeds = _comma_values(args.seeds, int)
    unknown = sorted(set(methods) - set(METHOD_NAMES))
    if unknown:
        parser.error("unknown methods: %s" % ", ".join(unknown))
    if args.workers < 1:
        parser.error("--workers must be at least 1")
    if not args.allow_partial:
        if len(args.bags) != 5:
            parser.error("formal run requires exactly five bags")
        if tuple(methods) != METHOD_NAMES:
            parser.error("formal run requires all eight methods in frozen order")
        if tuple(seeds) != SEEDS:
            parser.error("formal run requires seeds 0..9")
        parsed_angles = tuple(sorted(
            angle for angle in (expected_angle_from_path(path) for path in args.bags)
            if angle is not None))
        if parsed_angles != EXPECTED_ANGLES_DEG:
            parser.error("formal run requires one bag each for angles 0,15,30,60,90")

    manifest_rows, events, timeline_rows = run_benchmark(
        args.bags, methods, seeds, DEFAULT_CONFIG,
        timeout_s=args.timeout_s, workers=args.workers)
    try:
        from stop_height_experiment.lib.reporting import write_all
    except ImportError as exc:
        print("reporting module is unavailable: %s" % exc, file=sys.stderr)
        return 2
    write_all(args.output, manifest_rows, events, timeline_rows,
              method_names=methods)
    frozen = configuration_payload(DEFAULT_CONFIG)
    frozen.update({
        "config_hash": config_hash(DEFAULT_CONFIG),
        "selected_methods": list(methods),
        "selected_seeds": list(seeds),
        "bags": [str(path.resolve()) for path in args.bags],
        "formal_matrix": bool(not args.allow_partial),
        "workers": int(args.workers),
    })
    (args.output / "frozen_config.json").write_text(
        json.dumps(frozen, ensure_ascii=False, indent=2, sort_keys=True),
        encoding="utf-8")
    triggered = sum(event.triggered for event in events)
    print("Wrote %d events (%d triggered) to %s" %
          (len(events), triggered, args.output.resolve()))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
