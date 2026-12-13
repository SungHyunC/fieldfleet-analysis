"""Command-line entry point."""

import argparse
import sys
from pathlib import Path

from .bag import BagError, load_bag
from .output import OUTPUT_NAMES, write_outputs


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="fieldfleet-analysis",
                                     description="Analyze a FieldFleet rosbag2 directory.")
    parser.add_argument("bag_dir", type=Path, help="directory containing rosbag2 metadata.yaml")
    parser.add_argument("--output", type=Path, required=True, help="directory for the analysis artifacts")
    args = parser.parse_args(argv)
    try:
        run = load_bag(args.bag_dir)
        analysis = write_outputs(run, args.output)
    except (BagError, OSError) as exc:
        parser.exit(1, f"{parser.prog}: error: {exc}\n")
    for warning in analysis.warnings:
        print(f"warning: {warning}", file=sys.stderr)
    print(f"Wrote {', '.join(OUTPUT_NAMES)} to {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
