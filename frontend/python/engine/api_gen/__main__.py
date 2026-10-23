"""python -m engine.api_gen [--check]: regenerates the Engine C API files,
or with --check fails naming each file that drifted from the schema."""

import argparse
import sys

from engine.api_gen import generate


def main() -> int:
    parser = argparse.ArgumentParser(prog="python -m engine.api_gen")
    parser.add_argument(
        "--check",
        action="store_true",
        help="fail if a generated file differs from the schema's output",
    )
    args = parser.parse_args()
    if args.check:
        stale = generate.drifted()
        for path in stale:
            print(f"{path.as_posix()} drifted from {generate.SCHEMA}")
        if stale:
            print("run `python -m engine.api_gen` and commit the result")
        return 1 if stale else 0
    for path in generate.write():
        print(f"wrote {path.as_posix()}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
