"""Upload a Pybricks program to the selected EV3 slot over Bluetooth Classic."""

import argparse
from pathlib import Path
import shutil
import subprocess
import sys

PROJECT_DIR = Path(__file__).resolve().parent
DEFAULT_HUB = "GA3BOR"
DEFAULT_PROGRAM = "tars_ir_control.py"


def run_pb(project_dir: Path, *args: str, check: bool = True) -> int:
    """Run a Pybricks CLI command from this project's uv environment."""
    result = subprocess.run(
        ["uv", "run", "--project", str(project_dir), "pb", *args],
        cwd=project_dir,
        check=False,
    )
    if check and result.returncode:
        raise RuntimeError(f"pb {' '.join(args)} failed (exit code {result.returncode}).")
    return result.returncode


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.ArgumentDefaultsHelpFormatter
    )
    parser.add_argument("--hub", default=DEFAULT_HUB, help="EV3 hub name")
    parser.add_argument(
        "--program",
        default=DEFAULT_PROGRAM,
        help="Python program to upload",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()

    if shutil.which("uv") is None:
        print("uv was not found. Install uv and run this script again.", file=sys.stderr)
        return 1

    program = Path(args.program)
    if not program.is_absolute():
        program = PROJECT_DIR / program
    program = program.resolve()
    if not program.is_file():
        print(f"Program not found: {program}", file=sys.stderr)
        return 1

    connect_attempted = False
    try:
        print(f"Connecting to {args.hub} over Bluetooth Classic (RFCOMM)...", flush=True)
        connect_attempted = True
        run_pb(PROJECT_DIR, "connect", "--hub", args.hub, "--transport", "rfcomm")

        print(f"Uploading {program.name} to the EV3's currently selected slot...", flush=True)
        run_pb(PROJECT_DIR, "download", "--hub", args.hub, str(program))
        print("Upload complete; the program was not started.")
        return 0
    except (OSError, RuntimeError) as exc:
        print(str(exc), file=sys.stderr)
        return 1
    finally:
        if connect_attempted:
            print(f"Disconnecting from {args.hub}...", flush=True)
            try:
                result = run_pb(PROJECT_DIR, "disconnect", "--hub", args.hub, check=False)
                if result:
                    print(f"Warning: disconnect returned exit code {result}.", file=sys.stderr)
            except OSError as exc:
                print(f"Warning: could not run the disconnect command: {exc}", file=sys.stderr)


if __name__ == "__main__":
    raise SystemExit(main())
