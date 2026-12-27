"""Fetch/verify the official ST IMU driver outside tracked source."""
import argparse
import hashlib
import json
from pathlib import Path
from urllib.request import urlopen

ROOT = Path(__file__).resolve().parents[2]


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--verify-only", action="store_true")
    args = cli.parse_args()
    lock = json.loads((ROOT / "firmware/imu.upstream.lock.json").read_text())
    dest = ROOT / ".venv/embedded/upstream/lsm6dsox-pid"
    for name, expected in lock["files"].items():
        path = dest / name
        if not path.exists() and not args.verify_only:
            url = f"https://raw.githubusercontent.com/STMicroelectronics/lsm6dsox-pid/{lock['commit']}/{name}"
            data = urlopen(url, timeout=30).read()
            if hashlib.sha256(data).hexdigest() != expected:
                raise SystemExit(f"IMU upstream SHA mismatch: {name}")
            dest.mkdir(parents=True, exist_ok=True)
            path.write_bytes(data)
        if not path.exists() or hashlib.sha256(path.read_bytes()).hexdigest() != expected:
            raise SystemExit(f"IMU driver absent/changed: {path}")
    print(f"Official LSM6DSOX driver verified: {lock['commit']}")


if __name__ == "__main__":
    main()
