"""Reserved example 3. Run only after implementing W3/W4 modules."""

import argparse
from pathlib import Path

from si3d.cli import main

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path(__file__).resolve().parents[1] / "configs/geometry.yaml")
    args = parser.parse_args()
    raise SystemExit(main(["run", "--config", str(args.config)]))
