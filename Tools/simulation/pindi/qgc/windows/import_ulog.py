"""Prepare the original MATLAB data tables from a folder of SIH ULogs."""

from pathlib import Path
import subprocess
import sys


def main(source, output):
    converter = Path(__file__).with_name("prepare_pindi_matlab.py")
    common = [sys.executable, "-B", str(converter), "--tables-only", "--exp1", str(source),
              "--exp2", str(source), "--trace-run", str(source / "exp2-traces"), "--output", str(output)]
    for part in ("exp1-corrected", "tracking", "rms"):
        subprocess.run([*common, "--part", part], check=True)


if __name__ == "__main__":
    main(*(Path(argument) for argument in sys.argv[1:]))
