# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof

"""Run the installed C client example while the Python writer runs separately."""

import os
from pathlib import Path
import signal
import subprocess
import sys
from time import monotonic_ns


if __name__ == "__main__":
    namespace = f"c_interop_{os.getpid()}_{monotonic_ns()}"
    writer_path = Path(__file__).resolve().parents[1] / "examples" / "write_pose.py"
    with subprocess.Popen([sys.executable, str(writer_path), namespace]) as writer:
        try:
            output = subprocess.check_output([sys.argv[1], namespace], text=True, timeout=5)
            if [float(value) for value in output.split()] != [1.5, 0.0, 0.0]:
                raise RuntimeError(f"Unexpected C reader output: {output}")
        finally:
            if writer.poll() is None:
                writer.send_signal(signal.SIGINT)
                try:
                    writer.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    writer.kill()
                    writer.wait()
                    raise
        if writer.returncode != 0:
            raise RuntimeError(f"Python writer exited with status {writer.returncode}")
