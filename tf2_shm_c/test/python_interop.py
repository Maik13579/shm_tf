# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof

"""Run the installed C client example while the Python writer runs separately."""

import os
from pathlib import Path
import signal
import subprocess
import sys
from time import monotonic_ns, sleep

from tf2_shm import DirectRingWriter, GraphWriter, InsertStatus


def publish_direct(namespace):
    options = dict(domain_id=0, shm_namespace=namespace)
    try:
        with GraphWriter(**options, direct_writers={"sensor": "map"}) as owner:
            with DirectRingWriter("map", "sensor", **options) as writer:
                status = writer.insert(1, (1.5, 0, 0), (0, 0, 0, 1))
                if status != InsertStatus.ACCEPTED:
                    raise RuntimeError(status)
                while True:
                    owner.heartbeat()
                    sleep(0.1)
    except KeyboardInterrupt:
        pass


def check_writer(reader, writer_command):
    namespace = f"c_interop_{os.getpid()}_{monotonic_ns()}"
    with subprocess.Popen([*writer_command, namespace]) as writer:
        try:
            output = subprocess.check_output([reader, namespace], text=True, timeout=5)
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


if __name__ == "__main__":
    if sys.argv[1] == "--direct":
        publish_direct(sys.argv[2])
    else:
        writer_path = Path(__file__).resolve().parents[1] / "examples" / "write_pose.py"
        check_writer(sys.argv[1], [sys.executable, str(writer_path)])
        check_writer(sys.argv[1], [sys.executable, str(Path(__file__).resolve()), "--direct"])
