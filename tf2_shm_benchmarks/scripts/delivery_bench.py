#!/usr/bin/env python3
# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
"""Compare end-to-end ROS TF and native relay delivery on the same machine."""

import argparse
from contextlib import ExitStack, contextmanager
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

from ament_index_python.packages import get_package_prefix


@contextmanager
def running(command):
    process = subprocess.Popen(command, stdout=sys.stderr, start_new_session=True)
    try:
        yield process
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
        try:
            status = process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
            raise
        if status:
            raise RuntimeError(f'{command[0]} exited with {status}')


def measure(mode, hosts, hz, seconds):
    prefix = f'delivery_{os.getpid()}_{time.monotonic_ns()}'
    listener = Path(get_package_prefix('tf2_shm_ros')) / 'lib/tf2_shm_ros/tf2_shm_listener'
    worker = Path(get_package_prefix('tf2_shm_benchmarks')) / 'lib/tf2_shm_benchmarks/delivery'
    peers = {}
    with tempfile.TemporaryDirectory() as directory, ExitStack() as stack:
        processes = []
        for i in range(hosts):
            name = f'{prefix}_{i}'
            peers[f'h{i}'] = {'address': f'127.0.0.{i + 1}', 'shm_namespace': name}
            command = [
                listener, '--ros-args', '-r', f'__node:={name}',
                '-p', f'common.shm_namespace:={name}',
                '-p', f'common.tf_topic:=/{prefix}/tf',
                '-p', f'common.tf_static_topic:=/{prefix}/tf_static',
                '-p', 'registry.max_frames:=8', '-p', 'buffer.default_capacity:=4096',
                '-p', 'diagnostics.enabled:=false',
            ]
            # Keep the source direct in both runs. Only relay imports need a reservation.
            if i == 0 or mode == 'relay':
                command += ['-p', 'buffer.direct_writers.base:=odom']
            processes.append(stack.enter_context(running(command)))

        if mode == 'relay':
            peers['h0']['frames'] = {'base': 'odom'}
            path = Path(directory) / 'robot.yaml'
            path.write_text(json.dumps({'port': 40000 + os.getpid() % 20000, 'hosts': peers}))
            for host in peers:
                processes.append(stack.enter_context(running([
                    'tf2_shm_relay', '--config', path, '--host', host,
                ])))

        # The worker samples the process CPU clocks during the publishing window.
        result = subprocess.run(
            [worker, mode, prefix, str(hosts), str(hz), str(seconds),
             *(str(process.pid) for process in processes)],
            text=True, stdout=subprocess.PIPE, timeout=seconds + 25)
        print(result.stdout, end='', flush=True)
        result.check_returncode()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--hosts', type=int, choices=(2, 3, 4), default=2)
    parser.add_argument('--hz', type=int, default=100)
    parser.add_argument('--seconds', type=int, default=5)
    parser.add_argument('--first', choices=('dds', 'relay'), default='dds')
    args = parser.parse_args()
    if not 1 <= args.hz <= 10000 or not 1 <= args.seconds <= 120:
        parser.error('Expected 1–10000 Hz and 1–120 seconds')
    print('mode,hosts,hz,seconds,host,sent,received,missed,late,p50_us,p95_us,p99_us,max_us,'
          'send_p50_us,send_p99_us,listener_cpu_pct,relay_cpu_pct,worker_cpu_pct,total_cpu_pct',
          flush=True)
    for mode in (args.first, 'relay' if args.first == 'dds' else 'dds'):
        measure(mode, args.hosts, args.hz, args.seconds)


if __name__ == '__main__':
    main()
