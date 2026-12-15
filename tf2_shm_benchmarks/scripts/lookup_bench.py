#!/usr/bin/env python3
# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
"""Compare already-spinning ROS nodes using direct lookups or the lookup provider."""

import argparse
import csv
import json
import os
from pathlib import Path
import statistics
import subprocess
import sys
import time


def python_client(mode, name, workload, count, hz, start, node_name):
    from contextlib import ExitStack
    from threading import Thread

    import rclpy
    from rclpy.duration import Duration
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.time import Time

    with ExitStack() as cleanup:
        rclpy.init(args=[])
        cleanup.callback(rclpy.shutdown)
        node = rclpy.create_node(node_name)
        cleanup.callback(node.destroy_node)
        if mode == 'service':
            from tf2_shm_client import BufferClient
            buffer = cleanup.enter_context(BufferClient(node, name))
            if not buffer.wait_for_server(5):
                raise RuntimeError('Provider unavailable')
        elif mode == 'direct':
            from tf2_shm.ros import Buffer
            buffer = cleanup.enter_context(Buffer(shm_namespace=name))
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        worker = Thread(target=executor.spin)
        worker.start()
        cleanup.callback(worker.join)
        cleanup.callback(executor.shutdown)
        latest = Time()
        timeout = Duration(seconds=0.5)

        def lookup():
            if mode == 'empty':
                return
            if workload == 'latest':
                return buffer.lookup_transform('bench_0', 'bench_8', latest)
            now = node.get_clock().now().nanoseconds
            if workload == 'waiting':
                return buffer.lookup_transform(
                    'bench_0', 'bench_8', Time(nanoseconds=now + 5_000_000), timeout)
            return buffer.lookup_transform_full(
                'bench_1', Time(nanoseconds=now - 100_000_000),
                'bench_8', Time(nanoseconds=now - 150_000_000), 'bench_0')

        while True:
            try:
                lookup()
                break
            except Exception:
                if time.monotonic_ns() >= start:
                    raise
                time.sleep(0.02)
        if time.monotonic_ns() >= start:
            raise RuntimeError('Client started late')

        def sleep_until(slot):
            delay = start + slot * 10**9 // hz - time.monotonic_ns()
            if delay > 0:
                time.sleep(delay / 1e9)

        samples = []
        errors = 0
        sleep_until(0)
        cpu = time.process_time()
        for i in range(count):
            sleep_until(i)
            begin = time.monotonic_ns()
            if begin >= start + (i + 1) * 10**9 // hz:
                continue
            try:
                lookup()
            except Exception:
                errors += 1
            samples.append(time.monotonic_ns() - begin)
        sleep_until(count)
        cpu = time.process_time() - cpu
        samples.sort()
        writer = csv.writer(sys.stdout)
        writer.writerow(['samples', 'errors', 'cpu_seconds', 'median_ns', 'p95_ns', 'p99_ns'])
        writer.writerow([len(samples), errors, cpu, statistics.median(samples),
                         samples[round(0.95 * (len(samples) - 1))],
                         samples[round(0.99 * (len(samples) - 1))]])


def run(args, mode):
    from ament_index_python.packages import get_package_prefix
    from run_system import proc_metrics, stop

    def binary(package, executable):
        return str(Path(get_package_prefix(package)) / 'lib' / package / executable)

    name = f'lookup_{os.getpid()}_{time.monotonic_ns()}'
    children = {}
    memory = {}

    def spawn(role, command):
        children[role] = subprocess.Popen(command, stdout=subprocess.PIPE, text=True)
        memory[role] = []

    try:
        # Keep synthetic traffic separate from any robot sharing this ROS domain.
        spawn('publisher', [binary('tf2_shm_benchmarks', 'tf2_shm_system'), 'publisher',
                            '8', '100', '128', '--ros-args', '-r', f'/tf:=/{name}/tf',
                            '-r', f'/tf_static:=/{name}/tf_static'])
        common = ['--ros-args', '-p', f'common.shm_namespace:={name}']
        spawn('listener', [binary('tf2_shm_ros', 'tf2_shm_listener'), *common,
                           '-p', 'buffer.default_capacity:=128', '-p', 'diagnostics.enabled:=false',
                           '-p', f'common.tf_topic:=/{name}/tf',
                           '-p', f'common.tf_static_topic:=/{name}/tf_static'])
        if mode == 'service':
            spawn('provider', [binary('tf2_shm_ros', 'tf2_shm_lookup_provider'), *common,
                               '-r', f'__node:={name}'])
        start = time.monotonic_ns() + 6_000_000_000
        count = args.seconds * args.hz
        command = ([sys.executable, __file__, '--client', mode] if args.language == 'python'
                   else [binary('tf2_shm_benchmarks', 'lookup_' + mode)])
        for i in range(args.readers):
            stagger = i * 10**9 // (args.hz * args.readers)
            spawn(f'client_{i}', [*command, name, args.workload, str(count), str(args.hz),
                                  str(start + stagger), f'{name}_client_{i}'])
        snapshots = []
        while time.monotonic_ns() < start + args.seconds * 1e9:
            elapsed = (time.monotonic_ns() - start) / 1e9
            if 0.1 * args.seconds <= elapsed <= 0.9 * args.seconds:
                cpu = {}
                for role, child in children.items():
                    metrics = proc_metrics(child.pid)
                    if not metrics:
                        raise RuntimeError(f'Cannot sample {role}')
                    memory[role].append(metrics['pss_kib'] / 1024)
                    cpu[role] = metrics['cpu_seconds']
                snapshots.append((elapsed, cpu))
            time.sleep(0.1)
        rows = []
        for role, child in children.items():
            if role.startswith('client_'):
                output, _ = child.communicate(timeout=10)
                if child.returncode:
                    raise RuntimeError(f'{role} failed')
                rows.append(next(csv.DictReader(output.splitlines())))
            elif child.poll() is not None:
                raise RuntimeError(f'{role} exited')
        first, last = snapshots[0], snapshots[-1]
        pss = {role: statistics.median(values) for role, values in memory.items()}
        cores = {role: (last[1][role] - first[1][role]) / (last[0] - first[0])
                 for role in children}
        clients = [role for role in children if role.startswith('client_')]
        summary = dict(mode=mode, language=args.language, readers=args.readers,
                       client_pss_mib=statistics.mean(pss[r] for r in clients),
                       client_cpu_pct=100 * statistics.mean(
                           float(row['cpu_seconds']) for row in rows) / args.seconds,
                       provider_pss_mib=pss.get('provider', 0),
                       provider_cpu_pct=100 * cores.get('provider', 0),
                       total_pss_mib=sum(pss.values()), total_cpu_pct=100 * sum(cores.values()))
        if mode != 'empty':
            summary.update(missed=count * args.readers - sum(int(r['samples']) for r in rows),
                           errors=sum(int(r['errors']) for r in rows))
            for metric in ('median', 'p95', 'p99'):
                summary[metric + '_us'] = max(float(r[metric + '_ns']) for r in rows) / 1000
        print(json.dumps({key: round(v, 3) if isinstance(v, float) else v
                          for key, v in summary.items()}), flush=True)
    finally:
        for child in reversed(list(children.values())):
            stop(child)


if __name__ == '__main__':
    if sys.argv[1:2] == ['--client']:
        mode, name, workload, count, hz, start, node_name = sys.argv[2:]
        python_client(mode, name, workload, int(count), int(hz), int(start), node_name)
    else:
        parser = argparse.ArgumentParser(description=__doc__)
        parser.add_argument('--language', choices=['cpp', 'python'], default='cpp')
        parser.add_argument('--readers', type=int, default=1)
        parser.add_argument('--seconds', type=int, default=10)
        parser.add_argument('--hz', type=int, default=50)
        parser.add_argument('--workload', choices=['latest', 'full', 'waiting'], default='latest')
        args = parser.parse_args()
        if min(args.seconds, args.hz, args.readers) < 1 or args.seconds * args.hz > 1_000_000:
            parser.error('Use positive settings with at most a million samples per client')
        for mode in ('empty', 'direct', 'service'):
            run(args, mode)
