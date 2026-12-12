#!/usr/bin/env python3
# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof
# Orchestrate independent ROS benchmark processes and sample their resources.

"""Measure lookup throughput, CPU use and PSS across ROS benchmark processes."""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import platform
import signal
from statistics import median
import subprocess
import sys
import time

from ament_index_python.packages import get_package_prefix


MOBILE_PUBLISHERS = ('localization', 'odometry', 'joints', 'perception')


def proc_metrics(pid):
    base = Path('/proc') / str(pid)
    try:
        # The command name may contain spaces and parentheses.
        fields = (base / 'stat').read_text().rsplit(')', 1)[1].split()
        values = {
            'minor_faults': int(fields[7]), 'major_faults': int(fields[9]),
            'cpu_seconds': (int(fields[11]) + int(fields[12])) / os.sysconf('SC_CLK_TCK'),
        }
        for filename, names in (
            ('smaps_rollup', {'Pss': 'pss_kib'}),
            ('status', {'voluntary_ctxt_switches': 'voluntary_context_switches',
                        'nonvoluntary_ctxt_switches': 'involuntary_context_switches'}),
        ):
            for line in (base / filename).read_text().splitlines():
                key, _, value = line.partition(':')
                if key in names:
                    values[names[key]] = int(value.split()[0])
        return values
    except (OSError, ValueError, IndexError):
        return None


def environment(args):
    model = next((line.split(':', 1)[1].strip()
                  for line in Path('/proc/cpuinfo').read_text().splitlines()
                  if line.startswith('model name') or line.startswith('Hardware')), '')
    try:
        compiler = subprocess.check_output(['c++', '--version'], text=True).splitlines()[0]
    except (OSError, subprocess.SubprocessError):
        compiler = ''
    return {
        'cpu_model': model, 'architecture': platform.machine(), 'kernel': platform.release(),
        'ros_distro': os.environ.get('ROS_DISTRO'),
        'rmw': os.environ.get('RMW_IMPLEMENTATION', 'ROS installation default'),
        'compiler': compiler, 'compiler_flags': args.compiler_flags,
        'clock_ticks': os.sysconf('SC_CLK_TCK'), **vars(args),
    }


def network_bytes(interface):
    if not interface:
        return None
    stats = Path('/sys/class/net') / interface / 'statistics'
    return {direction: int((stats / f'{direction}_bytes').read_text())
            for direction in ('rx', 'tx')}


def stop(process):
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def run(args, backend, system, listener, directory, writer, lookup_hz, rate_sweep):
    settings = list(map(str, (args.depth, args.publish_hz, args.capacity)))
    mobile = args.workload == 'mobile'
    start_ns = 0
    namespace = f'benchmark_{os.getpid()}_{time.monotonic_ns()}'
    env = dict(os.environ, TF2_SHM_BENCH_NAMESPACE=namespace)
    env.setdefault('ROS_LOG_DIR', str(directory / 'ros_logs'))
    processes = {}
    files = []

    def start(role, command):
        log = (directory / f'{backend}_{role}.stderr').open('w')
        out = (directory / f'{backend}_{role}.csv').open('w')
        files.extend((log, out))
        processes[role] = subprocess.Popen(command, stdout=out, stderr=log, env=env)

    network_before = network_bytes(args.network_interface)
    try:
        if mobile:
            # Perception only starts publishing inside the common measurement window.
            start_ns = time.monotonic_ns() + 6_000_000_000
            for role in MOBILE_PUBLISHERS:
                start(f'publisher_{role}', [
                    system, 'mobile_publisher', *settings, role, str(start_ns), str(args.seconds),
                ])
        elif backend == 'native':
            start('publisher', [
                system, 'native_publisher', *settings, str(args.seconds + 8),
            ])
        else:
            start('publisher', [system, 'publisher', *settings])
        if backend == 'shared':
            capacity = args.capacity
            overrides = []
            if mobile:
                # Short-lived detections use small rings. Size persistent frames by rate.
                capacity = 8
                capacities = subprocess.check_output(
                    [system, 'mobile_capacities', *settings], text=True,
                ).splitlines()
                overrides = [item for value in capacities for item in ('-p', value)]
            start('listener', [
                listener, '--ros-args', '-p', f'common.shm_namespace:={namespace}',
                '-p', f'buffer.default_capacity:={capacity}',
                '-p', 'diagnostics.enabled:=false', *overrides,
            ])
        if backend == 'action':
            start('server', [system, 'server', *settings])
        if args.client_language == 'python':
            # Use a common monotonic window and the same retained history as the C++ clients.
            beginning = time.monotonic() + 6
            command = [
                sys.executable, str(Path(__file__).with_name('python_bench.py')),
                '--backend', backend, '--lookup-only', '--depth', str(args.depth),
                '--reference-history', str((args.capacity - 1) / args.publish_hz),
                '--paced-seconds', str(args.seconds), '--lookup-hz', str(lookup_hz),
                '--start-at', str(beginning),
            ]
        else:
            command = [
                system, 'shared' if backend == 'native' else backend, *settings,
                str(args.seconds), args.workload, str(lookup_hz), str(args.readers),
            ]
            if rate_sweep:
                # All clients share the same deadline window, excluding process and DDS startup.
                start_ns = start_ns or time.monotonic_ns() + 6_000_000_000
                beginning = start_ns / 1e9
        for i in range(args.readers):
            start(f'client_{i}', [*command, str(start_ns), str(i)] if start_ns else command)
        if args.client_language == 'cpp' and not rate_sweep:
            beginning = time.monotonic()
        while any(processes[f'client_{i}'].poll() is None for i in range(args.readers)):
            for role, process in processes.items():
                values = proc_metrics(process.pid)
                if values:
                    writer.writerow({
                        'backend': backend, 'role': role, 'pid': process.pid,
                        'elapsed_seconds': time.monotonic() - beginning, **values,
                    })
            time.sleep(0.1)
            if time.monotonic() - beginning > args.seconds + 20:
                raise TimeoutError(f'{backend} exceeded its startup and measurement budget')
        if any(processes[f'client_{i}'].returncode for i in range(args.readers)):
            raise RuntimeError(f'{backend} client failed, see its stderr in {directory}')
        if rate_sweep:
            for role, process in processes.items():
                if not role.startswith('client_') and process.poll() is not None:
                    raise RuntimeError(f'{backend} {role} stopped during measurement')
    finally:
        for process in reversed(list(processes.values())):
            stop(process)
        for file in files:
            file.close()
        if network_before is not None:
            network_after = network_bytes(args.network_interface)
            (directory / f'{backend}_network.json').write_text(json.dumps({
                'interface': args.network_interface,
                **{f'{key}_bytes': network_after[key] - value
                   for key, value in network_before.items()},
            }, indent=2))


def summarize_rate(directory, args, lookup_hz):
    """Combine client results and measure process CPU in the middle of the common window."""
    offered = args.readers * int(lookup_hz * args.seconds)
    counters = {}
    with (directory / 'resources.csv').open(newline='') as file:
        for row in csv.DictReader(file):
            elapsed = float(row['elapsed_seconds'])
            if 0.2 * args.seconds <= elapsed <= 0.8 * args.seconds:
                key = (row['backend'], row['role'])
                counters.setdefault(key, []).append(
                    (elapsed, float(row['cpu_seconds']), int(row['pss_kib'])),
                )
    for backend in args.backends:
        roles = [f'client_{i}' for i in range(args.readers)]
        attempted = failures = 0
        tail_latencies = []
        for role in roles:
            with (directory / f'{backend}_{role}.csv').open(newline='') as file:
                measurement = next(row for row in csv.DictReader(file)
                                   if row['workload'] == args.workload)
            attempted += int(measurement['samples'])
            failures += int(measurement['errors'])
            tail_latencies.append(float(measurement['p99_ns']))
        cpu = pss = 0.0
        if args.workload == 'mobile':
            roles.extend(f'publisher_{role}' for role in MOBILE_PUBLISHERS)
        else:
            roles.append('publisher')
        if backend in ('shared', 'action'):
            roles.append('listener' if backend == 'shared' else 'server')
        for role in roles:
            samples = counters.get((backend, role), ())
            if len(samples) < 2:
                raise RuntimeError(f'Insufficient CPU samples for {backend} {role}')
            (start, cpu_start, _), (end, cpu_end, _) = samples[0], samples[-1]
            cpu += (cpu_end - cpu_start) / (end - start)
            pss += median(sample[2] for sample in samples) / 1024
        if attempted > offered:
            raise RuntimeError(f'{backend} attempted more lookups than scheduled')
        yield {
            'backend': backend,
            'lookup_hz_per_client': lookup_hz,
            'offered_lookups_per_second': offered / args.seconds,
            'successful_lookups_per_second': (attempted - failures) / args.seconds,
            'worst_client_p99_ns': max(tail_latencies),
            'total_cpu_cores': cpu,
            'total_pss_mib': pss,
            'missed_slots': offered - attempted,
            'failed_lookups': failures,
        }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', default='benchmark-results/system')
    parser.add_argument('--backends', nargs='+', choices=('standard', 'shared', 'action', 'native'),
                        default=('standard', 'shared', 'action'))
    parser.add_argument('--depth', type=int, help='Chain depth (default 8, fixed for mobile).')
    parser.add_argument('--capacity', type=int, default=1024)
    parser.add_argument('--publish-hz', type=int, default=100)
    parser.add_argument('--lookup-hz', type=int, default=250)
    parser.add_argument('--lookup-rates', type=int, nargs='+', metavar='HZ',
                        help='Sweep the per-client request rate with paced C++ clients.')
    parser.add_argument('--readers', type=int, default=4)
    parser.add_argument('--seconds', type=float, default=5.0)
    parser.add_argument('--workload', choices=('latest', 'recent', 'historical', 'advanced', 'mobile'),
                        default='latest')
    parser.add_argument('--client-language', choices=('cpp', 'python'), default='cpp',
                        help='Use separate Python TransformStamped clients for latest lookups.')
    parser.add_argument('--network-interface', help='Optional interface-wide traffic counters')
    parser.add_argument('--compiler-flags', default='Release (CMake toolchain defaults)')
    args = parser.parse_args()
    mobile = args.workload == 'mobile'
    if mobile and (
        args.depth is not None or not 1 <= args.seconds <= 300 or args.publish_hz < 20 or
        not 64 <= args.capacity < 2**32 or args.capacity & (args.capacity - 1)
    ):
        parser.error('Mobile uses a fixed graph, a duration of 1–300 seconds, a publish rate '
                     'of at least 20 Hz and a power-of-two capacity of at least 64')
    if args.depth is None:
        args.depth = 5 if mobile else 8
    is_sweep = bool(args.lookup_rates) or mobile
    rates = args.lookup_rates or [args.lookup_hz]
    if is_sweep and (
        args.client_language != 'cpp' or 'native' in args.backends or args.readers < 1 or
        not math.isfinite(args.seconds) or args.seconds < 1 or
        len(set(rates)) != len(rates) or
        len(set(args.backends)) != len(args.backends) or
        any(rate < 1 or rate * args.seconds > 1_000_000 for rate in rates)
    ):
        parser.error('Rate sweeps require C++ ROS scenarios, at least one client and one second, '
                     'and distinct positive rates with at most one million slots per client')
    if args.client_language == 'python' and (
        args.workload != 'latest' or 'native' in args.backends or args.lookup_hz < 1 or
        not math.isfinite(args.seconds) or args.seconds * args.lookup_hz < 1
    ):
        parser.error('Python clients require latest lookups, ROS backends, and positive pacing')
    directory = Path(args.output).resolve()
    directory.mkdir(parents=True, exist_ok=True)
    (directory / 'environment.json').write_text(json.dumps(environment(args), indent=2))
    pkg = get_package_prefix('tf2_shm_benchmarks')
    system = f'{pkg}/lib/tf2_shm_benchmarks/tf2_shm_system'
    pkg = get_package_prefix('tf2_shm_ros')
    listener = f'{pkg}/lib/tf2_shm_ros/tf2_shm_listener'
    sweep = []
    for rate in rates:
        scenario = directory / f'{rate}_hz_per_client' if is_sweep else directory
        scenario.mkdir(exist_ok=True)
        with (scenario / 'resources.csv').open('w', newline='') as file:
            writer = csv.DictWriter(file, [
                'backend', 'role', 'pid', 'elapsed_seconds', 'pss_kib', 'cpu_seconds',
                'minor_faults', 'major_faults', 'voluntary_context_switches',
                'involuntary_context_switches',
            ])
            writer.writeheader()
            for backend in args.backends:
                run(args, backend, system, listener, scenario, writer, rate, is_sweep)
                file.flush()
        if is_sweep:
            for result in summarize_rate(scenario, args, rate):
                sweep.append(result)
                print(json.dumps(result), flush=True)
    if is_sweep:
        (directory / 'sweep.json').write_text(json.dumps(sweep, indent=2) + '\n')


if __name__ == '__main__':
    main()
