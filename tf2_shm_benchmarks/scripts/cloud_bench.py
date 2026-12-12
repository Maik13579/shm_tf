#!/usr/bin/env python3
# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof

"""Compare PointCloud2 transform latency and CPU use with stock TF2 and shared memory."""

import argparse
from array import array
from collections import defaultdict
from contextlib import ExitStack
import csv
import json
import os
from pathlib import Path
from statistics import median
import subprocess
import sys
from threading import Thread
import time

from ament_index_python.packages import get_package_prefix
import numpy as np

from python_bench import measurement
from run_system import stop


SOURCE = 'cloud_lidar'
TARGET = 'cloud_map'
SCENARIOS = ('static', 'dynamic', 'waiting')


def make_cloud(size):
    from sensor_msgs.msg import PointCloud2, PointField

    indices = np.arange(size)
    points = np.column_stack((indices % 97 / 8, indices % 59 / 16,
                              indices % 23 / 4, indices % 251)).astype(np.float32)
    cloud = PointCloud2(height=1, width=size, is_dense=True, point_step=16, row_step=16 * size)
    cloud.header.frame_id = SOURCE
    cloud.header.stamp.sec = 1
    cloud.fields = [PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                    for i, name in enumerate(('x', 'y', 'z', 'intensity'))]
    cloud.data = array('B', points.tobytes())
    return cloud, points


def verify(cloud, points, output, offset_x):
    if (output.header.frame_id != TARGET or output.header.stamp != cloud.header.stamp or
            output.width != cloud.width or output.height != cloud.height or
            output.fields != cloud.fields or output.point_step != cloud.point_step or
            output.row_step != cloud.row_step):
        raise RuntimeError('Unexpected PointCloud2 header or layout')
    actual = np.frombuffer(output.data, dtype=np.float32).reshape(-1, 4)
    # Both fixtures rotate 90 degrees about Z before translating the point.
    expected = np.column_stack((offset_x - points[:, 1], points[:, 0] - 2, points[:, 2] + 0.5))
    np.testing.assert_allclose(actual[:, :3], expected, atol=1e-5, rtol=0)
    np.testing.assert_array_equal(actual[:, 3], points[:, 3])


def remaps(namespace):
    return ['--ros-args', '-r', f'/tf:=/{namespace}/tf', '-r', f'/tf_static:=/{namespace}/tf_static']


def request_ns(scenario):
    if scenario == 'static':
        return 1_000_000_000
    return time.time_ns() + (5_000_000 if scenario == 'waiting' else -100_000_000)


def measure_python(backend, scenario, epoch, samples, sizes, namespace):
    from rclpy.duration import Duration
    from rclpy.time import Time
    from tf2_ros import TransformException
    import tf2_sensor_msgs  # noqa: F401  Registers the PointCloud2 conversion.

    with ExitStack() as cleanup:
        if backend == 'shared':
            from tf2_shm.ros import Buffer
            buffer = cleanup.enter_context(Buffer(shm_namespace=namespace))
        else:
            import rclpy
            from rclpy.executors import SingleThreadedExecutor
            from tf2_ros import Buffer, TransformListener

            rclpy.init(args=remaps(namespace))
            cleanup.callback(rclpy.shutdown)
            node = rclpy.create_node('tf2_shm_cloud_reference')
            cleanup.callback(node.destroy_node)
            buffer = Buffer()
            listener = TransformListener(buffer, node)
            cleanup.callback(listener.unregister)
            executor = SingleThreadedExecutor()
            executor.add_node(node)
            worker = Thread(target=executor.spin)
            worker.start()
            cleanup.callback(worker.join)
            cleanup.callback(executor.shutdown)

        timeout = Duration(seconds=0.5 if scenario == 'waiting' else 0)
        stamp = Time(nanoseconds=request_ns(scenario))

        def prepare_lookup():
            nonlocal stamp
            stamp = Time(nanoseconds=request_ns(scenario))

        def lookup():
            return buffer.lookup_transform(TARGET, SOURCE, stamp, timeout)

        ready = 'dynamic' if scenario == 'waiting' else scenario
        deadline = time.monotonic() + 5.0
        while True:
            try:
                buffer.lookup_transform(TARGET, SOURCE, Time(nanoseconds=request_ns(ready)))
                break
            except TransformException:
                if time.monotonic() >= deadline:
                    raise
                time.sleep(0.01)

        writer = csv.writer(sys.stdout)
        writer.writerow(['backend', 'workload', 'samples', 'points', 'threads', 'mean_ns',
                         'median_ns', 'min_ns', 'max_ns', 'stddev_ns', 'p95_ns', 'p99_ns',
                         'p999_ns', 'operations_per_second', 'cpu_seconds', 'errors'])
        measurement(writer, backend, 'lookup_only', lookup, samples,
                    prepare=None if scenario == 'static' else prepare_lookup)
        for size in sizes:
            cloud, points = make_cloud(size)

            def prepare_cloud():
                ns = request_ns(scenario)
                cloud.header.stamp.sec, cloud.header.stamp.nanosec = divmod(ns, 1_000_000_000)
                return ns

            def transform():
                return buffer.transform(cloud, TARGET, timeout=timeout)

            ns = prepare_cloud()
            if scenario == 'waiting' and buffer.can_transform(TARGET, SOURCE, Time(nanoseconds=ns)):
                raise RuntimeError('Cloud wait fixture did not request a future sample')
            expected_x = 1.0 if scenario == 'static' else 1 + (ns - epoch) / 4_000_000_000
            verify(cloud, points, transform(), expected_x)
            if scenario != 'waiting':
                for _ in range(10):
                    prepare_cloud()
                    transform()
            measurement(writer, backend, f'cloud_{size}', transform, samples,
                        prepare=None if scenario == 'static' else prepare_cloud)


def executable(package, name):
    return str(Path(get_package_prefix(package)) / 'lib' / package / name)


def compare(args, scenario):
    namespace = f'cloud_bench_{os.getpid()}_{time.monotonic_ns()}'
    epoch = str(time.time_ns())
    env = dict(os.environ, TF2_SHM_BENCH_NAMESPACE=namespace, TF2_SHM_CLOUD_EPOCH_NS=epoch)
    cpp = executable('tf2_shm_benchmarks', 'tf2_shm_cloud')
    listener = executable('tf2_shm_ros', 'tf2_shm_listener')
    publisher = [cpp, 'publish_dynamic', epoch]
    if scenario == 'static':
        publisher = [executable('tf2_ros', 'static_transform_publisher'), '--x', '1', '--y', '-2',
                     '--z', '0.5', '--yaw', '1.5707963267948966',
                     '--frame-id', TARGET, '--child-frame-id', SOURCE]
    samples = args.wait_samples if scenario == 'waiting' else args.samples
    sizes = [str(n) for n in args.points]
    workloads = {'lookup_only', *(f'cloud_{size}' for size in sizes)}
    runs = defaultdict(list)
    languages = ('cpp', 'python') if args.language == 'both' else (args.language,)

    with ExitStack() as cleanup:
        writer = subprocess.Popen([
            listener, '--ros-args', '-p', f'common.shm_namespace:={namespace}',
            '-p', f'common.tf_topic:=/{namespace}/tf', '-p', f'common.tf_static_topic:=/{namespace}/tf_static',
            '-p', 'diagnostics.enabled:=false',
        ], stdout=subprocess.DEVNULL)
        cleanup.callback(stop, writer)
        fixture = subprocess.Popen([*publisher, *remaps(namespace)], stdout=subprocess.DEVNULL)
        cleanup.callback(stop, fixture)
        for language in languages:
            for trial in range(args.trials):
                # Alternate backend order across trials to reduce effects from machine load.
                backends = ('standard', 'shared') if trial % 2 == 0 else ('shared', 'standard')
                for backend in backends:
                    if language == 'cpp':
                        command = [cpp, backend, scenario, epoch, str(samples), *sizes, *remaps(namespace)]
                    else:
                        command = [sys.executable, __file__, '--backend', backend,
                                   '--scenario', scenario, '--samples', str(samples), '--points', *sizes]
                    output = subprocess.check_output(command, text=True, env=env)
                    rows = list(csv.DictReader(output.splitlines()))
                    if len(rows) != len(workloads) or {row['workload'] for row in rows} != workloads:
                        raise RuntimeError(f'Incomplete benchmark measurements from {language} {backend}')
                    for row in rows:
                        if int(row['samples']) != samples or int(row['errors']):
                            raise RuntimeError(f'Failed operations for {language} {backend} {row["workload"]}')
                        runs[language, backend, row['workload']].append(row)
                    if writer.poll() is not None or fixture.poll() is not None:
                        raise RuntimeError('Benchmark listener or publisher exited early')

    for (language, backend, workload), rows in runs.items():
        def metric(name):
            return median(float(row[name]) for row in rows)

        size = int(workload.split('_')[1]) if workload.startswith('cloud_') else None
        rate = metric('operations_per_second')
        print(json.dumps({
            'language': language, 'backend': backend, 'scenario': scenario, 'points': size,
            'trials': len(rows), 'samples_per_trial': samples,
            'p50_us': metric('median_ns') / 1000, 'p95_us': metric('p95_ns') / 1000,
            'p99_us': metric('p99_ns') / 1000, 'operations_per_second': rate,
            'points_per_second': rate * size if size is not None else None,
            'cpu_us_per_operation': metric('cpu_seconds') * 1e6 / samples,
        }), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--points', nargs='+', type=int, default=(1, 1_000, 10_000, 100_000))
    parser.add_argument('--samples', type=int, default=1_000)
    parser.add_argument('--wait-samples', type=int, default=50, help='Samples per future-stamp case.')
    parser.add_argument('--trials', type=int, default=3)
    parser.add_argument('--language', choices=('cpp', 'python', 'both'), default='both')
    parser.add_argument('--scenario', nargs='+', choices=SCENARIOS, default=SCENARIOS)
    parser.add_argument('--backend', choices=('standard', 'shared'), help=argparse.SUPPRESS)
    args = parser.parse_args()
    if (not 1 <= args.samples <= 1_000_000 or not 1 <= args.wait_samples <= 1_000_000 or
            args.trials < 1 or len(set(args.scenario)) != len(args.scenario) or
            len(set(args.points)) != len(args.points) or
            any(not 1 <= size <= 1_000_000 for size in args.points)):
        parser.error('Use positive trial and sample counts and distinct cloud sizes from 1 to 1,000,000')
    if args.backend:
        measure_python(args.backend, args.scenario[0], int(os.environ['TF2_SHM_CLOUD_EPOCH_NS']),
                       args.samples, args.points, os.environ['TF2_SHM_BENCH_NAMESPACE'])
    else:
        for scenario in args.scenario:
            compare(args, scenario)


if __name__ == '__main__':
    main()
