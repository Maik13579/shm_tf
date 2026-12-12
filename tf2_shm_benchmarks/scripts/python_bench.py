#!/usr/bin/env python3
# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof
# Measure Python lookup latency, process CPU, and point transformations.

"""Measure Python-facing transform operations with native or TF2 clients."""
import argparse
import concurrent.futures
import csv
import math
import os
import statistics
import sys
import threading
import time

import numpy as np


def measurement(
    writer, backend, workload, operation, count, points=1, threads=1, expected_exceptions=(),
    *, pace_hz=0, start_at=None, prepare=None
):
    def timed():
        begin = time.perf_counter_ns()
        success = True
        try:
            operation()
        except expected_exceptions:
            success = False
        return time.perf_counter_ns() - begin, success

    if prepare is not None:
        measure = timed

        def timed():
            prepare()
            return measure()

    if start_at is not None:
        remaining = start_at - time.monotonic()
        if remaining <= 0:
            raise RuntimeError('Python client was not ready before the measurement window')
        time.sleep(remaining)
    cpu = time.process_time()
    start = time.monotonic()
    if pace_hz:
        # Skip expired slots after a slow lookup instead of replaying them in a burst.
        schedule = start if start_at is None else start_at
        observations = []
        for i in range(count):
            slot = schedule + i / pace_hz
            remaining = slot - time.monotonic()
            if remaining > 0:
                time.sleep(remaining)
            if time.monotonic() < schedule + (i + 1) / pace_hz:
                observations.append(timed())
        time.sleep(max(0, schedule + count / pace_hz - time.monotonic()))
    elif threads == 1:
        observations = [timed() for _ in range(count)]
    else:
        def worker(n):
            return [timed() for _ in range(n)]
        with concurrent.futures.ThreadPoolExecutor(threads) as executor:
            sizes = [count // threads + (i < count % threads) for i in range(threads)]
            groups = executor.map(worker, sizes)
            observations = [value for group in groups for value in group]
    duration = time.monotonic() - start
    cpu = time.process_time() - cpu
    samples = sorted(latency for latency, _ in observations)
    failures = sum(not success for _, success in observations)
    if not samples:
        raise RuntimeError('No lookup ran during the measurement window')
    percentiles = np.percentile(samples, [95, 99, 99.9])
    writer.writerow([backend, workload, len(samples), points, threads,
                     statistics.mean(samples), statistics.median(samples), samples[0], samples[-1],
                     statistics.pstdev(samples), *percentiles[:2],
                     percentiles[2] if len(samples) >= 1000 else '',
                     (len(samples) - failures) * points / duration, cpu, failures])
    sys.stdout.flush()


def compare_messages(args, writer, root, source, target):
    """Measure equivalent single-transform responses across the three ROS-facing APIs."""
    from contextlib import ExitStack

    from rclpy.duration import Duration
    from rclpy.time import Time
    from tf2_ros import TransformException

    def stop_executor(executor, worker):
        executor.shutdown()
        worker.join()

    with ExitStack() as cleanup:
        if args.backend == 'shared':
            from tf2_shm.ros import Buffer
            buffer = cleanup.enter_context(
                Buffer(domain_id=args.domain_id, shm_namespace=args.namespace)
            )
        else:
            import rclpy
            from rclpy.executors import SingleThreadedExecutor
            from tf2_ros import Buffer, BufferClient, TransformListener

            rclpy.init(domain_id=args.domain_id)
            cleanup.callback(rclpy.shutdown)
            node = rclpy.create_node(f'tf2_shm_python_{args.backend}_{os.getpid()}')
            cleanup.callback(node.destroy_node)
            if args.backend == 'action':
                buffer = BufferClient(node, args.action_name, check_frequency=args.action_check_hz)
                cleanup.callback(buffer.destroy)
                if not buffer.action_client.wait_for_server(timeout_sec=5.0):
                    raise RuntimeError('TF2 BufferServer unavailable')
            else:
                buffer = Buffer(cache_time=Duration(seconds=args.reference_history))
                listener = TransformListener(buffer, node)
                cleanup.callback(listener.unregister)
            executor = SingleThreadedExecutor()
            executor.add_node(node)
            worker = threading.Thread(target=executor.spin)
            worker.start()
            cleanup.callback(stop_executor, executor, worker)

        latest_time = Time()
        timeout = Duration()

        def latest():
            return buffer.lookup_transform(root, source, latest_time, timeout)

        deadline = time.monotonic() + 5.0
        while True:
            try:
                latest()
                break
            except TransformException:
                if time.monotonic() >= deadline:
                    raise
                time.sleep(0.01)
        # Keep setup and initial DDS discovery out of the measured sections.
        time.sleep(0.4)

        if args.paced_seconds is not None:
            measurement(writer, args.backend, 'latest_paced', latest,
                        int(args.paced_seconds * args.lookup_hz),
                        expected_exceptions=(TransformException,), pace_hz=args.lookup_hz,
                        start_at=args.start_at)
            return

        def historical():
            stamp = Time(nanoseconds=time.time_ns() - 150_000_000)
            return buffer.lookup_transform(root, source, stamp, timeout)

        def two_time():
            now = time.time_ns()
            return buffer.lookup_transform_full(
                target, Time(nanoseconds=now - 100_000_000),
                source, Time(nanoseconds=now - 190_000_000), root, timeout
            )

        for workload, operation in [('latest_message', latest), ('historical_message', historical),
                                    ('advanced_message', two_time)]:
            # Exercise each code path once before timing.
            operation()
            measurement(writer, args.backend, workload, operation, args.samples,
                        expected_exceptions=(TransformException,))
        measurement(writer, args.backend, 'latest_message_threads', latest, args.samples,
                    threads=args.threads, expected_exceptions=(TransformException,))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--backend', choices=('native', 'standard', 'shared', 'action'), default='native')
    parser.add_argument('--lookup-only', action='store_true',
                        help='Compare TransformStamped lookups with standard, shared, or action.')
    parser.add_argument('--paced-seconds', type=float,
                        help='Measure only latest lookups at a fixed request rate.')
    parser.add_argument('--lookup-hz', type=int, default=50,
                        help='Target request rate for paced lookups.')
    parser.add_argument('--start-at', type=float,
                        help='Optional CLOCK_MONOTONIC start shared by benchmark clients.')
    parser.add_argument('--action-name', default='/tf_shm_bench_lookup')
    parser.add_argument('--action-check-hz', type=float, default=1000.0)
    parser.add_argument('--depth', type=int, default=8)
    parser.add_argument('--seconds-of-history', type=float, default=0.25)
    parser.add_argument('--reference-history', type=float, default=10.23)
    parser.add_argument('--samples', type=int, default=2048)
    parser.add_argument('--threads', type=int, default=4)
    parser.add_argument('--domain-id', type=int, default=int(os.environ.get('ROS_DOMAIN_ID', '0')))
    parser.add_argument('--namespace', default=os.environ.get('TF2_SHM_BENCH_NAMESPACE', 'default'))
    args = parser.parse_args()
    if args.samples < args.threads or args.threads < 1:
        parser.error('samples must be at least threads, and threads must be positive')
    if args.action_check_hz <= 0:
        parser.error('action check frequency must be positive')
    if args.lookup_only and args.backend == 'native':
        parser.error('Use shared, standard, or action for the message comparison')
    if args.paced_seconds is not None and (
        not args.lookup_only or not math.isfinite(args.paced_seconds) or
        args.lookup_hz < 1 or args.paced_seconds * args.lookup_hz < 1
    ):
        parser.error('Paced lookups require --lookup-only and a positive rate and duration')
    if args.start_at is not None and (
        args.paced_seconds is None or not math.isfinite(args.start_at)
    ):
        parser.error('--start-at requires paced lookups and a finite start time')
    root, source, target = 'bench_0', f'bench_{args.depth}', 'bench_1'
    writer = csv.writer(sys.stdout)
    writer.writerow(['backend', 'workload', 'samples', 'points', 'threads', 'mean_ns',
                     'median_ns', 'min_ns', 'max_ns', 'stddev_ns', 'p95_ns', 'p99_ns',
                     'p999_ns', 'operations_per_second', 'cpu_seconds', 'errors'])
    if args.lookup_only or args.backend in ('shared', 'action'):
        compare_messages(args, writer, root, source, target)
        return
    if args.backend == 'native':
        from tf2_shm import Buffer
        with Buffer(domain_id=args.domain_id, shm_namespace=args.namespace) as buffer:
            buffer.lookup_pose(root, source, 0, timeout=5.0)
            target_id, source_id = buffer.get_frame_id(root), buffer.get_frame_id(source)
            measurement(writer, 'native', 'latest', lambda: buffer.lookup_pose(root, source, 0),
                        args.samples)
            measurement(writer, 'native', 'latest_handles',
                        lambda: buffer.lookup_pose(target_id, source_id, 0), args.samples,
                        threads=args.threads)
            time.sleep(args.seconds_of_history + 0.2)
            now = time.time_ns() - 150_000_000
            for n in (1000, 10_000, 100_000):
                stamps = np.linspace(now - args.seconds_of_history * 1e9, now, n).astype(np.int64)
                points = np.ones((n, 3))
                target_time = now
                for order in ('sorted', 'unsorted'):
                    if order == 'unsorted':
                        np.random.default_rng(42).shuffle(stamps)
                    measurement(writer, 'native', f'batch_matrices_{order}',
                                lambda: buffer.lookup_matrices(root, source, stamps), 8, n)
                    measurement(writer, 'native', f'deskew_{order}',
                                lambda: buffer.transform_points_full(
                                    target, target_time, source, points, stamps, root), 8, n)
    else:
        import rclpy
        from rclpy.duration import Duration
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.time import Time
        from tf2_ros import Buffer, TransformListener
        rclpy.init(domain_id=args.domain_id)
        node = rclpy.create_node('tf2_shm_python_reference')
        buffer = Buffer(cache_time=Duration(seconds=args.reference_history), node=node)
        listener = TransformListener(buffer, node)
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        worker = threading.Thread(target=executor.spin)
        worker.start()
        listening = True
        try:
            deadline = time.monotonic() + 5.0
            while not buffer.can_transform(root, source, Time()):
                if time.monotonic() > deadline:
                    raise RuntimeError('No TF publisher discovered')
                time.sleep(0.01)
            measurement(writer, 'standard', 'latest',
                        lambda: buffer.lookup_transform(root, source, Time()), args.samples)
            measurement(writer, 'standard', 'latest_threads',
                        lambda: buffer.lookup_transform(root, source, Time()), args.samples,
                        threads=args.threads)
            time.sleep(args.seconds_of_history + 0.2)
            now = time.time_ns() - 150_000_000
            # The fixed deskew input must stay retained even if a slow
            # reference run lasts longer than the acquisition window.
            listener.unregister()
            listening = False
            for n in (1000, 10_000, 100_000):
                stamps = np.linspace(now - args.seconds_of_history * 1e9, now, n).astype(np.int64)
                target_time = Time(nanoseconds=now)

                def deskew():
                    for stamp in stamps:
                        transform = buffer.lookup_transform_full(
                            target, target_time, source, Time(nanoseconds=int(stamp)), root)
                        # Synthetic publisher supplies identity rotations.
                        translation = transform.transform.translation
                        point = (1.0 + translation.x, 1.0 + translation.y, 1.0 + translation.z)
                        if not all(map(math.isfinite, point)):
                            raise RuntimeError('nonfinite deskew result')

                measurement(writer, 'standard', 'deskew_individual', deskew, 3, n)
        finally:
            if listening:
                listener.unregister()
            executor.shutdown()
            worker.join()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
