#!/usr/bin/env python3
# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof

"""Measure Python TF futures released by delayed transform publications."""

import argparse
import json
import math
from pathlib import Path
import resource
import threading
import time

from geometry_msgs.msg import TransformStamped
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer as StandardBuffer
from tf2_ros import TransformListener
from tf2_shm.ros import Buffer as SharedBuffer


def thread_count():
    return next(int(line.split()[1]) for line in Path('/proc/self/status').read_text().splitlines()
                if line.startswith('Threads:'))


def message(links, stamp):
    transforms = []
    for link in range(links):
        transform = TransformStamped()
        transform.header.stamp = Time(nanoseconds=stamp).to_msg()
        transform.header.frame_id = 'map'
        transform.child_frame_id = f'bench_{link}'
        transform.transform.translation.x = float(link)
        transform.transform.rotation.w = 1.0
        transforms.append(transform)
    return TFMessage(transforms=transforms)


class Wave:
    def __init__(self, count):
        self.condition = threading.Condition()
        self.remaining = count
        self.errors = 0
        self.latencies = []
        self.sent = None

    def complete(self, future, stamp, link):
        arrived = time.monotonic_ns()
        try:
            result = future.result()
            valid = (Time.from_msg(result.header.stamp).nanoseconds == stamp
                     and math.isclose(result.transform.translation.x, link, abs_tol=1e-12))
        except Exception:
            valid = False
        with self.condition:
            if valid and self.sent is not None:
                self.latencies.append(arrived - self.sent)
            else:
                self.errors += 1
            self.remaining -= 1
            self.condition.notify()


def measure(args, buffer, publisher):
    step = 1_000_000
    initial = message(args.links, step)
    startup = time.monotonic() + 5.0
    while True:
        publisher.publish(initial)
        if buffer.can_transform('map', f'bench_{args.links - 1}', Time(nanoseconds=step)):
            break
        if time.monotonic() >= startup:
            raise RuntimeError('TF subscriber did not attach')
        time.sleep(0.01)

    idle_threads = peak_threads = thread_count()
    start = time.monotonic()
    cpu_start = time.process_time()
    errors = 0
    samples = []
    for wave in range(args.waves):
        batch = Wave(args.requests)
        base = step * (wave + 1)
        for request in range(args.requests):
            stamp = base + request + 1
            link = request % args.links
            future = buffer.wait_for_transform_async('map', f'bench_{link}', Time(nanoseconds=stamp))
            future.add_done_callback(lambda future, stamp=stamp, link=link, batch=batch:
                                     batch.complete(future, stamp, link))
        time.sleep(args.delay_ms / 1000)
        peak_threads = max(peak_threads, thread_count())
        update = message(args.links, base + step)
        with batch.condition:
            batch.sent = time.monotonic_ns()
        publisher.publish(update)
        with batch.condition:
            if not batch.condition.wait_for(lambda: batch.remaining == 0, timeout=3.0):
                raise RuntimeError('async callbacks did not finish')
            samples.extend(batch.latencies)
            errors += batch.errors
    cpu = time.process_time() - cpu_start
    elapsed = time.monotonic() - start
    if errors:
        raise RuntimeError(f'{errors} invalid transform callbacks')
    print(json.dumps({
        'mode': args.mode, 'requests': args.requests, 'links': args.links,
        'samples': len(samples), 'cpu_seconds': cpu, 'elapsed_seconds': elapsed,
        'operations_per_second': len(samples) / elapsed,
        'median_us': np.median(samples) / 1000, 'p99_us': np.percentile(samples, 99) / 1000,
        'idle_threads': idle_threads, 'waiting_threads': peak_threads,
        'peak_rss_kib': resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
    }))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('standard', 'shared'))
    parser.add_argument('namespace')
    parser.add_argument('requests', type=int)
    parser.add_argument('links', type=int)
    parser.add_argument('waves', type=int)
    parser.add_argument('delay_ms', type=int)
    args = parser.parse_args()
    if not (1 <= args.links <= args.requests <= 128 and 1 <= args.waves <= 10000
            and 0 <= args.delay_ms <= 1000):
        parser.error('invalid request count, links, waves, or delay')

    topic = f'/{args.namespace}/tf'
    rclpy.init(args=[])
    node = rclpy.create_node('tf2_shm_async_bench', cli_args=['--ros-args', '-r', f'/tf:={topic}'])
    executor = SingleThreadedExecutor()
    publisher = node.create_publisher(TFMessage, topic, 100)
    listener = None
    if args.mode == 'standard':
        buffer = StandardBuffer()
        listener = TransformListener(buffer, node)
    else:
        buffer = SharedBuffer(node=node, shm_namespace=args.namespace)
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin)
    spin.start()
    try:
        measure(args, buffer, publisher)
    finally:
        executor.shutdown()
        spin.join()
        if listener is not None:
            listener.unregister()
        else:
            buffer.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
