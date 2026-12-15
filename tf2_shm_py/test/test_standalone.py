# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof

"""Test the installed Python writer and reader in independent processes."""

from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from select import select
import subprocess
import sys
import time
import unittest

from tf2_shm import (
    Buffer, DirectRingWriter, EnqueueStatus, GraphWriter, InsertStatus,
    TransformUpdate, TransformWriter, TransformWriterOptions,
)

IDENTITY = (0, 0, 0, 1)


def publish(namespace):
    assert 'rclpy' not in sys.modules
    with GraphWriter(domain_id=0, shm_namespace=namespace) as writer:
        assert writer.insert('map', 'sensor', 10, (1, 0, 0), IDENTITY).status == InsertStatus.ACCEPTED
        print('ready', flush=True)
        assert sys.stdin.readline().strip() == 'advance'
        assert writer.insert('map', 'sensor', 20, (2, 0, 0), IDENTITY).status == InsertStatus.ACCEPTED
        assert sys.stdin.readline().strip() == 'stop'


def publish_direct(namespace):
    with DirectRingWriter('map', 'odom', domain_id=0, shm_namespace=namespace) as writer:
        assert writer.insert(10, (1, 0, 0), IDENTITY) == InsertStatus.ACCEPTED


class StandaloneTest(unittest.TestCase):
    def test_batch_inserts_static_and_dynamic_transforms_in_one_revision(self):
        opts = {'domain_id': 0, 'shm_namespace': f'python_batch_{time.monotonic_ns()}'}
        with GraphWriter(**opts) as writer, Buffer(**opts) as reader:
            initial = reader.wait_for_graph_change()
            inserted = writer.insert_batch([
                TransformUpdate('map', 'mount', 1, (1, 0, 0), IDENTITY, is_static=True),
                TransformUpdate('', 'broken', 10, (2, 0, 0), IDENTITY),
                TransformUpdate('mount', 'sensor', 10, (3, 0, 0), IDENTITY),
            ])
            expected = [InsertStatus.ACCEPTED, InsertStatus.INVALID, InsertStatus.ACCEPTED]
            self.assertEqual([item.result.status for item in inserted], expected)
            self.assertTrue(all(item.error is None for item in inserted))
            self.assertEqual(reader.wait_for_graph_change(initial).revision, initial.revision + 2)
            self.assertTrue(reader.can_transform('map', 'sensor', 10))

    def test_waits_for_an_independent_python_writer(self):
        namespace = f'python_writer_{time.monotonic_ns()}'
        command = [sys.executable, str(Path(__file__).resolve()), '--writer', namespace]
        with subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                              text=True) as writer, Buffer(domain_id=0, shm_namespace=namespace) as reader:
            try:
                self.assertTrue(select([writer.stdout], [], [], 5)[0])
                self.assertEqual(writer.stdout.readline().strip(), 'ready')
                self.assertTrue(reader.can_transform('map', 'sensor', 10))
                with ThreadPoolExecutor(max_workers=1) as pool:
                    waiting = pool.submit(reader.can_transform, 'map', 'sensor', 20, 2.0)
                    self.assertFalse(waiting.done())
                    writer.stdin.write('advance\n')
                    writer.stdin.flush()
                    self.assertTrue(waiting.result(timeout=3))
                self.assertEqual(reader.frame_info('sensor').newest_ns, 20)
                self.assertEqual(writer.communicate('stop\n', timeout=2)[0], '')
                self.assertEqual(writer.returncode, 0)
            finally:
                if writer.poll() is None:
                    writer.kill()
                    writer.wait(timeout=2)

    def test_preserves_native_insertion_and_close_semantics(self):
        namespace = f'python_writer_reset_{time.monotonic_ns()}'
        with GraphWriter(domain_id=0, shm_namespace=namespace, capacities={'lidar': 8},
                         preallocate_configured=True) as writer:
            with self.assertRaises(RuntimeError):
                GraphWriter(domain_id=0, shm_namespace=namespace)
            writer.heartbeat()
            first = writer.insert('map', 'lidar', 10, (1, 0, 0), IDENTITY)
            self.assertEqual(first.status, InsertStatus.ACCEPTED)
            self.assertTrue(first.topology_changed)
            older = writer.insert('map', 'lidar', 9, (1, 0, 0), IDENTITY)
            self.assertEqual(older.status, InsertStatus.OLDER)
            self.assertEqual(older.previous_timestamp_ns, 10)
            mount = writer.insert('map', 'mount', 1, (0, 0, 0), IDENTITY, is_static=True)
            self.assertEqual(mount.status, InsertStatus.ACCEPTED)
            with Buffer(domain_id=0, shm_namespace=namespace) as reader:
                self.assertTrue(reader.can_transform('map', 'lidar', 10))
                writer.reset()
                self.assertFalse(reader.can_transform('map', 'lidar', 10))
                self.assertTrue(reader.can_transform('map', 'mount', 10))
        writer.close()
        with self.assertRaisesRegex(RuntimeError, 'closed'):
            writer.heartbeat()
        with GraphWriter(domain_id=0, shm_namespace=namespace):
            pass

    def test_transform_writer_queue(self):
        opts = {'domain_id': 0, 'shm_namespace': f'python_queue_{time.monotonic_ns()}'}
        config = TransformWriterOptions(['tag_'], queue_capacity=8, ring_capacity=4, max_children=1)
        with GraphWriter(**opts, transform_writers={'camera': config}) as owner:
            with TransformWriter('camera', **opts) as camera, Buffer(**opts) as reader:
                self.assertEqual(camera.try_enqueue('front', 'tag_1', 1, (0, 0, 0), IDENTITY),
                                 EnqueueStatus.QUEUED)
                updates = [TransformUpdate('rear', 'tag_1', 2, (0, 0, 0), IDENTITY)]
                self.assertEqual(camera.try_enqueue_batch(updates), EnqueueStatus.QUEUED)
                self.assertTrue(reader.can_transform('rear', 'tag_1', 2, timeout=1.0))
                self.assertTrue(reader.can_transform('front', 'tag_1', 1))
                self.assertEqual(owner.queue_stats()[0].accepted, 2)
            with self.assertRaisesRegex(RuntimeError, 'closed'):
                camera.try_enqueue_batch([])

    def test_static_and_dynamic_queue(self):
        opts = {'domain_id': 0, 'shm_namespace': f'python_mixed_{time.monotonic_ns()}'}
        config = TransformWriterOptions(['camera/'])
        with GraphWriter(**opts, transform_writers={'camera': config}) as owner:
            with TransformWriter('camera', **opts) as camera:
                self.assertEqual(camera.try_enqueue_static(
                    'base', 'camera/mount', (0, 0, 1), IDENTITY), EnqueueStatus.QUEUED)
                updates = [
                    TransformUpdate('camera/mount', 'camera/optical', 0,
                                    (0, 1, 0), IDENTITY, is_static=True),
                    TransformUpdate('camera/optical', 'camera/tag', 100, (1, 0, 0), IDENTITY),
                ]
                self.assertEqual(camera.try_enqueue_batch(updates), EnqueueStatus.QUEUED)
            with Buffer(**opts) as reader:
                self.assertTrue(reader.can_transform('base', 'camera/tag', 100, timeout=1.0))
                owner.reset()
                self.assertTrue(reader.can_transform('base', 'camera/optical', 12345))
                self.assertFalse(reader.can_transform('base', 'camera/tag', 100))

    def test_direct_writer_claim_and_history(self):
        opts = {'domain_id': 0, 'shm_namespace': f'python_direct_{time.monotonic_ns()}'}
        with GraphWriter(**opts, direct_writers={'odom': 'map'}) as owner, Buffer(**opts) as reader:
            self.assertFalse(reader.can_transform('map', 'odom', 10))
            self.assertEqual(owner.insert('map', 'odom', 10, (99, 0, 0), IDENTITY).status,
                             InsertStatus.DELEGATED)
            with self.assertRaises(ValueError):
                DirectRingWriter('other', 'odom', **opts)
            command = [sys.executable, str(Path(__file__).resolve()), '--direct',
                       opts['shm_namespace']]
            subprocess.run(command, timeout=5, check=True)
            self.assertTrue(reader.can_transform('map', 'odom', 10))
            self.assertEqual(reader.frame_info('odom').newest_ns, 10)
            with DirectRingWriter('map', 'odom', **opts) as direct:
                self.assertEqual(direct.insert(10, (1, 0, 0), IDENTITY), InsertStatus.DUPLICATE)
                self.assertEqual(direct.insert(20, (2, 0, 0), IDENTITY), InsertStatus.ACCEPTED)
                self.assertTrue(reader.can_transform('map', 'odom', 15))
                self.assertEqual(reader.frame_info('odom').newest_ns, 20)


if __name__ == '__main__':
    if len(sys.argv) == 3 and sys.argv[1] == '--writer':
        publish(sys.argv[2])
    elif len(sys.argv) == 3 and sys.argv[1] == '--direct':
        publish_direct(sys.argv[2])
    else:
        unittest.main()
