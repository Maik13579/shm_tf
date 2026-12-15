# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof

from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path


_script = Path(__file__).resolve().parents[1] / 'scripts' / 'trace_summary.py'
_spec = spec_from_file_location('trace_summary', _script)
_module = module_from_spec(_spec)
_spec.loader.exec_module(_module)


def event(us, name, fields='', thread=1):
    return f'[1.{us * 1000:09d}] tf2_shm:{name}: {{ vpid = 1, vtid = {thread}, {fields} }}'


def test_pairs_all_batched_writes_and_counts_graph_and_direct_events():
    a = 'stamp_ns = 100, child = "a"'
    b = 'stamp_ns = 100, child = "b"'
    report = _module.summarize([
        event(1, 'tf_received', a),
        event(2, 'tf_received', b),
        event(3, 'tf_received', a, thread=2),
        event(5, 'sample_published', f'{a}, topology_changed = 1'),
        event(8, 'sample_published', f'{b}, topology_changed = 1'),
        event(9, 'graph_committed', 'revision = 2'),
        event(10, 'tf_message_end', 'transform_count = 2'),
        event(11, 'direct_sample_published', a, thread=2),
        event(12, 'sample_published', f'{a}, topology_changed = 0', thread=2),
    ])
    assert report['events']['graph_committed'] == 1
    assert report['events']['direct_sample_published'] == 1
    assert report['latencies']['receive_to_topology_publish']['count'] == 2
    assert report['latencies']['receive_to_topology_publish']['p50_us'] == 5
    assert report['latencies']['receive_to_publish']['count'] == 1
    assert report['latencies']['receive_to_publish']['p50_us'] == 9


def test_rejected_and_ambiguous_inputs_do_not_pair_with_later_writes():
    a = 'stamp_ns = 100, child = "a"'
    b = 'stamp_ns = 100, child = "b"'
    report = _module.summarize([
        event(1, 'tf_received', a),
        event(2, 'tf_received', a),
        event(3, 'tf_received', b),
        event(4, 'sample_published', f'{a}, topology_changed = 0'),
        event(5, 'tf_message_end', 'transform_count = 3'),
        event(6, 'sample_published', f'{b}, topology_changed = 0'),
        event(7, 'tf_received', a),
        event(9, 'sample_published', f'{a}, topology_changed = 0'),
    ])
    assert report['latencies']['receive_to_publish']['count'] == 1
    assert report['latencies']['receive_to_publish']['p50_us'] == 2


def test_queue_split_batches_across_processes_and_owner_restarts():
    def queue(us, name, data, instance=10):
        line = event(us, 'queue_' + name, f'instance = {instance}, queue_id = 1, {data}')
        return line.replace('vpid = 1', 'vpid = 2') if name in ('drain', 'result') else line

    report = _module.summarize([
        queue(1, 'submit', 'first = 0, count = 2, depth = 2'),
        queue(2, 'refused', 'reason = 1, count = 3, depth = 2'),
        queue(3, 'drain', 'first = 0, count = 1, depth = 2'),
        queue(4, 'result', 'seq = 0, status = 0'),
        queue(5, 'drain', 'first = 1, count = 1, depth = 1'),
        queue(6, 'result', 'seq = 1, status = -1'),
        queue(7, 'submit', 'first = 2, count = 1, depth = 1'),
        queue(8, 'result', 'seq = 2, status = 0', instance=11),
    ])
    assert report['queues']['10/1'] == {
        'peak_depth': 2, 'submitted': 3, 'refused_1': 3, 'drained': 2, 'accepted': 1, 'rejected_-1': 1,
    }
    assert report['latencies']['queue_submit_to_drain']['p50_us'] == 3
    assert report['latencies']['queue_drain_to_result']['count'] == 2
    assert report['latencies']['queue_submit_to_accept']['count'] == 1
    assert report['latencies']['queue_submit_to_accept']['p50_us'] == 3
