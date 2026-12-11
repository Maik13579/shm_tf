# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0

from argparse import ArgumentParser
from contextlib import nullcontext
from types import SimpleNamespace

from tf2_shm_cli import reader, verbs
from tf2_shm_cli.arguments import add_arguments, complete_frame


def test_forest_and_subtree_include_parentless_frames():
    buffer = SimpleNamespace(frame_topology=lambda: {
        'robot/sensor': 'base', 'map': None, 'reserved': None,
        'base': 'map', 'camera': 'map',
    })
    frames = verbs._frames(buffer)
    assert list(frames) == ['base', 'camera', 'map', 'reserved', 'robot/sensor']
    assert list(verbs._tree_lines(frames, None)) == [
        'map', '├── base', '│   └── robot/sensor', '└── camera', 'reserved',
    ]
    assert list(verbs._tree_lines(frames, 'base')) == ['base', '└── robot/sensor']


def test_cycle_is_displayed_once_even_if_a_descendant_sorts_first():
    frames = {
        'a_leaf': 'b',
        'b': 'c',
        'c': 'b',
    }
    assert list(verbs._tree_lines(frames, None)) == [
        'b', '├── a_leaf', '└── c', '    └── b [cycle]',
    ]


def test_completion_uses_connection_options_and_frame_prefix(monkeypatch):
    def open_buffer(args):
        assert (args.domain_id, args.shm_namespace, args.shm_prefix) == (42, 'robot', 'custom')
        return nullcontext(SimpleNamespace(frame_topology=lambda: {'base': None, 'robot/lidar': None}))

    monkeypatch.setattr(reader, 'open_buffer', open_buffer)
    parser = ArgumentParser()
    add_arguments(parser)
    args = parser.parse_args([
        '--domain-id', '42', '--shm-namespace', 'robot', '--shm-prefix', 'custom', 'tree',
    ])
    assert complete_frame('robot/', args) == ['robot/lidar']
    assert complete_frame('map', args) == []


def test_info_selects_summary_or_one_frame(capsys, monkeypatch):
    summary = SimpleNamespace(instance_id=42, revision=2, known_frames=3, max_frames=16,
                              dynamic_frames=1, static_frames=1, registry_bytes=5504,
                              published_ring_bytes=1632, reserved_shm_bytes=2670592)
    filesystem = SimpleNamespace(f_frsize=4096, f_blocks=2097152, f_bavail=786432)
    monkeypatch.setattr(verbs.os, 'statvfs', lambda path: filesystem)

    def frame_info(name):
        assert name == 'robot/lidar'
        return SimpleNamespace(parent='base', capacity=1, is_static=True,
                               retained_samples=1, oldest_ns=30, newest_ns=30)

    buffer = SimpleNamespace(buffer_info=lambda: summary, frame_info=frame_info)
    parser = ArgumentParser()
    add_arguments(parser)
    args = parser.parse_args(['info'])
    args.run(buffer, args)
    stdout = capsys.readouterr().out
    assert 'instance_id 000000000000002a' in stdout
    assert 'known_frames 3' in stdout
    assert 'registry_size 5.38 KiB' in stdout
    assert 'published_ring_size 1.59 KiB' in stdout
    assert 'reserved_shm_size 2.55 MiB' in stdout
    assert 'shm_filesystem_total 8.00 GiB' in stdout
    assert 'shm_filesystem_available 3.00 GiB' in stdout

    args = parser.parse_args(['info', 'robot/lidar'])
    args.run(buffer, args)
    assert capsys.readouterr().out.splitlines() == [
        'frame robot/lidar', 'parent base', 'buffer static', 'capacity 1',
        'retained_samples 1', 'oldest_ns 30', 'newest_ns 30',
    ]


def test_chain_prints_one_frame_per_line_in_lookup_order(capsys):
    def frame_chain(target, source, timestamp_ns):
        assert (target, source, timestamp_ns) == ('map', 'lidar', 42)
        return ['lidar', 'base_link', 'map']

    parser = ArgumentParser()
    add_arguments(parser)
    args = parser.parse_args(['chain', 'map', 'lidar', '--time-ns', '42'])
    args.run(SimpleNamespace(frame_chain=frame_chain), args)
    assert capsys.readouterr().out == 'lidar\nbase_link\nmap\n'
