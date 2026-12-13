# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0

from argparse import ArgumentParser
from contextlib import nullcontext
from types import SimpleNamespace

import pytest
from tf2_shm import LookupInspection, RegistryAbiMismatch, Status, TransformError

from tf2_shm_cli import doctor, reader, verbs
from tf2_shm_cli.arguments import add_arguments, complete_frame
from tf2_shm_cli.command import Tf2ShmCommand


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


def test_watch_prints_pose_updates_with_a_rate_cap_and_handles_ctrl_c(capsys, monkeypatch):
    sleeps = []
    monkeypatch.setattr(verbs, 'time', SimpleNamespace(sleep=sleeps.append))
    def watch_pose(target, source):
        assert (target, source) == ('map', 'lidar')
        yield 10, [1, 0, 0], [0, 0, 0, 1]
        yield 11, [2, 0, 0], [0, 0, 0, 1]
        raise KeyboardInterrupt

    parser = ArgumentParser()
    add_arguments(parser)
    args = parser.parse_args(['watch', 'map', 'lidar', '--rate', '5'])
    args.run(SimpleNamespace(watch_pose=watch_pose), args)
    assert capsys.readouterr().out.splitlines() == [
        'lidar -> map', 'timestamp_ns 10', 'translation_xyz 1.0 0.0 0.0',
        'quaternion_xyzw 0.0 0.0 0.0 1.0',
        'lidar -> map', 'timestamp_ns 11', 'translation_xyz 2.0 0.0 0.0',
        'quaternion_xyzw 0.0 0.0 0.0 1.0',
    ]
    assert sleeps == [0.2, 0.2]


def test_chain_prints_one_frame_per_line_in_lookup_order(capsys):
    def frame_chain(target, source, timestamp_ns):
        assert (target, source, timestamp_ns) == ('map', 'lidar', 42)
        return ['lidar', 'base_link', 'map']

    parser = ArgumentParser()
    add_arguments(parser)
    args = parser.parse_args(['chain', 'map', 'lidar', '--time-ns', '42'])
    args.run(SimpleNamespace(frame_chain=frame_chain), args)
    assert capsys.readouterr().out == 'lidar\nbase_link\nmap\n'


@pytest.fixture
def run_doctor(monkeypatch):
    parser = ArgumentParser()
    command = Tf2ShmCommand()
    command.add_arguments(parser, 'ros2 tf2_shm')

    def run(buffer, *arguments):
        monkeypatch.setattr(reader, 'open_buffer', lambda args: nullcontext(buffer))
        return command.main(parser=parser, args=parser.parse_args(arguments))

    return run


def test_doctor_reports_missing_discovery_path(run_doctor, capsys, monkeypatch):
    def unavailable():
        raise TransformError(Status.LISTENER_UNAVAILABLE)

    monkeypatch.setenv('ROS_DOMAIN_ID', '007')
    path = '/tf2_custom_6_custom_7_missing_doctor_discovery'
    buffer = SimpleNamespace(buffer_info=unavailable, discovery_name=path)
    assert run_doctor(buffer, '--shm-prefix', 'custom', '--shm-namespace', 'missing_doctor',
                      'doctor') == 1
    output = capsys.readouterr().out
    assert "Domain 7, namespace 'missing_doctor', prefix 'custom'" in output
    assert f'Discovery object is missing at /dev/shm{path}' in output


def test_doctor_reports_both_versions_on_registry_abi_mismatch(run_doctor, capsys):
    def incompatible():
        raise RegistryAbiMismatch(1, 2)

    assert run_doctor(SimpleNamespace(buffer_info=incompatible), 'doctor') == 1
    output = capsys.readouterr().out
    assert 'registry ABI mismatch (listener uses ABI 1, client expects ABI 2)' in output
    assert 'Use matching tf2_shm versions for the listener, clients, and direct writers.' in output


def test_doctor_warns_on_capacity_and_space_without_failing(run_doctor, capsys, monkeypatch):
    summary = SimpleNamespace(instance_id=42, known_frames=16, max_frames=16)
    filesystem = SimpleNamespace(f_frsize=4096, f_blocks=100, f_bavail=5)
    monkeypatch.setattr(verbs.os, 'statvfs', lambda path: filesystem)
    assert run_doctor(SimpleNamespace(buffer_info=lambda: summary), 'doctor') == 0
    output = capsys.readouterr().out
    assert 'WARN  Registry is full (16/16 frames)' in output
    assert 'WARN  /dev/shm has 20.00 KiB free of 400.00 KiB' in output


@pytest.mark.parametrize(('supported', 'message'), [
    (True, 'OK    futex_waitv available. Shared async waiting is supported.'),
    (False, 'WARN  futex_waitv unavailable. Async requests use individual waits.'),
])
def test_doctor_reports_futex_support_without_failing(
    run_doctor, capsys, monkeypatch, supported, message,
):
    summary = SimpleNamespace(instance_id=42, known_frames=3, max_frames=16)
    monkeypatch.setattr(doctor, 'futex_waitv_supported', lambda: supported)
    assert run_doctor(SimpleNamespace(buffer_info=lambda: summary), 'doctor') == 0
    assert message in capsys.readouterr().out


@pytest.mark.parametrize(('details', 'line', 'exit_code'), [
    (LookupInspection(Status.OK, 12_400_000_000, False, False, '', '', 0, None, None),
     'OK    map <- base is available', 0),
    (LookupInspection(Status.UNKNOWN_FRAME, 0, False, True, '', '', 0, None, None),
     "Unknown source frame 'base'", 1),
    (LookupInspection(Status.DISCONNECTED, 0, False, False, '', '', 0, None, None),
     'disconnected frames', 1),
    (LookupInspection(Status.PAST, 0, False, False, 'base', 'odom',
                      12_400_000_000, 12_450_000_000, 13_020_000_000),
     'Requested time is 50 ms older than the oldest sample', 1),
])
def test_doctor_reports_lookup_result(run_doctor, capsys, details, line, exit_code):
    summary = SimpleNamespace(instance_id=42, known_frames=3, max_frames=16)

    def inspect(target, source, timestamp):
        assert (target, source, timestamp) == ('map', 'base', 12_400_000_000)
        return details

    buffer = SimpleNamespace(buffer_info=lambda: summary, inspect_lookup=inspect)
    assert run_doctor(buffer, 'doctor', 'map', 'base', '--time-ns', '12400000000') == exit_code
    assert line in capsys.readouterr().out


@pytest.mark.parametrize('arguments', [('map',), ('--time-ns', '0')])
def test_doctor_rejects_incomplete_lookups(run_doctor, capsys, arguments):
    assert run_doctor(None, 'doctor', *arguments) == 1
    assert 'TARGET and SOURCE' in capsys.readouterr().err
