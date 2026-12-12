# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof

"""Check reader discovery across processes and listener generations."""

from argparse import ArgumentParser
from pathlib import Path
from types import SimpleNamespace
import os

import pytest

from tf2_shm_cli import readers
from tf2_shm_cli.arguments import add_arguments


def _file_mapping(path, permissions='r--s'):
    stat = path.stat()
    device = f'{os.major(stat.st_dev):02x}:{os.minor(stat.st_dev):02x}'
    return f'400000-401000 {permissions} 00000000 {device} {stat.st_ino} {path}\n'


def test_scan_counts_only_unique_read_only_mappings_of_the_active_instance(tmp_path, monkeypatch):
    shm_dir = tmp_path / 'shm'
    proc_dir = tmp_path / 'proc'
    shm_dir.mkdir()
    proc_dir.mkdir()
    namespace = 'tf2_custom_6_custom_42_robot'
    instance = f'{namespace}_000000000000001e'
    registry = shm_dir / f'{instance}_registry'
    ring = shm_dir / f'{instance}_frame_2'
    old_ring = shm_dir / f'{namespace}_000000000000001d_frame_2'
    other_ring = shm_dir / 'tf2_shm_42_other_000000000000001e_frame_2'
    discovery = shm_dir / f'{namespace}_discovery'
    for path in (registry, ring, old_ring, other_ring, discovery):
        path.touch()

    def add_process(pid, name, *mappings):
        process_dir = proc_dir / str(pid)
        process_dir.mkdir()
        (process_dir / 'comm').write_text(name + '\n')
        (process_dir / 'maps').write_text(''.join(mappings))
        return process_dir

    add_process(20, 'reader', _file_mapping(registry), _file_mapping(ring), _file_mapping(ring))
    add_process(9, 'idle', _file_mapping(registry))
    add_process(11, 'writer', _file_mapping(registry, 'rw-s'), _file_mapping(ring, 'rw-s'))
    add_process(12, 'unrelated', _file_mapping(old_ring), _file_mapping(other_ring))
    add_process(13, 'starting', _file_mapping(discovery))
    add_process(os.getpid(), 'this cli', _file_mapping(registry))
    denied = add_process(14, 'inaccessible', _file_mapping(registry)) / 'maps'
    gone = add_process(15, 'exited') / 'maps'
    gone.unlink()
    original_open = Path.open

    def open_maps(path, *args, **kwargs):
        if path == denied:
            raise PermissionError('cannot read maps')
        return original_open(path, *args, **kwargs)

    monkeypatch.setattr(Path, 'open', open_maps)
    found, skipped = readers.scan(f'/{namespace}_discovery', 30, proc_dir=proc_dir, shm_dir=shm_dir)
    assert found == [readers.Reader(9, 'idle', True, 0), readers.Reader(20, 'reader', True, 1)]
    assert skipped == 1


def test_info_readers_prints_a_table_and_reports_inaccessible_processes(capsys, monkeypatch):
    monkeypatch.setattr(readers, 'scan', lambda *_: ([readers.Reader(42, 'client', True, 2)], 3))
    parser = ArgumentParser()
    add_arguments(parser)
    args = parser.parse_args(['info', '--readers'])
    buffer = SimpleNamespace(
        buffer_info=lambda: SimpleNamespace(instance_id=7),
        discovery_name='/tf2_shm_0_default_discovery',
    )
    args.run(buffer, args)
    result = capsys.readouterr()
    assert [line.split() for line in result.out.splitlines()] == [
        ['instance_id', '0000000000000007'], ['visible_readers', '1'],
        ['PID', 'PROCESS', 'REGISTRY', 'RINGS'], ['42', 'client', 'yes', '2'],
    ]
    assert 'Could not inspect mappings for 3 local processes' in result.err

    invalid = parser.parse_args(['info', 'lidar', '--readers'])
    with pytest.raises(ValueError, match='expects no frame name'):
        invalid.run(buffer, invalid)


def test_info_readers_discards_the_scan_if_the_listener_restarts(monkeypatch, capsys):
    monkeypatch.setattr(readers, 'scan', lambda *_: ([], 0))
    instances = iter([7, 8])
    buffer = SimpleNamespace(
        buffer_info=lambda: SimpleNamespace(instance_id=next(instances)),
        discovery_name='/tf2_shm_0_default_discovery',
    )
    with pytest.raises(RuntimeError, match='listener restarted'):
        readers.show(buffer)
    assert not capsys.readouterr().out
