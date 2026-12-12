# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof

"""Identify local processes with read-only mappings of a listener instance."""

from dataclasses import dataclass
import os
from pathlib import Path
import sys


@dataclass(frozen=True)
class Reader:
    pid: int
    process: str
    registry: bool
    rings: int


def _object_id(path):
    stat = path.stat()
    return f'{os.major(stat.st_dev):02x}:{os.minor(stat.st_dev):02x}', str(stat.st_ino)


def _mapping_ids(process_dir, objects):
    mapped = set()
    with (process_dir / 'maps').open(encoding='ascii', errors='replace') as mappings:
        for line in mappings:
            fields = line.split(maxsplit=5)
            if len(fields) >= 5 and fields[1] == 'r--s':
                key = (fields[3], fields[4])
                if key in objects:
                    mapped.add(key)
    return mapped


def scan(discovery_name, instance_id, *, proc_dir=Path('/proc'), shm_dir=Path('/dev/shm')):
    """Return matching processes and the number whose mappings could not be inspected."""
    namespace = discovery_name.lstrip('/').removesuffix('_discovery')
    instance = f'{namespace}_{instance_id:016x}'
    registry = _object_id(shm_dir / f'{instance}_registry')
    objects = {registry}
    for ring in shm_dir.glob(f'{instance}_frame_*'):
        try:
            objects.add(_object_id(ring))
        except FileNotFoundError:
            # A ring can disappear while the listener tears down or updates the registry.
            continue

    readers = []
    skipped = 0
    own_pid = str(os.getpid())
    for process_dir in proc_dir.iterdir():
        if not process_dir.name.isascii() or not process_dir.name.isdecimal():
            continue
        if process_dir.name == own_pid:
            continue
        try:
            mapped = _mapping_ids(process_dir, objects)
        except (FileNotFoundError, ProcessLookupError):
            continue
        except OSError:
            skipped += 1
            continue
        if mapped:
            try:
                name = (process_dir / 'comm').read_text(encoding='utf-8', errors='replace')
            except OSError:
                name = '?'
            name = ''.join(char if char.isprintable() else '?' for char in name.rstrip('\n'))
            has_registry = registry in mapped
            readers.append(Reader(int(process_dir.name), name, has_registry,
                                  len(mapped) - int(has_registry)))
    return sorted(readers, key=lambda reader: reader.pid), skipped


def show(buffer):
    instance_id = buffer.buffer_info().instance_id
    readers, skipped = scan(buffer.discovery_name, instance_id)
    if buffer.buffer_info().instance_id != instance_id:
        raise RuntimeError('the listener restarted during the scan. Run the command again')

    print(f'instance_id {instance_id:016x}')
    print(f'visible_readers {len(readers)}')
    if readers:
        print(f'{"PID":>7}  {"PROCESS":<18}  {"REGISTRY":<8}  RINGS')
        for reader in readers:
            registry = 'yes' if reader.registry else 'no'
            print(f'{reader.pid:>7}  {reader.process:<18}  {registry:<8}  {reader.rings:>5}')
    if skipped:
        print(f'Could not inspect mappings for {skipped} local processes.', file=sys.stderr)
