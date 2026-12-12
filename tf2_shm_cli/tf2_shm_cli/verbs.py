# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0

from collections import defaultdict
import os
import sys
import time

from tf2_shm import Status, TransformError

from . import readers


def _frames(buffer):
    frames = buffer.frame_topology()
    if not frames:
        raise ValueError('The listener has no registered frames yet.')
    return dict(sorted(frames.items()))


def _tree_lines(frames, root):
    children = defaultdict(list)
    for frame, parent in frames.items():
        children[parent if parent in frames else None].append(frame)

    seen = set()

    def branch(start):
        pending = [(start, '', '', '')]
        while pending:
            frame, indent, connector, next_indent = pending.pop()
            if frame in seen:
                yield f'{indent}{connector}{frame} [cycle]'
                continue
            seen.add(frame)
            yield f'{indent}{connector}{frame}'
            for index, child in enumerate(reversed(children.get(frame, ()))):
                edge, padding = ('└── ', '    ') if index == 0 else ('├── ', '│   ')
                pending.append((child, next_indent, edge, next_indent + padding))

    if root is not None:
        yield from branch(root)
        return

    for frame in children[None]:
        yield from branch(frame)
    for frame in frames:
        if frame not in seen:
            # Every frame in an unvisited component has a parent in that component.
            # Follow those parents to start the traversal on the cycle itself.
            path = set()
            while frame not in path:
                path.add(frame)
                frame = frames[frame]
            yield from branch(frame)


def tree(buffer, args):
    frames = _frames(buffer)
    if args.frame is not None and args.frame not in frames:
        raise TransformError(Status.UNKNOWN_FRAME, f': {args.frame!r}')
    for line in _tree_lines(frames, args.frame):
        print(line)


def _graph_changes(previous, current):
    kinds = {None: 'no ring', True: 'static', False: 'dynamic'}
    for frame in sorted(previous.keys() - current.keys()):
        yield f'- {frame!r}'
    for frame, (parent, is_static) in sorted(current.items()):
        if frame not in previous:
            edge = repr(frame) if parent is None else f'{parent!r} -> {frame!r}'
            yield f'+ {edge} ({kinds[is_static]})'
            continue
        old_parent, old_static = previous[frame]
        if old_parent != parent:
            yield f'~ {frame!r} parent {old_parent!r} -> {parent!r}'
        if old_static != is_static:
            yield f'~ {frame!r} ring {kinds[old_static]} -> {kinds[is_static]}'


def watch_tree(buffer, args):
    """Report differences between successive registry snapshots."""
    version = None
    frames = {}
    try:
        while True:
            try:
                # Bound the sleep so a crash can be noticed even without a writer wakeup.
                changed = buffer.wait_for_graph_change(version, timeout=3.0)
                if changed is None:
                    continue
                current = buffer.frame_topology(include_types=True)
                if buffer.wait_for_graph_change() != changed:
                    continue
            except TransformError as error:
                if error.status == Status.BUSY:
                    continue
                if error.status not in (Status.STOPPED, Status.LISTENER_UNAVAILABLE):
                    raise
                if version is not None:
                    print(f'listener {version.instance_id:016x} offline', flush=True)
                    version, frames = None, {}
                continue
            if version is None or changed.instance_id != version.instance_id:
                print(f'listener {changed.instance_id:016x} online', flush=True)
                frames = {}
            for line in _graph_changes(frames, current):
                print(line, flush=True)
            version, frames = changed, current
    except KeyboardInterrupt:
        return


def list_frames(buffer, args):
    for frame in _frames(buffer):
        print(frame)


def _format_size(byte_count):
    for unit, scale in (('TiB', 1 << 40), ('GiB', 1 << 30), ('MiB', 1 << 20), ('KiB', 1 << 10)):
        if byte_count >= scale:
            return f'{byte_count / scale:.2f} {unit}'
    return f'{byte_count} B'


def _shm_space():
    fs = os.statvfs('/dev/shm')
    return fs.f_frsize * fs.f_blocks, fs.f_frsize * fs.f_bavail


def info(buffer, args):
    if args.readers:
        if args.frame is not None:
            raise ValueError('info --readers expects no frame name')
        return readers.show(buffer)

    if args.frame is None:
        summary = buffer.buffer_info()
        print(f'instance_id {summary.instance_id:016x}')
        print(f'registry_revision {summary.revision}')
        print(f'known_frames {summary.known_frames}')
        print(f'max_frames {summary.max_frames}')
        print(f'dynamic_frames {summary.dynamic_frames}')
        print(f'static_frames {summary.static_frames}')
        print(f'registry_size {_format_size(summary.registry_bytes)}')
        print(f'published_ring_size {_format_size(summary.published_ring_bytes)}')
        print(f'reserved_shm_size {_format_size(summary.reserved_shm_bytes)}')
        total, available = _shm_space()
        print(f'shm_filesystem_total {_format_size(total)}')
        print(f'shm_filesystem_available {_format_size(available)}')
        return
    history = buffer.frame_info(args.frame)
    print(f'frame {args.frame}')
    print(f'parent {history.parent or "(none)"}')
    buffer_type = {None: 'none', True: 'static', False: 'dynamic'}[history.is_static]
    print(f'buffer {buffer_type}')
    if history.capacity:
        print(f'capacity {history.capacity}')
    print(f'retained_samples {history.retained_samples}')
    if history.retained_samples:
        print(f'oldest_ns {history.oldest_ns}')
        print(f'newest_ns {history.newest_ns}')
        span_ns = history.newest_ns - history.oldest_ns
        if span_ns > 0:
            rate = (history.retained_samples - 1) * 1e9 / span_ns
            print(f'estimated_rate_hz {rate:g}')


def _vector_text(values):
    return ' '.join(str(float(value)) for value in values)


def _print_pose(args, pose):
    timestamp, translation, rotation = pose
    print(f'{args.source} -> {args.target}\n'
          f'timestamp_ns {timestamp}\n'
          f'translation_xyz {_vector_text(translation)}\n'
          f'quaternion_xyzw {_vector_text(rotation)}', flush=True)


def lookup(buffer, args):
    pose = buffer.lookup_pose(args.target, args.source, args.time_ns, args.timeout,
                              return_timestamp=True)
    _print_pose(args, pose)


def lookup_full(buffer, args):
    pose = buffer.lookup_pose_full(
        args.target, args.target_time_ns, args.source, args.source_time_ns,
        args.fixed, args.timeout, return_timestamp=True,
    )
    _print_pose(args, pose)


def watch(buffer, args):
    period = 1.0 / args.rate
    last_error = None
    try:
        while True:
            next_sample = time.monotonic() + period
            try:
                pose = buffer.lookup_pose(args.target, args.source, 0, return_timestamp=True)
            except TransformError as error:
                if error.status == Status.INVALID_ARGUMENT:
                    raise
                if str(error) != last_error:
                    last_error = str(error)
                    print(f'tf2_shm: {last_error}', file=sys.stderr, flush=True)
            else:
                last_error = None
                _print_pose(args, pose)
            while (delay := next_sample - time.monotonic()) > 0:
                time.sleep(min(delay, 60))
    except KeyboardInterrupt:
        return


def chain(buffer, args):
    for frame in buffer.frame_chain(args.target, args.source, args.time_ns):
        print(frame)
