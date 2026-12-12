# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0

from argparse import ArgumentTypeError
import math
from threading import TIMEOUT_MAX

from . import capacities, doctor, reader, verbs

_MIN_TIME_NS = -(1 << 63)
_MAX_TIME_NS = (1 << 63) - 1


def _domain_id(value):
    domain_id = int(value)
    if not 0 <= domain_id < (1 << 64):
        raise ArgumentTypeError('domain ID must be an unsigned 64-bit integer')
    return domain_id


def _timestamp_ns(value):
    timestamp = int(value)
    if not _MIN_TIME_NS <= timestamp <= _MAX_TIME_NS:
        raise ArgumentTypeError('timestamp must fit in a signed 64-bit integer')
    return timestamp


def _timeout(value):
    seconds = float(value)
    if not 0 <= seconds < (1 << 63) / 1e9:
        raise ArgumentTypeError('timeout must be a nonnegative duration in seconds')
    return seconds


def _rate(value):
    rate = float(value)
    if not math.isfinite(rate) or rate < 1 / TIMEOUT_MAX:
        raise ArgumentTypeError('rate must be a finite positive frequency in Hz')
    return rate


def complete_frame(prefix, parsed_args, **kwargs):
    try:
        with reader.open_buffer(parsed_args) as buffer:
            return sorted(frame for frame in buffer.frame_topology() if frame.startswith(prefix))
    except (OSError, RuntimeError, ValueError):
        return []


def _add_frame(parser, name, help_text, **kwargs):
    argument = parser.add_argument(name, metavar=name.upper(), help=help_text, **kwargs)
    argument.completer = complete_frame


def _add_frame_pair(parser, **kwargs):
    _add_frame(parser, 'target', 'Frame to transform into', **kwargs)
    _add_frame(parser, 'source', 'Frame to transform from', **kwargs)


def _add_time(parser, option, label, default=0):
    parser.add_argument(
        option, type=_timestamp_ns, default=default, metavar='NS',
        help=f'{label} in integer nanoseconds (0 means latest)',
    )


def _add_timeout(parser):
    parser.add_argument(
        '--timeout', type=_timeout, default=0.0, metavar='SEC',
        help='Maximum time to wait in seconds (default 0)',
    )


def add_arguments(parser):
    parser.add_argument('--domain-id', type=_domain_id, help='Override ROS_DOMAIN_ID')
    parser.add_argument('--shm-namespace', default='default', help='Shared-memory namespace')
    parser.add_argument('--shm-prefix', default='tf2_shm', help='Shared-memory name prefix')
    commands = parser.add_subparsers(title='Commands', metavar='COMMAND')

    tree = commands.add_parser('tree', help='Print the current frame tree')
    _add_frame(tree, 'frame', 'Root of the subtree to print', nargs='?')
    tree.set_defaults(run=verbs.tree)

    watch_tree = commands.add_parser('watch-tree', help='Print frame changes as they happen')
    watch_tree.set_defaults(run=verbs.watch_tree)

    listing = commands.add_parser('list', help='List all registered frames')
    listing.set_defaults(run=verbs.list_frames)

    lookup = commands.add_parser('lookup', help='Look up a transform at one time')
    _add_frame_pair(lookup)
    _add_time(lookup, '--time-ns', 'Lookup time')
    _add_timeout(lookup)
    lookup.set_defaults(run=verbs.lookup)

    full = commands.add_parser('lookup-full', help='Look up a transform between two times')
    _add_frame_pair(full)
    _add_frame(full, 'fixed', 'Reference frame treated as fixed between the two times')
    _add_time(full, '--target-time-ns', 'Target time')
    _add_time(full, '--source-time-ns', 'Source time')
    _add_timeout(full)
    full.set_defaults(run=verbs.lookup_full)

    info = commands.add_parser('info', help='Show buffer or per-frame information')
    _add_frame(info, 'frame', 'Frame to inspect (omit for a buffer summary)', nargs='?')
    info.add_argument('--readers', action='store_true',
                      help='List visible processes with read-only mappings of this listener')
    info.set_defaults(run=verbs.info)

    recommend = commands.add_parser(
        'recommend-capacities', help='Generate listener YAML for a target TF history duration',
    )
    recommend.add_argument(
        'seconds', metavar='SECONDS', type=capacities.history_duration,
        help='Desired time span between the oldest and newest retained transforms',
    )
    recommend.set_defaults(run=capacities.run)

    health = commands.add_parser('doctor', help='Check listener health and an optional lookup')
    _add_frame_pair(health, nargs='?')
    _add_time(health, '--time-ns', 'Lookup time', default=None)
    health.set_defaults(run=doctor.run)

    watch = commands.add_parser('watch', help='Print the latest transform when it changes')
    _add_frame_pair(watch)
    watch.add_argument('--rate', type=_rate, default=1.0, metavar='HZ',
                       help='Maximum print rate in Hz (default 1)')
    watch.set_defaults(run=verbs.watch)

    chain = commands.add_parser('chain', help='Print the transform path from source to target')
    _add_frame_pair(chain)
    _add_time(chain, '--time-ns', 'Lookup time')
    chain.set_defaults(run=verbs.chain)
