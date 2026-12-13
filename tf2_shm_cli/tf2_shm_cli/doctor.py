# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof

"""Explain local discovery, shared-memory usage and transform lookup failures."""

import os

from tf2_shm import RegistryAbiMismatch, Status, TransformError, futex_waitv_supported

from .verbs import _format_size, _shm_space


def _check_space():
    try:
        total, available = _shm_space()
    except OSError as error:
        print(f'WARN  Could not measure /dev/shm space ({error.strerror})')
        return
    level = 'OK  ' if available and available * 20 > total else 'WARN'
    print(f'{level}  /dev/shm has {_format_size(available)} free of {_format_size(total)}')


def _check_listener(buffer):
    try:
        summary = buffer.buffer_info()
    except RegistryAbiMismatch as error:
        print(f'FAIL  {error}')
        print('      Use matching tf2_shm versions for the listener, clients, and direct writers.')
        return False
    except TransformError as error:
        print(f'FAIL  {error}')
        path = f'/dev/shm{buffer.discovery_name}'
        try:
            os.stat(path)
        except FileNotFoundError:
            print(f'      Discovery object is missing at {path}')
            print('      Check the listener settings and whether it shares this /dev/shm mount.')
        except OSError as path_error:
            print(f'      Could not inspect {path} ({path_error.strerror})')
        else:
            print(f'      Discovery object exists at {path}')
            if error.status == Status.MAPPING_ERROR:
                print('      Check shared-memory permissions and the listener registry.')
            elif error.status == Status.LISTENER_UNAVAILABLE:
                print('      The listener may be starting, stopped, or its lease may have expired.')
        return False

    print(f'OK    Listener active, registry readable (instance {summary.instance_id:016x})')
    if summary.known_frames == 0:
        print('WARN  No frames registered yet')
    elif summary.known_frames == summary.max_frames:
        print(f'WARN  Registry is full ({summary.known_frames}/{summary.max_frames} frames)')
    else:
        print(f'OK    Registry contains {summary.known_frames}/{summary.max_frames} frames')
    return True


def _check_lookup(buffer, args):
    stamp = args.time_ns or 0
    pair = f'{args.target} <- {args.source}'
    query = f'{pair} at {stamp} ns' if stamp else f'{pair} at latest common time'
    try:
        details = buffer.inspect_lookup(args.target, args.source, stamp)
    except TransformError as error:
        print(f'FAIL  {query} ({error})')
        return 1
    if details.status == Status.OK:
        print(f'OK    {pair} is available at {details.timestamp_ns} ns')
        return 0

    print(f'FAIL  {query} ({TransformError(details.status)})')
    if details.unknown_target:
        print(f'      Unknown target frame {args.target!r}')
    if details.unknown_source:
        print(f'      Unknown source frame {args.source!r}')
    if details.child:
        print(f'      Ring for {details.child!r} (current parent {details.current_parent!r})')
    if details.oldest_ns is not None:
        print(f'      Retained history spans {details.oldest_ns} to {details.newest_ns} ns')
        if details.status == Status.PAST:
            difference = details.oldest_ns - details.requested_ns
            side = 'older than the oldest'
        else:
            difference = details.requested_ns - details.newest_ns
            side = 'newer than the newest'
        if not stamp:
            print(f'      Latest common timestamp evaluated at {details.requested_ns} ns')
        gap = f'{difference / 1e6:g} ms' if difference >= 1_000_000 else f'{difference} ns'
        print(f'      Requested time is {gap} {side} sample')
    return 1


def run(buffer, args):
    """Return 1 if the registry or requested transform is unavailable."""
    if (args.target is None) != (args.source is None):
        raise ValueError('doctor expects both TARGET and SOURCE, or neither')
    if args.target is None and args.time_ns is not None:
        raise ValueError('doctor --time-ns requires TARGET and SOURCE')

    domain = args.domain_id
    if domain is None:
        domain = int(os.environ.get('ROS_DOMAIN_ID') or '0')
    print(f'      Domain {domain}, namespace {args.shm_namespace!r}, prefix {args.shm_prefix!r}')
    active = _check_listener(buffer)
    _check_space()
    if futex_waitv_supported():
        print('OK    futex_waitv available. Shared async waiting is supported.')
    else:
        print('WARN  futex_waitv unavailable. Async requests use individual waits.')
    if not active:
        return 1
    if args.target is None:
        return 0
    return _check_lookup(buffer, args)
