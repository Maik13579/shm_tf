# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof

"""Estimate dynamic ring capacities from one listener's retained history."""

from argparse import ArgumentTypeError
from decimal import Decimal, InvalidOperation
from fractions import Fraction
import json
from math import ceil
import os

from tf2_shm import Status, TransformError, ring_size_bytes

from .verbs import _format_size

_NS_PER_SECOND = 1_000_000_000
_MAX_CAPACITY = 1 << 31
_YAML_ESCAPES = {code: f'\\u{code:04x}' for code in (*range(0x7f, 0xa0), 0x2028, 0x2029)}


def history_duration(text):
    """Keep enough precision to round the required sample count upward at boundaries."""
    try:
        seconds = Decimal(text)
    except InvalidOperation as error:
        raise ArgumentTypeError('history duration must be in seconds') from error
    if not seconds.is_finite() or not Decimal('0.000000001') <= seconds <= 1 << 63:
        raise ArgumentTypeError('history duration is outside the supported range')
    return seconds


def _consistent_histories(buffer):
    """Retry if frames change or the listener restarts during the scan."""
    for _ in range(3):
        before = buffer.buffer_info()
        try:
            histories = {
                name: buffer.frame_info(name)
                for name, (_, is_static) in sorted(buffer.frame_topology(include_types=True).items())
                if is_static is False
            }
        except TransformError as error:
            if error.status not in (Status.UNKNOWN_FRAME, Status.BUSY):
                raise
            continue
        after = buffer.buffer_info()
        if (before.instance_id, before.revision) == (after.instance_id, after.revision):
            return histories
    raise RuntimeError('the frame registry changed during inspection. Wait for it to settle and retry')


def _yaml_key(name):
    # Keep YAML keys quoted, including ROS-valid names that look like numbers or booleans.
    # Escape characters that YAML treats as line breaks even inside quoted strings.
    return json.dumps(name, ensure_ascii=False).translate(_YAML_ESCAPES)


def run(buffer, args):
    """Write a listener parameter overlay to stdout."""
    histories = _consistent_histories(buffer)
    page_size = os.sysconf('SC_PAGE_SIZE')
    duration = Fraction(args.seconds)
    entries, skipped = [], []
    total_bytes = 0
    for name, history in histories.items():
        oldest, newest = history.oldest_ns, history.newest_ns
        key = _yaml_key(name)
        if history.retained_samples < 2 or oldest is None or newest is None or newest <= oldest:
            skipped.append(f'# {key} has fewer than two distinct retained timestamps')
            continue
        # N points span N-1 intervals. Round intervals up before adding the first sample.
        rate = Fraction((history.retained_samples - 1) * _NS_PER_SECOND, newest - oldest)
        needed = ceil(duration * rate) + 1
        capacity = 1 << (needed - 1).bit_length()
        if capacity > _MAX_CAPACITY:
            raise ValueError(f'{key} would need {needed} samples, above the maximum ring capacity')
        size = ring_size_bytes(capacity)
        reserved = ((size + page_size - 1) // page_size) * page_size
        total_bytes += reserved
        entries.append(
            f'        {key}: {capacity}  # {float(rate):.2f} Hz, '
            f'{needed} samples needed, {_format_size(reserved)} reserved'
        )

    if not entries:
        raise ValueError('no dynamic frame has two distinct retained timestamps. Let TF accumulate and retry')

    seconds = format(args.seconds.normalize(), 'f')
    print(
        f'# Target history: {seconds} s at the mean rate of the retained samples',
        f'# Recommended dynamic rings: {_format_size(total_bytes)} reserved in total',
        *skipped,
        '/**:\n  ros__parameters:\n    buffer:\n      capacities:',
        *entries,
        sep='\n',
    )
