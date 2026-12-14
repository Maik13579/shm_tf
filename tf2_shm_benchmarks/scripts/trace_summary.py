#!/usr/bin/env python3
# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof

"""Summarize latencies from a tf2_shm LTTng userspace trace."""

import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path
import re
import shutil
from statistics import median, quantiles
import subprocess


# The text renderers may print a bracketed timestamp or a named timestamp field.
STAMP = re.compile(r'^(?:\[|timestamp\s*=\s*)(\d+)\.(\d{9})(?:\]|,)')
EVENT = re.compile(r'\btf2_shm:(\w+)[:,]\s*(.*)$')
FIELD = re.compile(r'\b(\w+)\s*=\s*("(?:\\.|[^"\\])*"|-?\d+)')


def summarize(lines):
    counts = Counter()
    durations = defaultdict(list)
    receive = defaultdict(dict)
    wait = {}
    requested = {}
    ready = {}
    callback = {}

    def finish(pending, key, now, label):
        started = pending.pop(key, None)
        if started is not None and started <= now:
            durations[label].append(now - started)

    for line in lines:
        stamp = STAMP.match(line)
        match = EVENT.search(line)
        if stamp is None or match is None:
            continue
        seconds, fraction = stamp.groups()
        event, payload = match.groups()
        now = int(seconds) * 1_000_000_000 + int(fraction)
        fields = dict(FIELD.findall(payload))
        try:
            thread = fields['vpid'], fields['vtid']
        except KeyError as error:
            raise ValueError('Trace is missing vpid/vtid contexts. Add them with lttng add-context.') from error
        counts[event] += 1

        if event in ('tf_received', 'sample_published'):
            key = fields['stamp_ns'], fields['child']
            pending = receive[thread]
            if event == 'tf_received':
                # Multiple inputs with the same identity can precede one accepted write.
                pending[key] = None if key in pending else now
            else:
                metric = ('receive_to_topology_publish' if fields['topology_changed'] == '1' else
                          'receive_to_publish')
                finish(pending, key, now, metric)
        elif event == 'tf_message_end':
            # Rejected samples did not produce a matching write.
            receive.pop(thread, None)
        elif event == 'lookup_wait_begin':
            wait[thread] = now
        elif event == 'lookup_wait_end':
            finish(wait, thread, now, 'blocking_wait')
        elif event.startswith('async_'):
            request = fields['vpid'], fields['request_id']
            if event == 'async_request':
                requested[request] = now
            elif event == 'async_ready':
                finish(requested, request, now, 'async_request_to_ready')
                ready[request] = now
            elif event == 'async_callback_begin':
                finish(ready, request, now, 'async_ready_to_callback')
                callback[request] = now
            elif event == 'async_callback_end':
                finish(callback, request, now, 'async_callback_duration')
            elif event == 'async_cancelled':
                requested.pop(request, None)
                ready.pop(request, None)

    stats = {}
    for label, values in sorted(durations.items()):
        tail = quantiles(values, n=100, method='inclusive') if len(values) > 1 else values * 99
        stats[label] = {
            'count': len(values), 'p50_us': median(values) / 1000,
            'p95_us': tail[94] / 1000, 'p99_us': tail[98] / 1000,
        }
    return {'events': dict(sorted(counts.items())), 'latencies': stats}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trace', type=Path, help='Directory written by lttng create --output')
    parser.add_argument('--json', action='store_true', help='Print event counts and latency statistics as JSON')
    args = parser.parse_args()
    converter = shutil.which('babeltrace2') or shutil.which('babeltrace')
    if converter is None:
        parser.error('Install babeltrace2 or babeltrace to read the trace')
    command = [converter, '--clock-seconds', '--no-delta', '--names=context,payload', str(args.trace)]
    with subprocess.Popen(command, stdout=subprocess.PIPE, text=True) as process:
        try:
            report = summarize(process.stdout)
        except (ValueError, KeyError) as error:
            process.terminate()
            parser.error(f'Could not decode tf2_shm events ({error})')
        if process.wait():
            parser.error('Babeltrace could not read the trace')
    if not report['events']:
        parser.error('No tf2_shm events found')
    if args.json:
        print(json.dumps(report, indent=2))
    else:
        print(f'{sum(report["events"].values())} tf2_shm events')
        for event, count in report['events'].items():
            print(f'  {event:<26} {count:>8}')
        print(f'\n{"Interval":<30} {"Count":>8} {"p50 (µs)":>11} {"p95 (µs)":>11} {"p99 (µs)":>11}')
        for label, row in report['latencies'].items():
            print(f'{label:<30} {row["count"]:>8} {row["p50_us"]:>11.2f} '
                  f'{row["p95_us"]:>11.2f} {row["p99_us"]:>11.2f}')


if __name__ == '__main__':
    main()
