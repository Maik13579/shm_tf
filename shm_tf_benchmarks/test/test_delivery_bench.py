# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
"""Check both paths with real listeners, without setting latency thresholds."""

import csv
from pathlib import Path
import subprocess
import sys


def test_delivery_benchmark():
    script = Path(__file__).resolve().parents[1] / 'scripts' / 'delivery_bench.py'
    result = subprocess.run(
        [sys.executable, script, '--first', 'relay', '--hosts', '2', '--seconds', '1', '--hz', '50'],
        check=True, text=True, stdout=subprocess.PIPE)
    rows = list(csv.DictReader(result.stdout.splitlines()))
    assert [(row['mode'], row['host']) for row in rows] == [
        ('relay', '0'), ('relay', '1'), ('dds', '0'), ('dds', '1')]
    for row in rows:
        assert row['sent'] == row['received'] == '50'
        assert row['missed'] == '0'
        assert 0 <= float(row['p50_us']) <= float(row['p99_us']) <= float(row['max_us'])
        assert 0 <= float(row['send_p50_us']) <= float(row['send_p99_us'])
        assert float(row['total_cpu_pct']) >= float(row['worker_cpu_pct'])
        if row['mode'] == 'dds':
            assert float(row['relay_cpu_pct']) == 0
