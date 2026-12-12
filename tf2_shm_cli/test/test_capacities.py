# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof

"""Check sizing math, snapshot consistency, and the CLI output contract."""

from argparse import ArgumentParser
from contextlib import nullcontext
from types import SimpleNamespace

import pytest
from tf2_shm import FrameInfo, ring_size_bytes

from tf2_shm_cli import reader
from tf2_shm_cli.command import Tf2ShmCommand
from tf2_shm_cli.verbs import _format_size


@pytest.fixture
def recommend(monkeypatch):
    parser = ArgumentParser()
    command = Tf2ShmCommand()
    command.add_arguments(parser, 'ros2 tf2_shm')

    def run(seconds, histories, revisions=(2, 2)):
        topology = {'map': (None, None), 'static': ('map', True)}
        topology.update({name: ('map', False) for name in histories})
        revisions = iter(revisions)

        def all_frames(*, include_types):
            assert include_types
            return topology

        buffer = SimpleNamespace(
            buffer_info=lambda: SimpleNamespace(instance_id=42, revision=next(revisions)),
            frame_topology=all_frames,
            frame_info=histories.__getitem__,
        )
        monkeypatch.setattr(reader, 'open_buffer', lambda args: nullcontext(buffer))
        args = parser.parse_args(['recommend-capacities', seconds])
        return command.main(parser=parser, args=args)

    return run


def test_recommends_per_frame_yaml_and_skips_unmeasurable_frames(recommend, capsys, monkeypatch):
    from tf2_shm_cli import capacities

    monkeypatch.setattr(capacities.os, 'sysconf', lambda key: 4096)
    assert recommend('10', {
        'base/odom': FrameInfo('map', 128, False, 61, 0, 6_000_000_000),
        '"camera"': FrameInfo('map', 128, False, 2, 0, 20_000_000),
        'first_sample': FrameInfo('map', 128, False, 1, 0, 0),
    }) == 0
    result = capsys.readouterr()
    assert not result.err
    assert '/**:\n  ros__parameters:\n    buffer:\n      capacities:\n' in result.out
    for name, capacity, rate, samples in (
        ('"base/odom"', 128, '10.00', 101), ('"\\"camera\\""', 512, '50.00', 501),
    ):
        reserved = ((ring_size_bytes(capacity) + 4095) // 4096) * 4096
        assert (
            f'{name}: {capacity}  # {rate} Hz, {samples} samples needed, '
            f'{_format_size(reserved)} reserved'
        ) in result.out
    assert '# "first_sample" has fewer than two distinct retained timestamps' in result.out
    assert '"static":' not in result.out
    assert '"map":' not in result.out


def test_retries_a_registry_update_and_rounds_fractional_duration(recommend, capsys):
    assert recommend('3.1', {'odom': FrameInfo('map', 16, False, 2, 0, 100_000_000)},
                     revisions=(2, 4, 4, 4)) == 0
    assert '"odom": 32  # 10.00 Hz, 32 samples needed' in capsys.readouterr().out


@pytest.mark.parametrize(('seconds', 'histories', 'error'), [
    ('10', {}, 'no dynamic frame'),
    ('100', {'fast': FrameInfo('map', 16, False, 2, 0, 1)}, 'maximum ring capacity'),
])
def test_emits_no_partial_yaml_on_failure(recommend, capsys, seconds, histories, error):
    assert recommend(seconds, histories) == 1
    result = capsys.readouterr()
    assert not result.out
    assert error in result.err


@pytest.mark.parametrize('seconds', ['0', '-1', 'NaN', 'Infinity'])
def test_rejects_invalid_duration(recommend, capsys, seconds):
    with pytest.raises(SystemExit) as error:
        recommend(seconds, {})
    assert error.value.code == 2
    assert 'history duration' in capsys.readouterr().err
