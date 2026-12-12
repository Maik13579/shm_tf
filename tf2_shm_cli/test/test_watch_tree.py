# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof

"""Check graph changes and listener transitions in the CLI."""

from argparse import ArgumentParser
from types import SimpleNamespace

from tf2_shm import GraphVersion, Status, TransformError

from tf2_shm_cli.arguments import add_arguments


def test_watch_tree_prints_changes_from_consistent_snapshots(capsys):
    first = GraphVersion(1, 2)
    intermediate = GraphVersion(1, 4)
    newer = GraphVersion(1, 6)
    restarted = GraphVersion(2, 2)
    versions = iter([
        None, first, first,
        intermediate, newer,  # Another update arrived while reading this graph.
        newer, newer,
        TransformError(Status.STOPPED),
        restarted, restarted,
        KeyboardInterrupt(),
    ])
    original = {
        'map': (None, None), 'odom': ('map', False), 'lidar': ('odom', True),
        'unused': (None, None),
    }
    topologies = iter([
        original,
        {'superseded': (None, None)},
        {'map': (None, None), 'odom': ('map', False), 'lidar': ('map', True),
         'camera': ('lidar', False)},
        {'other_map': (None, None)},
    ])
    waits = []

    def wait(since=None, timeout=0.0):
        if timeout:
            waits.append(since)
        version = next(versions)
        if isinstance(version, BaseException):
            raise version
        return version

    def topology(*, include_types):
        assert include_types
        return next(topologies)

    parser = ArgumentParser()
    add_arguments(parser)
    args = parser.parse_args(['watch-tree'])
    buffer = SimpleNamespace(wait_for_graph_change=wait, frame_topology=topology)
    assert args.run(buffer, args) is None
    assert waits == [None, None, first, first, newer, None, restarted]
    assert capsys.readouterr().out.splitlines() == [
        'listener 0000000000000001 online',
        "+ 'odom' -> 'lidar' (static)",
        "+ 'map' (no ring)",
        "+ 'map' -> 'odom' (dynamic)",
        "+ 'unused' (no ring)",
        "- 'unused'",
        "+ 'lidar' -> 'camera' (dynamic)",
        "~ 'lidar' parent 'odom' -> 'map'",
        'listener 0000000000000001 offline',
        'listener 0000000000000002 online',
        "+ 'other_map' (no ring)",
    ]
