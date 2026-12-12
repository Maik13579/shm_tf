# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof

"""Provide deterministic transforms in a process with no ROS context."""

import sys

from tf2_shm import GraphWriter, InsertStatus


def main(namespace):
    with GraphWriter(shm_namespace=namespace, max_frames=16) as writer:
        def insert(parent, child, stamp, x, *, is_static=False):
            insertion = writer.insert(
                parent, child, stamp, (x, 0, 0), (0, 0, 0, 1), is_static=is_static
            )
            assert insertion.status == InsertStatus.ACCEPTED

        insert('fixed', 'mount', 1, 4, is_static=True)
        insert('mount', 'robot/source', 10, 10)
        insert('mount', 'robot/source', 30, 30)
        insert('fixed', 'target', 10, 20)
        insert('fixed', 'target', 30, 60)
        print('ready', flush=True)
        for line in sys.stdin:
            if line.strip() == 'advance':
                insert('mount', 'robot/source', 40, 40)
            elif line.strip() == 'stop':
                break


if __name__ == '__main__':
    main(sys.argv[1])
