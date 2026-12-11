# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0

"""Open a native buffer in the namespace selected on the command line."""

from tf2_shm import Buffer


def open_buffer(args):
    return Buffer(
        domain_id=getattr(args, 'domain_id', None),
        shm_namespace=getattr(args, 'shm_namespace', 'default'),
        shm_prefix=getattr(args, 'shm_prefix', 'tf2_shm'),
    )
