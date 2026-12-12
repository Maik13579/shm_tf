# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof

"""Publish a fixed transform for the C reader example."""

import sys
from time import sleep

from tf2_shm import GraphWriter, InsertStatus


def main(namespace):
    try:
        with GraphWriter(domain_id=0, shm_namespace=namespace) as writer:
            result = writer.insert(
                "map", "sensor", 1, (1.5, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0), is_static=True,
            )
            if result.status != InsertStatus.ACCEPTED:
                raise RuntimeError(result.status)
            while True:
                writer.heartbeat()
                sleep(0.1)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "standalone_demo")
