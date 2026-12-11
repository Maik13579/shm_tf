# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0

import sys

from ros2cli.command import CommandExtension


class Tf2ShmCommand(CommandExtension):
    """Inspect transform frames and history in shared memory."""

    def add_arguments(self, parser, cli_name):
        from .arguments import add_arguments

        self._parser = parser
        parser.epilog = 'Project repository https://github.com/Maik13579/tf2_shm'
        add_arguments(parser)

    def main(self, *, parser, args):
        from .reader import open_buffer

        if not hasattr(args, 'run'):
            self._parser.print_help()
            return 0

        try:
            with open_buffer(args) as buffer:
                args.run(buffer, args)
        except (OSError, RuntimeError, ValueError) as error:
            print(f'tf2_shm: {error}', file=sys.stderr)
            return 1
        return 0
