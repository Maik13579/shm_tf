# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof

"""Read listener metadata on a Qt worker thread."""

from dataclasses import dataclass
import subprocess

from python_qt_binding.QtCore import QObject, Signal, Slot
from tf2_shm import Buffer, BufferInfo, FrameInfo, Status, TransformError

from .graph_layout import GraphLayout, layout_graph


def registry_key(info):
    return info.instance_id, info.revision


@dataclass(frozen=True)
class Inspection:
    """Result of one refresh. The graph is included when its topology changes."""

    info: BufferInfo | None = None
    topology: dict[str, tuple[str | None, bool | None]] | None = None
    layout: GraphLayout | None = None
    frame: FrameInfo | None = None
    status: str = ''
    keep_tree: bool = False


class Inspector(QObject):
    """Own a lazy reader and return topology only when its registry key changes."""

    ready = Signal(int, object, object)

    def __init__(self):
        super().__init__()
        self._buffer = None
        self._generation = None
        self._topology = None
        self._layout = None

    @Slot(int, object, object, object)
    def refresh(self, generation, connection, previous_key, selected):
        try:
            if self._buffer is None or generation != self._generation:
                self.close()
                domain, namespace, prefix = connection
                self._buffer = Buffer(domain_id=domain, shm_namespace=namespace, shm_prefix=prefix)
                self._generation = generation
            result = self._inspect(previous_key, selected)
        except TransformError as error:
            if self._buffer is not None and error.status in (Status.LISTENER_UNAVAILABLE, Status.STOPPED):
                result = Inspection(status=f'Waiting for listener at {self._buffer.discovery_name}')
            elif error.status == Status.BUSY:
                result = Inspection(status='Registry is changing. Retrying…', keep_tree=True)
            else:
                result = Inspection(status=f'Unable to read shared memory. {error}')
        except (OSError, subprocess.SubprocessError) as error:
            result = Inspection(status=f'Unable to draw the graph. {error}', keep_tree=True)
        except (ValueError, RuntimeError) as error:
            result = Inspection(status=f'Unable to connect. {error}')
        self.ready.emit(generation, selected, result)

    def _inspect(self, previous_key, selected):
        info = self._buffer.buffer_info()
        key = registry_key(info)
        topology = None if key == previous_key else self._buffer.frame_topology(include_types=True)
        frame = None
        if selected and (topology is None or selected in topology):
            try:
                frame = self._buffer.frame_info(selected)
            except TransformError as error:
                # The ring may be changing while the rest of the registry remains readable.
                if error.status not in (Status.UNKNOWN_FRAME, Status.BUSY):
                    raise
        # A listener can restart between native reads. Publish only one registry generation.
        if (topology is not None or selected) and registry_key(self._buffer.buffer_info()) != key:
            return Inspection(status='Registry is changing. Retrying…', keep_tree=True)
        if topology is not None:
            parents = {name: parent for name, (parent, _) in topology.items()}
            if parents != self._topology:
                self._layout = layout_graph(parents)
                self._topology = parents
        return Inspection(info=info, topology=topology, layout=self._layout, frame=frame)

    @Slot()
    def close(self):
        if self._buffer is not None:
            self._buffer.close()
            self._buffer = None
