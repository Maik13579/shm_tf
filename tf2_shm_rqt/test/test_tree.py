# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof

"""Exercise the hierarchy and refresh behavior without a display server."""

from dataclasses import replace
import os
import time

from python_qt_binding.QtCore import QCoreApplication, QEvent, Qt
from python_qt_binding.QtTest import QTest
from python_qt_binding.QtWidgets import QApplication
import pytest
from tf2_shm import BufferInfo, FrameInfo, Status, TransformError

from tf2_shm_rqt import inspector
from tf2_shm_rqt.graph_layout import layout_graph
from tf2_shm_rqt.graph_view import DYNAMIC_COLOR, STATIC_COLOR
from tf2_shm_rqt.widget import TfTreeWidget, human_bytes, stamp_text


@pytest.fixture(scope='module')
def app():
    os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
    return QApplication.instance() or QApplication([])


def until(app, condition):
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline:
        app.processEvents()
        if condition():
            return
        time.sleep(0.005)
    pytest.fail('rqt panel did not reach the expected state')


class FixtureBuffer:
    def __init__(self):
        self.online = False
        self.changed_during_inspection = False
        self.info = BufferInfo(1, 2, 4096, 4, 1, 1, 4096, 4096, 8192)
        self.topology = {'map': None, 'odom': 'map', 'base_link': 'odom', 'lidar': 'base_link'}
        self.types = {'base_link': True, 'lidar': False}
        self.topology_reads = 0
        self.closed = 0
        self.discovery_name = '/tf2_shm_0_default_discovery'
        self.lidar = FrameInfo('base_link', 32, False, 6, 1000000000, 1500000000)

    def buffer_info(self):
        if not self.online:
            raise TransformError(Status.LISTENER_UNAVAILABLE)
        return self.info

    def frame_topology(self, *, include_types=False):
        assert include_types
        self.topology_reads += 1
        if self.changed_during_inspection:
            self.changed_during_inspection = False
            self.info = replace(self.info, revision=self.info.revision + 2)
        return {name: (parent, self.types.get(name)) for name, parent in self.topology.items()}

    def frame_info(self, frame):
        if frame == 'lidar':
            return self.lidar
        return FrameInfo(self.topology[frame], 0, None, 0, None, None)

    def close(self):
        self.closed += 1


def test_forest_and_display_formats():
    unusual = 'lidar "front"\\mount\n#'
    layout = layout_graph({'a': 'b', 'b': 'a', 'c': 'missing', unusual: 'c'})
    assert set(layout.nodes) == {'a', 'b', 'c', unusual}
    assert {(parent, child) for parent, child, _ in layout.edges} == {
        ('a', 'b'), ('b', 'a'), ('c', unusual),
    }
    assert all(len(points) >= 4 for _, _, points in layout.edges)
    assert stamp_text(-123) == '-0.000000123 s'
    assert human_bytes(8192) == '8.00 KiB'


def test_connect_search_refresh_restart_and_shutdown(app, monkeypatch):
    buffer = FixtureBuffer()
    monkeypatch.setattr(inspector, 'Buffer', lambda **kwargs: buffer)
    widget = TfTreeWidget()
    widget.resize(820, 540)
    widget.show()
    try:
        until(app, lambda: 'Waiting for listener' in widget.status.text())
        assert not widget.graph._nodes

        buffer.online = True
        widget.refresh()
        until(app, lambda: 'Connected' in widget.status.text())
        assert '8.00 KiB' in widget.summary.text()
        graph = widget.graph
        map_node = graph._nodes['map']
        assert graph._nodes['lidar'].pen().color().name() == DYNAMIC_COLOR
        assert graph._nodes['base_link'].pen().color().name() == STATIC_COLOR
        assert map_node.is_static is None
        app.processEvents()
        QTest.mouseClick(
            graph.viewport(), Qt.MouseButton.LeftButton,
            pos=graph.mapFromScene(map_node.boundingRect().center()),
        )
        until(app, lambda: widget.details['Type'].text() == 'No ring')
        graph.scale(1.2, 1.2)
        zoom = graph.transform()
        widget.refresh()
        until(app, lambda: not widget._in_flight)
        assert graph._nodes['map'] is map_node
        assert graph.transform() == zoom
        assert buffer.topology_reads == 1

        widget.search.setText('LIDAR')
        assert graph._nodes['lidar'].opacity() == 1
        assert '1 found' in widget.match_count.text()
        widget.search.returnPressed.emit()
        until(app, lambda: widget.details['Estimated rate'].text() == '10.00 Hz')
        assert widget.details['Samples / capacity'].text() == '6 / 32'
        assert widget.details['Retained span'].text() == '0.500000000 s'
        buffer.lidar = replace(buffer.lidar, retained_samples=11, newest_ns=2000000000)
        widget.refresh()
        until(app, lambda: widget.details['Samples / capacity'].text() == '11 / 32')
        assert buffer.topology_reads == 1

        widget.search.clear()
        zoom = graph.transform()
        buffer.topology = {**buffer.topology, 'lidar': 'map', 'camera': 'map'}
        buffer.lidar = replace(buffer.lidar, parent='map')
        buffer.info = replace(buffer.info, revision=4, known_frames=5)
        buffer.changed_during_inspection = True
        widget.refresh()
        until(app, lambda: 'Retrying' in widget.status.text())
        assert graph._nodes['map'] is map_node
        widget.refresh()
        until(app, lambda: widget.details['Parent'].text() == 'map')
        assert graph.selected_frame() == 'lidar'
        assert ('map', 'lidar') in {(parent, child) for parent, child, _, _ in graph._edges}
        assert graph.transform() == zoom
        widget.search.setText('camera')
        assert graph._nodes['lidar'].opacity() < 1
        assert graph._nodes['map'].opacity() == 1
        widget.search.returnPressed.emit()
        assert graph.selected_frame() == 'camera'
        until(app, lambda: not widget._in_flight)

        buffer.online = False
        widget.refresh()
        until(app, lambda: 'Waiting for listener' in widget.status.text())
        assert not graph._nodes
        widget.search.clear()
        buffer.topology = {'new_map': None}
        buffer.info = replace(buffer.info, instance_id=2, revision=2, known_frames=1)
        buffer.online = True
        widget.refresh()
        until(app, lambda: widget.status.text().endswith('0000000000000002'))
        assert set(graph._nodes) == {'new_map'}
        graph.select_frame('new_map')
    finally:
        widget.shutdown()
    assert buffer.closed == 1
    assert not widget._thread.isRunning()
    widget.deleteLater()
    QCoreApplication.sendPostedEvents(None, QEvent.Type.DeferredDelete)


def test_reconnect_uses_selected_registry(app, monkeypatch):
    connections = []
    buffers = []

    def make_buffer(**options):
        connections.append(options)
        buffer = FixtureBuffer()
        buffers.append(buffer)
        return buffer

    monkeypatch.setattr(inspector, 'Buffer', make_buffer)
    widget = TfTreeWidget()
    try:
        until(app, lambda: 'Waiting for listener' in widget.status.text())
        assert connections == [{'domain_id': None, 'shm_namespace': 'default',
                                'shm_prefix': 'tf2_shm'}]
        widget.connection_fields['domain'].setText('-1')
        widget.connect_listener()
        assert 'unsigned integer' in widget.status.text()
        widget.connection_fields['domain'].setText('7')
        widget.connection_fields['namespace'].setText('robot_a')
        widget.connection_fields['prefix'].setText('robot_tf')
        widget.connect_listener()
        until(app, lambda: 'Waiting for listener' in widget.status.text())
        assert connections[-1] == {'domain_id': 7, 'shm_namespace': 'robot_a',
                                   'shm_prefix': 'robot_tf'}
        assert buffers[0].closed == 1
    finally:
        widget.shutdown()
