# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof

"""Interactive TF graph and live details for the selected frame."""

from python_qt_binding.QtCore import Qt, QThread, QTimer, Signal, Slot
from python_qt_binding.QtWidgets import (
    QFormLayout, QHBoxLayout, QLabel, QLineEdit, QPushButton, QSplitter,
    QVBoxLayout, QWidget,
)

from .graph_view import DYNAMIC_COLOR, FrameGraphView, STATIC_COLOR
from .inspector import Inspector, registry_key


def human_bytes(size):
    for unit in ('B', 'KiB', 'MiB', 'GiB', 'TiB'):
        if size < 1024 or unit == 'TiB':
            return f'{size:g} {unit}' if unit == 'B' else f'{size:.2f} {unit}'
        size /= 1024


def stamp_text(nanoseconds):
    if nanoseconds is None:
        return '—'
    seconds, fraction = divmod(abs(nanoseconds), 1_000_000_000)
    sign = '-' if nanoseconds < 0 else ''
    return f'{sign}{seconds}.{fraction:09d} s'


def plain_label(text=''):
    label = QLabel(text)
    label.setTextFormat(Qt.TextFormat.PlainText)
    label.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
    label.setWordWrap(True)
    return label


class TfTreeWidget(QWidget):
    """Keep a single refresh in flight and ignore replies from previous connections."""

    refresh_requested = Signal(int, object, object, object)
    DETAIL_NAMES = (
        'Frame', 'Parent', 'Type', 'Samples / capacity',
        'Oldest timestamp', 'Newest timestamp', 'Retained span', 'Estimated rate',
    )

    def __init__(self):
        super().__init__()
        self.setObjectName('SharedMemoryTfTreeWidget')
        self.setWindowTitle('Shared Memory TF Tree')
        self._closed = False
        self._connection = None
        self._generation = 0
        self._in_flight = False
        self._key = None
        self._topology = {}

        self.connection_fields = {
            'domain': QLineEdit(), 'namespace': QLineEdit('default'),
            'prefix': QLineEdit('tf2_shm'),
        }
        self.connection_fields['domain'].setPlaceholderText('Auto')
        self.connection_fields['domain'].setToolTip('Use ROS_DOMAIN_ID or 0 when left blank.')
        self.connection_fields['domain'].setMaximumWidth(110)
        toolbar = QHBoxLayout()
        for key, field in self.connection_fields.items():
            if key != 'domain':
                field.setMaximumWidth(185)
            label = QLabel(key.title())
            label.setBuddy(field)
            toolbar.addWidget(label)
            toolbar.addWidget(field)
            field.returnPressed.connect(self.connect_listener)
        connect = QPushButton('Connect')
        connect.clicked.connect(self.connect_listener)
        toolbar.addWidget(connect)
        toolbar.addStretch()

        self.status = plain_label()
        self.summary = plain_label()
        self.search = QLineEdit()
        self.search.setPlaceholderText('Find frame…')
        self.search.setClearButtonEnabled(True)
        self.search.textChanged.connect(self._apply_search)
        self.search.returnPressed.connect(self._focus_match)
        self.match_count = QLabel()
        self.graph = FrameGraphView()
        self.graph.scene().selectionChanged.connect(self._selection_changed)
        fit = QPushButton('Fit graph')
        fit.clicked.connect(self.graph.fit_graph)
        graph_toolbar = QHBoxLayout()
        graph_toolbar.addWidget(self.search, 1)
        graph_toolbar.addWidget(self.match_count)
        graph_toolbar.addWidget(fit)

        detail_panel = QWidget()
        detail_panel.setMinimumWidth(350)
        detail_layout = QVBoxLayout(detail_panel)
        form = QFormLayout()
        self.details = {name: plain_label('—') for name in self.DETAIL_NAMES}
        frame_title = self.details['Frame']
        title_font = frame_title.font()
        title_font.setBold(True)
        frame_title.setFont(title_font)
        detail_layout.addWidget(frame_title)
        for name, value in self.details.items():
            if name != 'Frame':
                form.addRow(name, value)
        detail_layout.addLayout(form)
        detail_layout.addStretch()
        splitter = QSplitter()
        splitter.addWidget(self.graph)
        splitter.addWidget(detail_panel)
        splitter.setStretchFactor(0, 1)
        splitter.setStretchFactor(1, 0)
        splitter.setSizes([700, 350])

        layout = QVBoxLayout(self)
        layout.addLayout(toolbar)
        layout.addWidget(self.status)
        layout.addWidget(self.summary)
        layout.addLayout(graph_toolbar)
        layout.addWidget(splitter, 1)
        footer = QHBoxLayout()
        for color, name in ((STATIC_COLOR, 'Static'), (DYNAMIC_COLOR, 'Dynamic'),
                            (self.palette().mid().color().name(), 'No ring')):
            swatch = QLabel()
            swatch.setFixedSize(10, 10)
            swatch.setStyleSheet(f'background-color: {color}; border-radius: 2px;')
            footer.addWidget(swatch)
            footer.addWidget(QLabel(name))
            footer.addSpacing(8)
        footer.addStretch()
        footer.addWidget(QLabel('Drag to pan · Scroll to zoom'))
        layout.addLayout(footer)

        self._thread = QThread(self)
        self._worker = Inspector()
        self._worker.moveToThread(self._thread)
        self.refresh_requested.connect(self._worker.refresh)
        self._worker.ready.connect(self._apply_result)
        self._thread.finished.connect(self._worker.close)
        self._thread.finished.connect(self._worker.deleteLater)
        self._thread.start()
        self._timer = QTimer(self)
        self._timer.timeout.connect(self.refresh)
        self._timer.start(1000)
        self.connect_listener()

    def connection_settings(self):
        return {key: field.text() for key, field in self.connection_fields.items()}

    @Slot()
    def connect_listener(self):
        if self._closed:
            return
        self._generation += 1
        self._connection = None
        self._key = None
        self.summary.clear()
        self._clear_graph()
        fields = {key: value.strip() for key, value in self.connection_settings().items()}
        domain = fields['domain']
        if domain and (
            len(domain) > 20 or not domain.isascii() or not domain.isdecimal()
            or int(domain) >= 2**64
        ):
            self.status.setText('Domain must be an unsigned integer or blank.')
            return
        self._connection = int(domain) if domain else None, fields['namespace'], fields['prefix']
        self.status.setText('Connecting…')
        self.refresh()

    @Slot()
    def refresh(self):
        if not self._closed and not self._in_flight and self._connection is not None:
            self._in_flight = True
            self.refresh_requested.emit(
                self._generation, self._connection, self._key, self.graph.selected_frame(),
            )

    @Slot(int, object, object)
    def _apply_result(self, generation, requested_frame, result):
        self._in_flight = False
        if self._closed:
            return
        if generation != self._generation:
            self.refresh()
            return
        info = result.info
        if info is None:
            self.status.setText(result.status)
            if not result.keep_tree:
                self._key = None
                self.summary.clear()
                self._clear_graph()
            return

        self.status.setText(f'Connected · listener {info.instance_id:016x}')
        self.summary.setText(
            f'{info.known_frames} / {info.max_frames} frames · '
            f'{info.dynamic_frames} dynamic · {info.static_frames} static · '
            f'{human_bytes(info.reserved_shm_bytes)} reserved shared memory'
        )
        new_instance = self._key is None or self._key[0] != info.instance_id
        self._key = registry_key(info)
        if result.topology is not None and (new_instance or result.topology != self._topology):
            self._topology = result.topology
            self.graph.replace(result.layout, self._topology, reset_view=new_instance)
            self._apply_search()
        selected = self.graph.selected_frame()
        if selected == requested_frame:
            self._show_details(selected, result.frame)
        else:
            self.refresh()

    def _clear_graph(self):
        if self._topology:
            self.graph.replace(None, {})
            self._topology = {}
        self._apply_search()
        self._show_details(None, None)

    @Slot()
    def _apply_search(self):
        query = self.search.text().strip()
        count = self.graph.highlight(query)
        if query:
            self.match_count.setText(f'{count} found · Enter to focus' if count else 'No matches')
        else:
            self.match_count.clear()

    @Slot()
    def _focus_match(self):
        matches = self.graph.matches(self.search.text())
        if matches:
            current = self.graph.selected_frame()
            index = (matches.index(current) + 1) % len(matches) if current in matches else 0
            self.graph.select_frame(matches[index], focus=True)

    @Slot()
    def _selection_changed(self):
        self._show_details(self.graph.selected_frame(), None)
        self.refresh()

    def _show_details(self, selected, frame):
        values = [selected or 'Select a frame', *(['—'] * (len(self.DETAIL_NAMES) - 1))]
        if frame is not None:
            kind = 'No ring' if frame.is_static is None else (
                'Static' if frame.is_static else 'Dynamic'
            )
            samples = '—' if frame.is_static is None else f'{frame.retained_samples} / {frame.capacity}'
            span = rate = '—'
            if frame.is_static is False and frame.oldest_ns is not None and frame.newest_ns is not None:
                duration = frame.newest_ns - frame.oldest_ns
                span = stamp_text(duration)
                if duration > 0 and frame.retained_samples > 1:
                    rate = f'{(frame.retained_samples - 1) * 1e9 / duration:.2f} Hz'
            values = [selected, frame.parent or '—', kind, samples, stamp_text(frame.oldest_ns),
                      stamp_text(frame.newest_ns), span, rate]
        for name, value in zip(self.DETAIL_NAMES, values):
            self.details[name].setText(value)

    def shutdown(self):
        """Stop the timer and close the reader on its worker thread."""
        if self._closed:
            return
        self._closed = True
        self._timer.stop()
        self.graph.replace(None, {})
        self._thread.quit()
        self._thread.wait()
