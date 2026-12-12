# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof

"""Interactive, selectable rendering of the shared-memory frame graph."""

from html import escape
from math import hypot

from python_qt_binding.QtCore import QPointF, QRectF, QSignalBlocker, Qt, QTimer
from python_qt_binding.QtGui import QBrush, QColor, QFont, QPainter, QPainterPath, QPen, QPolygonF
from python_qt_binding.QtWidgets import (
    QGraphicsItem, QGraphicsPathItem, QGraphicsScene, QGraphicsSimpleTextItem, QGraphicsView,
)

from .graph_layout import frame_label


STATIC_COLOR = '#2c9363'
DYNAMIC_COLOR = '#327cc2'


class FrameNode(QGraphicsPathItem):
    """A frame whose label and selection are part of the Qt scene."""

    def __init__(self, name, geometry, palette, is_static):
        bounds = QRectF(*geometry)
        outline = QPainterPath()
        outline.addRoundedRect(bounds, 6, 6)
        super().__init__(outline)
        self.name = name
        self.is_static = is_static
        self._selection_color = palette.text().color()
        self.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIsSelectable)
        self.setCursor(Qt.CursorShape.PointingHandCursor)
        kind = 'No ring' if is_static is None else ('Static' if is_static else 'Dynamic')
        self.setToolTip(f'<qt>{escape(frame_label(name))}<br>{kind}</qt>')
        base = palette.base().color()
        accent = palette.mid().color()
        if is_static is not None:
            accent = QColor(STATIC_COLOR if is_static else DYNAMIC_COLOR)
            tint = 0.18
            base = QColor.fromRgbF(
                base.redF() * (1 - tint) + accent.redF() * tint,
                base.greenF() * (1 - tint) + accent.greenF() * tint,
                base.blueF() * (1 - tint) + accent.blueF() * tint,
            )
        self.setBrush(QBrush(base))
        self.setPen(QPen(accent, 1.25))
        self.setZValue(1)

        label = QGraphicsSimpleTextItem(frame_label(name), self)
        font = QFont()
        font.setPixelSize(12)
        label.setFont(font)
        label.setBrush(palette.text())
        label.setPos(bounds.center() - label.boundingRect().center())

    def paint(self, painter, option, widget=None):
        pen, brush = self.pen(), self.brush()
        if self.isSelected():
            pen = QPen(self._selection_color, 2)
        painter.setPen(pen)
        painter.setBrush(brush)
        painter.drawPath(self.path())


class FrameGraphView(QGraphicsView):
    """Draw parent-to-child arrows and support zoom, panning, search and selection."""

    def __init__(self):
        super().__init__()
        self._scene = QGraphicsScene(self)
        self.setScene(self._scene)
        self.setDragMode(QGraphicsView.DragMode.ScrollHandDrag)
        self.setTransformationAnchor(QGraphicsView.ViewportAnchor.AnchorUnderMouse)
        self.setRenderHint(QPainter.RenderHint.Antialiasing)
        self.setBackgroundBrush(self.palette().alternateBase())
        self._nodes = {}
        self._parents = {}
        self._edges = []

    def selected_frame(self):
        return next((item.name for item in self._scene.selectedItems()), None)

    def replace(self, layout, topology, *, reset_view=False):
        selected = self.selected_frame()
        old_center = self.mapToScene(self.viewport().rect().center())
        first_graph = not self._nodes
        palette = self.palette()
        with QSignalBlocker(self._scene):
            self._scene.clear()
            self._nodes.clear()
            self._edges.clear()
            self._parents = {name: parent for name, (parent, _) in topology.items()}
            if layout is not None:
                for parent, child, points in layout.edges:
                    self._add_edge(parent, child, points)
                for name, geometry in layout.nodes.items():
                    item = FrameNode(name, geometry, palette, topology[name][1])
                    self._nodes[name] = item
                    self._scene.addItem(item)
                if selected in self._nodes:
                    self._nodes[selected].setSelected(True)
        self._scene.setSceneRect(self._scene.itemsBoundingRect().adjusted(-20, -20, 20, 20))
        if reset_view or first_graph:
            QTimer.singleShot(0, self.fit_graph)
        else:
            self.centerOn(old_center)

    def _add_edge(self, parent, child, points):
        if len(points) < 4:
            return
        path = QPainterPath(QPointF(*points[0]))
        for i in range(1, len(points) - 2, 3):
            path.cubicTo(*(QPointF(*point) for point in points[i:i + 3]))
        color = self.palette().text().color()
        color.setAlpha(145)
        line = self._scene.addPath(path, QPen(color, 1.15))
        previous, end = QPointF(*points[-2]), QPointF(*points[-1])
        direction = end - previous
        length = hypot(direction.x(), direction.y())
        arrow = None
        if length:
            unit = direction / length
            normal = QPointF(-unit.y(), unit.x())
            arrow = self._scene.addPolygon(
                QPolygonF([end + unit * 8, end + normal * 3.5, end - normal * 3.5]),
                QPen(Qt.PenStyle.NoPen), QBrush(color),
            )
        self._edges.append((parent, child, line, arrow))

    def matches(self, query):
        query = query.strip().casefold()
        return [name for name in self._nodes if query and query in name.casefold()]

    def highlight(self, query):
        matches = self.matches(query)
        visible = set()
        for frame in matches:
            while frame in self._nodes and frame not in visible:
                visible.add(frame)
                frame = self._parents.get(frame)
        for name, item in self._nodes.items():
            item.setOpacity(1 if not matches or name in visible else 0.22)
        for parent, child, line, arrow in self._edges:
            opacity = 1 if not matches or (parent in visible and child in visible) else 0.22
            line.setOpacity(opacity)
            if arrow is not None:
                arrow.setOpacity(opacity)
        return len(matches)

    def select_frame(self, name, *, focus=False):
        item = self._nodes.get(name)
        if item is None:
            return
        with QSignalBlocker(self._scene):
            self._scene.clearSelection()
            item.setSelected(True)
        if focus:
            if self.transform().m11() < 0.9:
                self.resetTransform()
            self.centerOn(item)
        self._scene.selectionChanged.emit()

    def fit_graph(self):
        if self._nodes:
            self.fitInView(self._scene.sceneRect(), Qt.AspectRatioMode.KeepAspectRatio)

    def wheelEvent(self, event):
        delta = event.angleDelta().y()
        if not delta:
            return super().wheelEvent(event)
        factor = 1.2 ** (delta / 120)
        current = self.transform().m11()
        minimum = min(0.10, current)
        factor = min(5.0, max(minimum, current * factor)) / current
        self.scale(factor, factor)
        event.accept()
