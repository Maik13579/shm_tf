# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
# Maintainer: Maik Knof

"""rqt entry point and per-panel settings."""

from rqt_gui_py.plugin import Plugin

from .widget import TfTreeWidget


class SharedMemoryTfTree(Plugin):
    """Browse the shared-memory registry of one listener."""

    def __init__(self, context):
        super().__init__(context)
        self.setObjectName('SharedMemoryTfTree')
        self._widget = TfTreeWidget()
        if context.serial_number() > 1:
            title = self._widget.windowTitle()
            self._widget.setWindowTitle(f'{title} ({context.serial_number()})')
        context.add_widget(self._widget)

    def shutdown_plugin(self):
        self._widget.shutdown()

    def save_settings(self, plugin_settings, instance_settings):
        for key, value in self._widget.connection_settings().items():
            instance_settings.set_value(key, value)

    def restore_settings(self, plugin_settings, instance_settings):
        for key, default in self._widget.connection_settings().items():
            self._widget.connection_fields[key].setText(instance_settings.value(key, default))
        self._widget.connect_listener()
