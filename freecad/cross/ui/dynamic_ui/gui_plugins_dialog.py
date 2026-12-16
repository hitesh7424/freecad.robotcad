"""Checklist dialog for choosing Gazebo GUI plugins and RViz panels/displays."""

from __future__ import annotations

import FreeCAD as fc
from PySide import QtCore, QtGui

from ... import gazebo_extras


class GuiPluginsDialog(QtGui.QDialog):
    """Dialog with checkboxes for Gazebo GUI toolbar plugins and RViz panels/displays."""

    def __init__(self, robot_obj: fc.DocumentObject, parent=None):
        super().__init__(parent)
        self.robot_obj = robot_obj
        self.setWindowTitle('Configure Gazebo & RViz Panels')
        self.setMinimumWidth(420)
        self.setMinimumHeight(460)
        self._build_ui()

    def _build_ui(self) -> None:
        layout = QtGui.QVBoxLayout(self)

        tabs = QtGui.QTabWidget(self)
        self.gz_list = self._make_checklist(
            gazebo_extras.DEFAULT_GAZEBO_GUI_PLUGINS,
            list(getattr(self.robot_obj, 'GazeboGuiPlugins', []) or gazebo_extras.DEFAULT_GAZEBO_GUI_PLUGINS),
        )
        tabs.addTab(self.gz_list, 'Gazebo GUI Plugins')

        self.rviz_list = self._make_checklist(
            gazebo_extras.DEFAULT_RVIZ_ITEMS,
            list(getattr(self.robot_obj, 'RvizPanels', []) or gazebo_extras.DEFAULT_RVIZ_ITEMS),
        )
        tabs.addTab(self.rviz_list, 'RViz Panels & Displays')

        layout.addWidget(tabs)

        buttons = QtGui.QDialogButtonBox(
            QtGui.QDialogButtonBox.Ok | QtGui.QDialogButtonBox.Cancel,
            QtCore.Qt.Horizontal,
            self,
        )
        buttons.accepted.connect(self._on_accept)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

    @staticmethod
    def _make_checklist(options: list[str], selected: list[str]) -> QtGui.QListWidget:
        lst = QtGui.QListWidget()
        selected_set = set(selected)
        for opt in options:
            item = QtGui.QListWidgetItem(opt, lst)
            item.setFlags(item.flags() | QtCore.Qt.ItemIsUserCheckable)
            item.setCheckState(QtCore.Qt.Checked if opt in selected_set else QtCore.Qt.Unchecked)
        return lst

    @staticmethod
    def _checked_items(lst: QtGui.QListWidget) -> list[str]:
        return [
            lst.item(i).text()
            for i in range(lst.count())
            if lst.item(i).checkState() == QtCore.Qt.Checked
        ]

    def _on_accept(self) -> None:
        doc = self.robot_obj.Document
        if doc is not None:
            doc.openTransaction('Configure Gazebo & RViz Panels')
        try:
            self.robot_obj.GazeboGuiPlugins = self._checked_items(self.gz_list)
            self.robot_obj.RvizPanels = self._checked_items(self.rviz_list)
            if doc is not None:
                doc.recompute()
                doc.commitTransaction()
        except Exception:
            if doc is not None:
                doc.abortTransaction()
            raise
        self.accept()
