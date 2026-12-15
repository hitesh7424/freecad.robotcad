"""Filtered parameter editor dialog for Cross::Controller / Cross::Broadcaster."""

from __future__ import annotations

import FreeCAD as fc
from PySide import QtCore, QtGui

from ... import wb_constants
from ...wb_utils import (
    get_joints,
    get_links,
    is_broadcaster,
    is_controller,
    is_robot,
    ros_name,
)


def _find_parent_robot(obj: fc.DocumentObject) -> fc.DocumentObject | None:
    """Return the parent Cross::Robot containing obj, or None."""
    for parent in getattr(obj, 'InList', []):
        if is_robot(parent):
            return parent
    return None


def _get_candidate_objects(obj: fc.DocumentObject):
    """Return (joints, links, chain_controllers) scoped to the robot or document."""
    robot = _find_parent_robot(obj)
    if robot is not None and hasattr(robot, 'Proxy'):
        joints = list(robot.Proxy.get_joints())
        links = list(robot.Proxy.get_links())
        pool = list(getattr(robot, 'Group', []))
    else:
        pool = list(obj.Document.Objects) if obj.Document else []
        joints = list(get_joints(pool))
        links = list(get_links(pool))

    chain = [
        item for item in pool
        if item is not obj and (is_controller(item) or is_broadcaster(item))
    ]
    return joints, links, chain


class ControllerParamsDialog(QtGui.QDialog):
    """Dialog with filtered dropdowns and checklists for controller parameters."""

    def __init__(self, controller_obj: fc.DocumentObject, parent=None):
        super().__init__(parent)
        self.controller_obj = controller_obj
        self._widgets: list[tuple[str, str, QtGui.QWidget]] = []

        self.setWindowTitle(f'Edit Controller: {ros_name(controller_obj)}')
        self.setMinimumWidth(460)
        self.setMinimumHeight(360)

        self._build_ui()

    def _build_ui(self) -> None:
        main_layout = QtGui.QVBoxLayout(self)

        scroll = QtGui.QScrollArea(self)
        scroll.setWidgetResizable(True)
        container = QtGui.QWidget(scroll)
        form = QtGui.QFormLayout(container)
        form.setFieldGrowthPolicy(QtGui.QFormLayout.ExpandingFieldsGrow)

        joints, links, chain = _get_candidate_objects(self.controller_obj)
        replacements = wb_constants.ROS2_CONTROLLERS_PARAMS_TYPES_REPLACEMENTS

        for prop in self.controller_obj.PropertiesList:
            if prop in replacements:
                spec = replacements[prop]
                checks = spec['check_functions']
                replace_type = spec['replace']
                current = getattr(self.controller_obj, prop, None)

                if 'is_joint' in checks:
                    candidates = joints + chain
                    if replace_type == 'App::PropertyLinkGlobal':
                        combo = self._make_object_combo(candidates, current)
                        form.addRow(prop, combo)
                        self._widgets.append((prop, 'single_obj', combo))
                    elif replace_type == 'App::PropertyLinkListGlobal':
                        lst = self._make_object_checklist(candidates, current or [])
                        form.addRow(prop, lst)
                        self._widgets.append((prop, 'multi_obj', lst))
                elif 'is_link' in checks and replace_type == 'App::PropertyLinkGlobal':
                    combo = self._make_object_combo(links, current)
                    form.addRow(prop, combo)
                    self._widgets.append((prop, 'single_obj', combo))
                continue

            if prop in ('interface_name', 'command_interface'):
                current = str(getattr(self.controller_obj, prop, '') or '')
                combo = QtGui.QComboBox(container)
                combo.setEditable(True)
                combo.addItems(list(wb_constants.ROS2_CONTROLLERS_INTERFACES))
                idx = combo.findText(current)
                if idx >= 0:
                    combo.setCurrentIndex(idx)
                else:
                    combo.setEditText(current)
                form.addRow(prop, combo)
                self._widgets.append((prop, 'str_combo', combo))
            elif prop in ('command_interfaces', 'state_interfaces', 'interfaces', 'reference_and_state_interfaces'):
                current_list = [
                    str(v).strip().strip("'\"")
                    for v in (getattr(self.controller_obj, prop, []) or [])
                ]
                options = list(wb_constants.ROS2_CONTROLLERS_INTERFACES)
                for val in current_list:
                    if val not in options:
                        options.append(val)
                lst = self._make_string_checklist(options, current_list)
                form.addRow(prop, lst)
                self._widgets.append((prop, 'multi_str', lst))

        if not self._widgets:
            form.addRow(QtGui.QLabel('No joint, link, or interface parameters on this controller.'))

        scroll.setWidget(container)
        main_layout.addWidget(scroll)

        buttons = QtGui.QDialogButtonBox(
            QtGui.QDialogButtonBox.Ok | QtGui.QDialogButtonBox.Cancel,
            QtCore.Qt.Horizontal,
            self,
        )
        buttons.accepted.connect(self._on_accept)
        buttons.rejected.connect(self.reject)
        main_layout.addWidget(buttons)

    def _make_object_combo(
        self,
        candidates: list[fc.DocumentObject],
        current: fc.DocumentObject | None,
    ) -> QtGui.QComboBox:
        combo = QtGui.QComboBox(self)
        combo.addItem('(None)', None)
        selected_idx = 0
        for item in candidates:
            label = f'{ros_name(item)} ({item.Label})'
            combo.addItem(label, item)
            if current is item:
                selected_idx = combo.count() - 1
        combo.setCurrentIndex(selected_idx)
        return combo

    def _make_object_checklist(
        self,
        candidates: list[fc.DocumentObject],
        selected: list[fc.DocumentObject],
    ) -> QtGui.QListWidget:
        lst = QtGui.QListWidget(self)
        lst.setMaximumHeight(140)
        selected_set = set(selected)
        for item in candidates:
            label = f'{ros_name(item)} ({item.Label})'
            row = QtGui.QListWidgetItem(label, lst)
            row.setFlags(row.flags() | QtCore.Qt.ItemIsUserCheckable)
            row.setCheckState(QtCore.Qt.Checked if item in selected_set else QtCore.Qt.Unchecked)
            row.setData(QtCore.Qt.UserRole, item)
        return lst

    def _make_string_checklist(
        self,
        options: list[str],
        selected: list[str],
    ) -> QtGui.QListWidget:
        lst = QtGui.QListWidget(self)
        lst.setMaximumHeight(110)
        selected_set = set(selected)
        for opt in options:
            row = QtGui.QListWidgetItem(opt, lst)
            row.setFlags(row.flags() | QtCore.Qt.ItemIsUserCheckable)
            row.setCheckState(QtCore.Qt.Checked if opt in selected_set else QtCore.Qt.Unchecked)
        return lst

    def _on_accept(self) -> None:
        doc = self.controller_obj.Document
        if doc is not None:
            doc.openTransaction('Edit controller parameters')
        try:
            for prop, kind, widget in self._widgets:
                if kind == 'single_obj':
                    setattr(self.controller_obj, prop, widget.currentData())
                elif kind == 'multi_obj':
                    chosen = [
                        widget.item(i).data(QtCore.Qt.UserRole)
                        for i in range(widget.count())
                        if widget.item(i).checkState() == QtCore.Qt.Checked
                    ]
                    setattr(self.controller_obj, prop, chosen)
                elif kind == 'str_combo':
                    setattr(self.controller_obj, prop, widget.currentText().strip())
                elif kind == 'multi_str':
                    chosen_str = [
                        widget.item(i).text()
                        for i in range(widget.count())
                        if widget.item(i).checkState() == QtCore.Qt.Checked
                    ]
                    setattr(self.controller_obj, prop, chosen_str)
            if doc is not None:
                doc.recompute()
                doc.commitTransaction()
        except Exception:
            if doc is not None:
                doc.abortTransaction()
            raise
        self.accept()
