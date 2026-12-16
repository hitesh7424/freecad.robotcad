"""Guided creation and pre-export checks for RobotCAD models."""

import FreeCAD as fc
import FreeCADGui as gui
from PySide import QtCore, QtGui

from ..freecad_utils import is_assembly_from_assembly_wb
from ..gui_utils import tr
from ..robot_validation import check_robot, tree_problems
from ..wb_utils import is_robot, ros_name


JOINT_TYPES = ('fixed', 'continuous', 'revolute', 'prismatic')
AXES = ('+X', '+Y', '+Z', '-X', '-Y', '-Z')


def spin_box(value, minimum=1, maximum=10000):
    box = QtGui.QDoubleSpinBox()
    box.setRange(minimum, maximum)
    box.setValue(value)
    return box


def build_from_parts(doc, parts, settings):
    """Build a robot with the selected geometry in its current CAD pose."""
    from ..joint_proxy import make_joint
    from ..link_proxy import make_robot_links_filled
    from ..robot_proxy import make_robot

    poses = [part.getGlobalPlacement() if hasattr(part, 'getGlobalPlacement')
             else part.Placement for part in parts]
    robot = make_robot('Robot', doc)
    links = make_robot_links_filled(parts, robot)
    if len(links) != len(parts):
        raise ValueError(tr('Every selected part must contain geometry that RobotCAD can link.'))

    frames = {}
    for child, (parent, _, axis, _, _) in enumerate(settings):
        pose = poses[child]
        rotation = pose.Rotation
        if parent >= 0:
            direction = [0, 0, 0]
            direction[AXES.index(axis) % 3] = -1 if axis.startswith('-') else 1
            rotation = rotation * fc.Rotation(fc.Vector(0, 0, 1), fc.Vector(*direction))
        frames[child] = fc.Placement(pose.Base, rotation)
        # The wrapper instance supplies the geometry's own local transform.
        wrapper = links[child].Real[0]
        instance = wrapper.Group[0]
        geometry_pose = wrapper.Placement * instance.Placement
        links[child].MountedPlacement = frames[child].inverse() * pose * geometry_pose.inverse()
    for child, (parent, kind, _, lower, upper) in enumerate(settings):
        if parent < 0:
            robot.Placement = frames[child]
            continue
        joint = make_joint(ros_name(links[child]) + '_joint', doc, robot)
        joint.Parent = ros_name(links[parent])
        joint.Child = ros_name(links[child])
        joint.Origin = frames[parent].inverse() * frames[child]
        joint.Type = kind
        joint.LowerLimit = lower
        joint.UpperLimit = upper
        if kind != 'fixed':
            joint.Effort = 1
            joint.Velocity = 60
    return robot


class BuildRobotDialog(QtGui.QDialog):
    def __init__(self, doc, selection):
        super().__init__(gui.getMainWindow())
        self.doc = doc
        self.assembly = next((obj for obj in selection if is_assembly_from_assembly_wb(obj)), None)
        self.parts = [obj for obj in selection if obj.Document == doc and hasattr(obj, 'Placement')
                      and not obj.TypeId.startswith('Assembly::') and not is_robot(obj)
                      and not getattr(obj, '_Type', '').startswith('Cross::')]
        self.setWindowTitle(tr('Build Robot'))
        self.resize(800, 400)
        layout = QtGui.QVBoxLayout(self)
        self.tabs = QtGui.QTabWidget()
        layout.addWidget(self.tabs)

        if self.assembly is not None:
            label = QtGui.QLabel(tr('Use the parts, joint types, and joint frames from {0}.')
                                 .format(self.assembly.Label))
            label.setWordWrap(True)
            self.tabs.addTab(label, tr('FreeCAD assembly'))
        if self.parts:
            self.add_parts_tab()

        starter = QtGui.QWidget()
        form = QtGui.QFormLayout(starter)
        self.dimensions = []
        for label, value in (
            ('Chassis length', 240), ('Chassis width', 160),
            ('Wheel radius', 50), ('Wheel track', 210),
        ):
            box = spin_box(value)
            box.setSuffix(' mm')
            form.addRow(tr(label), box)
            self.dimensions.append(box)
        form.addRow(QtGui.QLabel(tr('Includes wheel joints, collisions, inertia, and a Gazebo drive controller.')))
        self.tabs.addTab(starter, tr('Differential drive'))

        self.error = QtGui.QLabel()
        self.error.setWordWrap(True)
        self.error.setTextFormat(QtCore.Qt.PlainText)
        layout.addWidget(self.error)
        buttons = QtGui.QDialogButtonBox(QtGui.QDialogButtonBox.Ok | QtGui.QDialogButtonBox.Cancel)
        buttons.button(QtGui.QDialogButtonBox.Ok).setText(tr('Build'))
        buttons.accepted.connect(self.build)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

    def add_parts_tab(self):
        tab = QtGui.QWidget()
        layout = QtGui.QVBoxLayout(tab)
        label = QtGui.QLabel(tr('Set one part as the base. Joint origins start at each child’s CAD origin. '
                               'Joint limits use degrees or millimeters.'))
        label.setWordWrap(True)
        layout.addWidget(label)
        table = QtGui.QTableWidget(len(self.parts), 6)
        table.setHorizontalHeaderLabels([tr(s) for s in ('Part', 'Parent', 'Joint', 'Axis', 'Lower', 'Upper')])
        table.horizontalHeader().setSectionResizeMode(QtGui.QHeaderView.Stretch)
        table.setEditTriggers(QtGui.QAbstractItemView.NoEditTriggers)
        layout.addWidget(table)
        self.rows = []
        for row, part in enumerate(self.parts):
            table.setItem(row, 0, QtGui.QTableWidgetItem(part.Label))
            parent = QtGui.QComboBox()
            parent.addItem(tr('Base link'), -1)
            for index, candidate in enumerate(self.parts):
                if index != row:
                    parent.addItem(candidate.Label, index)
            parent.setCurrentIndex(parent.findData(row - 1))
            kind, axis = QtGui.QComboBox(), QtGui.QComboBox()
            kind.addItems(JOINT_TYPES)
            axis.addItems(AXES)
            axis.setCurrentText('+Z')
            lower, upper = spin_box(-90, -100000, 100000), spin_box(90, -100000, 100000)
            for column, widget in enumerate((parent, kind, axis, lower, upper), 1):
                table.setCellWidget(row, column, widget)
            self.rows.append((parent, kind, axis, lower, upper))
        self.tabs.addTab(tab, tr('Selected parts'))

    def build(self):
        doc = self.doc
        doc.openTransaction(tr('Build Robot'))
        try:
            index = self.tabs.currentIndex()
            if self.assembly is not None and index == 0:
                from ..robot_proxy import make_filled_robot_from_assembly

                if tuple(map(int, fc.Version()[:2])) < (1, 1):
                    raise ValueError(tr('Assembly conversion requires FreeCAD 1.1 or later.'))
                robot = make_filled_robot_from_assembly(self.assembly)
            elif index == self.tabs.count() - 1:
                from ..robot_starter import make_differential_drive

                robot = make_differential_drive(doc, *(box.value() for box in self.dimensions))
            else:
                settings = [(parent.currentData(), kind.currentText(), axis.currentText(),
                             lower.value(), upper.value()) for parent, kind, axis, lower, upper in self.rows]
                roots, _, cycles = tree_problems(range(len(settings)),
                                                 [(parent, child) for child, (parent, *_) in
                                                  enumerate(settings) if parent >= 0])
                if len(roots) != 1 or cycles:
                    raise ValueError(tr('Choose one base link and connect all other parts without loops.'))
                robot = build_from_parts(doc, self.parts, settings)
            if not robot:
                raise ValueError(tr('Robot creation did not produce a usable model.'))
            doc.recompute()
            problems = [issue.message for issue in check_robot(robot) if issue.blocking]
            if problems:
                raise ValueError('\n'.join(problems))
        except Exception as exc:
            doc.abortTransaction()
            self.error.setText(str(exc))
            return
        doc.commitTransaction()
        gui.Selection.clearSelection()
        gui.Selection.addSelection(robot)
        gui.SendMsgToActiveView('ViewFit')
        self.accept()


class BuildRobotCommand:
    def GetResources(self):
        return {'MenuText': tr('Build Robot'), 'Pixmap': 'robotcad_overcross_joint.svg',
                'ToolTip': tr('Build from selected parts, a FreeCAD assembly, or a differential-drive starter.')}

    def IsActive(self):
        return fc.activeDocument() is not None

    def Activated(self):
        BuildRobotDialog(fc.activeDocument(), gui.Selection.getSelection()).exec_()


def selected_robot():
    return next((obj for obj in gui.Selection.getSelection() if is_robot(obj)), None)


class CheckRobotCommand:
    def GetResources(self):
        return {'MenuText': tr('Check Robot'), 'Pixmap': 'urdf_export.svg',
                'ToolTip': tr('Check the selected robot for export errors and Gazebo setup issues.')}

    def IsActive(self):
        return selected_robot() is not None

    def Activated(self):
        robot = selected_robot()
        dialog = QtGui.QDialog(gui.getMainWindow())
        dialog.setWindowTitle(tr('Check Robot'))
        dialog.resize(650, 320)
        layout = QtGui.QVBoxLayout(dialog)
        issues = check_robot(robot, simulation=True)
        if issues:
            items = QtGui.QListWidget()
            for issue in issues:
                prefix = tr('Export error') if issue.blocking else tr('Gazebo warning')
                items.addItem(f'{prefix} — {issue.message}')

            def select_object(row):
                if row >= 0:
                    gui.Selection.clearSelection()
                    gui.Selection.addSelection(issues[row].obj)

            items.currentRowChanged.connect(select_object)
            layout.addWidget(items)
        else:
            layout.addWidget(QtGui.QLabel(tr('No robot description or Gazebo setup issues found.')))
        buttons = QtGui.QDialogButtonBox(QtGui.QDialogButtonBox.Close)
        buttons.rejected.connect(dialog.reject)
        layout.addWidget(buttons)
        dialog.exec_()


gui.addCommand('BuildRobot', BuildRobotCommand())
gui.addCommand('CheckRobot', CheckRobotCommand())
