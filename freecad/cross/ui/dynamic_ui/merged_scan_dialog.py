"""Checklist of exported lidar topics for the merged ROS scan."""

from PySide import QtCore, QtGui

from ...gazebo_extras import lidar_sensor_topics, scan_merge_export_options


class MergedScanDialog(QtGui.QDialog):
    def __init__(self, robot, parent=None):
        super().__init__(parent)
        self.robot = robot
        self.setWindowTitle('Configure Merged Scan Topics')
        self.setMinimumWidth(480)

        sensors = robot.Proxy.get_sensors_data()
        entries = lidar_sensor_topics(sensors)
        _, selected, _, remaps = scan_merge_export_options(sensors, robot.MergedScanLidars)
        selected = set(selected.split(','))
        ros_topics = dict(remaps)

        layout = QtGui.QVBoxLayout(self)
        layout.addWidget(QtGui.QLabel('Select the lidar and distance topics to include in /scan.'))
        self.topics = QtGui.QListWidget(self)
        for name, (source, _) in entries.items():
            topic = ros_topics.get(source, source)
            item = QtGui.QListWidgetItem(f'{topic}  ({name})', self.topics)
            item.setData(QtCore.Qt.UserRole, name)
            item.setFlags(item.flags() | QtCore.Qt.ItemIsUserCheckable)
            item.setCheckState(QtCore.Qt.Checked if topic in selected else QtCore.Qt.Unchecked)
        layout.addWidget(self.topics)
        if not entries:
            layout.addWidget(QtGui.QLabel('This robot has no lidar scan topics.'))

        buttons = QtGui.QDialogButtonBox(
            QtGui.QDialogButtonBox.Ok | QtGui.QDialogButtonBox.Cancel, self
        )
        buttons.accepted.connect(self.save_selection)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

    def save_selection(self):
        items = [self.topics.item(index) for index in range(self.topics.count())]
        selected = [item.data(QtCore.Qt.UserRole) for item in items
                    if item.checkState() == QtCore.Qt.Checked]
        # Keep the wildcard only if it was already enabled and every topic is still selected.
        if selected and len(selected) == len(items) and '*' in self.robot.MergedScanLidars:
            selected = ['*']
        doc = self.robot.Document
        doc.openTransaction('Configure Merged Scan Topics')
        try:
            self.robot.MergedScanLidars = selected
            doc.recompute()
        except Exception:
            doc.abortTransaction()
            raise
        doc.commitTransaction()
        self.accept()
