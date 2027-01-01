"""Choose a bounded exploration region and robot start pose before launch."""

import math
import os
import signal
import subprocess
import sys

import rclpy
from PyQt5.QtCore import Qt, QPointF, pyqtSignal
from PyQt5.QtGui import QColor, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QDoubleSpinBox, QFormLayout, QGroupBox,
    QHBoxLayout, QLabel, QMainWindow, QMessageBox, QPushButton, QVBoxLayout, QWidget,
)
from std_srvs.srv import Trigger

from .control import ControlWindow


class RegionPreview(QWidget):
    point_selected = pyqtSignal(float, float)

    def __init__(self):
        super().__init__()
        self.setMinimumSize(500, 400)
        self.shape = 'circle'
        self.center = (0.0, 0.0)
        self.radius = 4.0
        self.width_m = 8.0
        self.length_m = 8.0
        self.region_yaw = 0.0
        self.start = (2.0, -2.0)
        self.pick_center = False

    def configure(self, shape, center, radius, width, length, yaw, start):
        self.shape, self.center = shape, center
        self.radius, self.width_m, self.length_m = radius, width, length
        self.region_yaw, self.start = yaw, start
        self.update()

    def transform(self, x, y):
        extent = max(self.radius if self.shape == 'circle' else self.width_m / 2,
                     self.length_m / 2 if self.shape == 'rectangle' else 0.0, 1.0) + 1.0
        scale = min((self.width() - 48) / (2 * extent), (self.height() - 48) / (2 * extent))
        return QPointF(self.width() / 2 + (x - self.center[0]) * scale,
                       self.height() / 2 - (y - self.center[1]) * scale), scale

    def inside(self, x, y, margin=0.65):
        dx, dy = x - self.center[0], y - self.center[1]
        c, s = math.cos(self.region_yaw), math.sin(self.region_yaw)
        lx, ly = c * dx + s * dy, -s * dx + c * dy
        if self.shape == 'circle':
            return math.hypot(lx, ly) <= self.radius - margin
        return abs(lx) <= self.width_m / 2 - margin and abs(ly) <= self.length_m / 2 - margin

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.fillRect(self.rect(), QColor('#20262e'))
        center = QPointF(self.width() / 2, self.height() / 2)
        _point, scale = self.transform(*self.center)
        extent = max(self.radius if self.shape == 'circle' else self.width_m / 2,
                     self.length_m / 2 if self.shape == 'rectangle' else 0.0, 1.0) + 1.0
        radius_px = extent * scale
        painter.setPen(QPen(QColor('#536272'), 1, Qt.DotLine))
        for tick in range(-int(extent), int(extent) + 1):
            x = center.x() + tick * scale
            y = center.y() - tick * scale
            painter.drawLine(QPointF(x, 20), QPointF(x, self.height() - 20))
            painter.drawLine(QPointF(24, y), QPointF(self.width() - 24, y))
        painter.setPen(QPen(QColor('#dce5ef'), 1))
        painter.drawLine(QPointF(center.x(), 20), QPointF(center.x(), self.height() - 20))
        painter.drawLine(QPointF(24, center.y()), QPointF(self.width() - 24, center.y()))
        painter.setBrush(QColor(30, 136, 229, 55))
        painter.setPen(QPen(QColor('#4dabf7'), 3))
        if self.shape == 'circle':
            painter.drawEllipse(center, self.radius * scale, self.radius * scale)
        else:
            corners = []
            c, s = math.cos(self.region_yaw), math.sin(self.region_yaw)
            for lx, ly in ((-self.width_m / 2, -self.length_m / 2),
                           (self.width_m / 2, -self.length_m / 2),
                           (self.width_m / 2, self.length_m / 2),
                           (-self.width_m / 2, self.length_m / 2)):
                x = self.center[0] + c * lx - s * ly
                y = self.center[1] + s * lx + c * ly
                corners.append(self.transform(x, y)[0])
            painter.drawPolygon(QPolygonF(corners))
        p, _ = self.transform(*self.start)
        painter.setBrush(QColor('#00d6ff') if self.inside(*self.start) else QColor('#ff5a67'))
        painter.setPen(QPen(QColor('#10212b'), 2))
        painter.drawEllipse(p, 8, 8)
        painter.setPen(QColor('#e8edf4'))
        painter.drawText(12, 18, 'Click to place robot start inside the region')

    def mousePressEvent(self, event):
        extent = max(self.radius if self.shape == 'circle' else self.width_m / 2,
                     self.length_m / 2 if self.shape == 'rectangle' else 0.0, 1.0) + 1.0
        scale = min((self.width() - 48) / (2 * extent), (self.height() - 48) / (2 * extent))
        x = self.center[0] + (event.x() - self.width() / 2) / scale
        y = self.center[1] - (event.y() - self.height() / 2) / scale
        if self.pick_center:
            self.point_selected.emit(x, y)
        elif self.inside(x, y):
            self.point_selected.emit(x, y)


class ExploreSetup(QMainWindow):
    def __init__(self, node, app):
        super().__init__()
        self.node = node
        self.app = app
        self.child = None
        self.control = None
        self.setWindowTitle('AIoT AutoCar | Autonomous exploration setup')
        self.resize(1050, 690)

        self.shape = QComboBox()
        self.shape.addItem('Circle', 'circle')
        self.shape.addItem('Rectangle', 'rectangle')
        self.center_x = self.spin(-50, 50, 0.0)
        self.center_y = self.spin(-50, 50, 0.0)
        self.radius = self.spin(1.0, 20.0, 4.0)
        self.width_m = self.spin(1.0, 40.0, 8.0)
        self.length_m = self.spin(1.0, 40.0, 8.0)
        self.region_yaw = self.spin(-180.0, 180.0, 0.0)
        self.start_x = self.spin(-50, 50, 2.0)
        self.start_y = self.spin(-50, 50, -2.0)
        self.start_yaw = self.spin(-180.0, 180.0, 0.0)
        self.show_gazebo = QCheckBox('Open Gazebo window (uses more CPU)')
        self.show_gazebo.setChecked(False)
        self.preview = RegionPreview()
        self.preview.point_selected.connect(self.set_clicked_point)

        region_box = QGroupBox('1. Define the region (world coordinates, metres)')
        region_form = QFormLayout(region_box)
        region_form.addRow('Shape', self.shape)
        region_form.addRow('Region center X', self.center_x)
        region_form.addRow('Region center Y', self.center_y)
        region_form.addRow('Circle radius', self.radius)
        region_form.addRow('Rectangle width', self.width_m)
        region_form.addRow('Rectangle length', self.length_m)
        region_form.addRow('Rectangle heading (°)', self.region_yaw)
        center_pick = QPushButton('Pick region center on preview')
        center_pick.clicked.connect(self.enable_center_pick)
        region_form.addRow(center_pick)

        start_box = QGroupBox('2. Place the robot inside the region')
        start_form = QFormLayout(start_box)
        start_form.addRow('Start X', self.start_x)
        start_form.addRow('Start Y', self.start_y)
        start_form.addRow('Robot heading (°)', self.start_yaw)
        start_form.addRow(QLabel('Or click inside the blue region to place it.'))
        start_form.addRow(self.show_gazebo)

        self.message = QLabel()
        self.message.setWordWrap(True)
        self.launch_button = QPushButton('Start autonomous exploration')
        self.launch_button.clicked.connect(self.start_exploration)
        left = QWidget(); left_layout = QVBoxLayout(left)
        left_layout.addWidget(region_box); left_layout.addWidget(start_box)
        left_layout.addWidget(self.message); left_layout.addStretch(1)
        left_layout.addWidget(self.launch_button)
        body = QWidget(); layout = QHBoxLayout(body)
        layout.addWidget(self.preview, 1); layout.addWidget(left)
        layout.setStretch(0, 1); layout.setStretch(1, 0)
        self.setCentralWidget(body)

        self.shape.currentIndexChanged.connect(self.refresh_preview)
        for field in (self.center_x, self.center_y, self.radius, self.width_m,
                      self.length_m, self.region_yaw, self.start_x, self.start_y):
            field.valueChanged.connect(self.refresh_preview)
        self.refresh_preview()
        self.setStyleSheet('QMainWindow,QWidget{background:#17202a;color:#e8edf4} QPushButton{background:#293747;border:1px solid #405267;border-radius:7px;padding:8px} QDoubleSpinBox,QComboBox{background:#25313d;padding:5px}')

    @staticmethod
    def spin(low, high, value):
        field = QDoubleSpinBox()
        field.setRange(low, high)
        field.setDecimals(2)
        field.setSingleStep(0.1)
        field.setValue(value)
        return field

    def refresh_preview(self, *_):
        self.preview.configure(
            self.shape.currentData(), (self.center_x.value(), self.center_y.value()),
            self.radius.value(), self.width_m.value(), self.length_m.value(),
            math.radians(self.region_yaw.value()), (self.start_x.value(), self.start_y.value()),
        )
        self.message.setText('Starting point is inside the region.' if self.preview.inside(
            self.start_x.value(), self.start_y.value()) else
            'Choose a starting point at least 0.65 m inside the region boundary.')

    def enable_center_pick(self):
        self.preview.pick_center = True
        self.message.setText('Click the preview to set the region center.')

    def set_clicked_point(self, x, y):
        if self.preview.pick_center:
            self.center_x.setValue(x)
            self.center_y.setValue(y)
            self.preview.pick_center = False
            self.message.setText('Region center selected. Now click inside the region to place the robot.')
        else:
            self.start_x.setValue(x)
            self.start_y.setValue(y)

    def start_exploration(self):
        self.refresh_preview()
        if not self.preview.inside(self.start_x.value(), self.start_y.value()):
            QMessageBox.warning(self, 'Start position outside region',
                                'Place the robot at least 0.65 m inside the selected region.')
            return
        if self.shape.currentData() == 'circle' and self.radius.value() <= 0.65:
            return
        if self.shape.currentData() == 'rectangle' and min(self.width_m.value(), self.length_m.value()) <= 1.3:
            return

        sx, sy = self.start_x.value(), self.start_y.value()
        yaw = math.radians(self.start_yaw.value())
        dx, dy = self.center_x.value() - sx, self.center_y.value() - sy
        # SLAM's map frame starts at the selected robot pose. Rotate the
        # world-region center into that initial robot/map frame.
        center_x_map = math.cos(yaw) * dx + math.sin(yaw) * dy
        center_y_map = -math.sin(yaw) * dx + math.cos(yaw) * dy
        region_yaw_map = math.radians(self.region_yaw.value()) - yaw
        args = [
            'ros2', 'launch', 'aiot_autocar_desktop', 'autonomous_exploration.launch.py',
            f'spawn_x:={sx:.3f}', f'spawn_y:={sy:.3f}',
            f'spawn_yaw:={yaw:.5f}', f'region_shape:={self.shape.currentData()}',
            f'gui:={str(self.show_gazebo.isChecked()).lower()}',
            f'region_center_x:={center_x_map:.3f}', f'region_center_y:={center_y_map:.3f}',
            f'region_yaw:={region_yaw_map:.5f}', f'radius:={self.radius.value():.3f}',
            f'width:={self.width_m.value():.3f}', f'length:={self.length_m.value():.3f}',
        ]
        try:
            self.child = subprocess.Popen(args, start_new_session=True)
        except OSError as exc:
            QMessageBox.critical(self, 'Could not start simulation', str(exc))
            return
        self.control = ControlWindow(self.node, exploration=True)
        self.control.show()
        self.close()

    def stop_child(self):
        if self.child is None or self.child.poll() is not None:
            return
        try:
            os.killpg(self.child.pid, signal.SIGINT)
            self.child.wait(timeout=8)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            try:
                os.killpg(self.child.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass


def main():
    rclpy.init()
    app = QApplication(sys.argv)
    node = rclpy.create_node('aiot_autocar_exploration_setup')
    window = ExploreSetup(node, app)
    app.aboutToQuit.connect(window.stop_child)
    window.show()
    code = app.exec_()
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
