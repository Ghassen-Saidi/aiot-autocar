import math
import sys

import rclpy
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from std_srvs.srv import Trigger
from PyQt5.QtCore import Qt, QTimer, QProcess, pyqtSignal
from PyQt5.QtGui import QColor, QImage, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import (
    QApplication, QDoubleSpinBox, QFileDialog, QGridLayout, QGroupBox, QLabel,
    QMainWindow, QPushButton, QVBoxLayout, QWidget,
)
from PyQt5.QtCore import QPointF, QRectF


class MapCanvas(QWidget):
    goal_selected = pyqtSignal(float, float, float)

    def __init__(self):
        super().__init__()
        self.setMinimumSize(520, 420)
        self.grid = None
        self.map_image = None
        self.robot = None
        self.goal = None
        self.goal_yaw = 0.0
        self.navigation_enabled = True
        self.drag_start = None
        self.preview_goal = None

    def set_map(self, msg):
        self.grid = msg
        width, height = msg.info.width, msg.info.height
        image = QImage(width, height, QImage.Format_RGB32)
        for row in range(height):
            for col in range(width):
                value = msg.data[row * width + col]
                if value < 0:
                    color = QColor("#77808a")
                else:
                    gray = 255 - round(2.55 * value)
                    color = QColor(gray, gray, gray)
                # OccupancyGrid rows count upward from the map origin, while
                # image rows count downward from the top edge.
                image.setPixelColor(col, height - row - 1, color)
        self.map_image = image
        self.update()

    def set_robot(self, x, y, yaw):
        self.robot = (x, y, yaw)
        self.update()

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.fillRect(self.rect(), QColor("#20262e"))
        if self.grid is None:
            painter.setPen(QColor("#d6dde7"))
            painter.drawText(self.rect(), Qt.AlignCenter, "Waiting for /map…")
            return
        info = self.grid.info
        w, h = info.width, info.height
        if not w or not h:
            return
        scale = min((self.width() - 24) / w, (self.height() - 24) / h)
        rw, rh = w * scale, h * scale
        left, top = (self.width() - rw) / 2, (self.height() - rh) / 2
        painter.drawImage(QRectF(left, top, rw, rh), self.map_image)
        ox, oy, res = info.origin.position.x, info.origin.position.y, info.resolution

        def screen(x, y):
            col, row = (x - ox) / res, h - (y - oy) / res
            return QPointF(left + col * scale, top + row * scale)

        if self.robot:
            x, y, yaw = self.robot
            p = screen(x, y)
            size = max(13, min(22, scale * 12))
            # Add a halo so the robot remains easy to find on both light and
            # dark map cells, then draw an arrow whose tip shows its heading.
            painter.setBrush(QColor(20, 28, 36, 210))
            painter.setPen(QPen(QColor("#f8fafc"), 2))
            painter.drawEllipse(p, size + 4, size + 4)
            points = [QPointF(size, 0), QPointF(-size * .75, size * .68),
                      QPointF(-size * .75, -size * .68)]
            rotated = QPolygonF([QPointF(p.x() + a.x() * math.cos(yaw) - a.y() * math.sin(yaw),
                                         p.y() - (a.x() * math.sin(yaw) + a.y() * math.cos(yaw))) for a in points])
            painter.setBrush(QColor("#00d6ff")); painter.setPen(QPen(QColor("#10212b"), 2)); painter.drawPolygon(rotated)
        if self.goal:
            p = screen(*self.goal)
            painter.setPen(QPen(QColor("#ffb020"), 3)); painter.drawEllipse(p, 7, 7)
            tip = QPointF(p.x() + 24 * math.cos(self.goal_yaw), p.y() - 24 * math.sin(self.goal_yaw))
            painter.drawLine(p, tip)
        if self.preview_goal:
            p, yaw = self.preview_goal
            p = QPointF(p.x(), p.y())
            tip = QPointF(p.x() + 24 * math.cos(yaw), p.y() - 24 * math.sin(yaw))
            painter.setPen(QPen(QColor("#ffb020"), 3, Qt.DashLine)); painter.drawLine(p, tip); painter.drawEllipse(p, 7, 7)
        painter.setPen(QColor("#d6dde7"))
        hint = "Click-drag on map to set goal position and heading" if self.navigation_enabled else "Exploration mode: map goals are disabled"
        painter.drawText(12, 22, hint)

    def mousePressEvent(self, event):
        if self.grid is None or not self.navigation_enabled or event.button() != Qt.LeftButton:
            return
        world = self.world_at(event.x(), event.y())
        if world is None:
            return
        self.drag_start = (event.x(), event.y(), world[0], world[1])
        self.preview_goal = (QPointF(event.x(), event.y()), self.goal_yaw)

    def mouseMoveEvent(self, event):
        if self.drag_start is None:
            return
        dx, dy = event.x() - self.drag_start[0], self.drag_start[1] - event.y()
        if math.hypot(dx, dy) > 5:
            yaw = math.atan2(dy, dx)
            self.preview_goal = (QPointF(self.drag_start[0], self.drag_start[1]), yaw)
        self.update()

    def mouseReleaseEvent(self, event):
        if self.drag_start is None:
            return
        start_x, start_y, x, y = self.drag_start
        dx, dy = event.x() - start_x, start_y - event.y()
        yaw = math.atan2(dy, dx) if math.hypot(dx, dy) > 5 else self.goal_yaw
        if math.hypot(dx, dy) <= 5 and self.robot:
            yaw = self.robot[2]
        self.drag_start = None
        self.preview_goal = None
        self.goal, self.goal_yaw = (x, y), yaw
        self.goal_selected.emit(x, y, yaw)
        self.update()

    def world_at(self, sx, sy):
        info = self.grid.info
        w, h = info.width, info.height
        if not w or not h or info.resolution <= 0:
            return None
        scale = min((self.width() - 24) / w, (self.height() - 24) / h)
        left, top = (self.width() - w * scale) / 2, (self.height() - h * scale) / 2
        px, py = sx - left, sy - top
        if px < 0 or py < 0 or px >= w * scale or py >= h * scale:
            return None
        return (info.origin.position.x + px / scale * info.resolution,
                info.origin.position.y + (h - py / scale) * info.resolution)


class ControlWindow(QMainWindow):
    def __init__(self, node, exploration=False):
        super().__init__()
        self.node = node
        self.exploration = exploration
        self.mode = "exploration" if exploration else "navigation"
        self.setWindowTitle("AIoT AutoCar | Map & Navigation")
        self.resize(1040, 690)
        self.publisher = node.create_publisher(Twist, "/manual_cmd_vel", 10)
        self.action = ActionClient(node, NavigateToPose, "/navigate_to_pose")
        self.goal_handle = None
        self.cancel_pending_goal = False
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(OccupancyGrid, "/map", self.on_map, qos)
        node.create_subscription(__import__("geometry_msgs.msg", fromlist=["PoseWithCovarianceStamped"]).PoseWithCovarianceStamped,
                                 "/amcl_pose", self.on_pose, 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, node, spin_thread=False)
        self.canvas = MapCanvas()
        self.canvas.navigation_enabled = not exploration
        self.canvas.goal_selected.connect(self.map_goal)
        self.map_saver = QProcess(self)
        self.map_saver.finished.connect(self.on_map_saved)
        self.status = QLabel("Waiting for map and Nav2…")
        self.status.setStyleSheet("color:#c7d0dc;padding:6px")
        self.goal_x = 2.0; self.goal_y = -2.0
        controls = self.build_controls()
        body = QWidget(); layout = QGridLayout(body)
        layout.addWidget(self.canvas, 0, 0, 1, 1); layout.addWidget(controls, 0, 1)
        layout.setColumnStretch(0, 1); layout.setColumnMinimumWidth(1, 270)
        root = QWidget(); outer = QVBoxLayout(root); outer.addWidget(self.status); outer.addWidget(body)
        self.setCentralWidget(root)
        self.setStyleSheet("QMainWindow,QWidget{background:#17202a;color:#e8edf4} QPushButton{background:#293747;border:1px solid #405267;border-radius:7px;padding:9px} QPushButton:hover{background:#35495e} QDoubleSpinBox{background:#25313d;padding:5px}")
        self.timer = QTimer(self); self.timer.timeout.connect(self.spin_ros); self.timer.start(15)
        self.drive_timer = QTimer(self); self.drive_timer.timeout.connect(self.publish_drive); self.drive_timer.setInterval(100)
        self.linear = 0.0; self.angular = 0.0

    def build_controls(self):
        panel = QWidget(); box = QVBoxLayout(panel)
        drive_group = QGroupBox("Manual drive"); grid = QGridLayout(drive_group)
        fwd = QPushButton("▲  Forward"); back = QPushButton("▼  Reverse")
        left = QPushButton("◀  Turn left"); right = QPushButton("Turn right  ▶")
        stop = QPushButton("STOP"); stop.setStyleSheet("background:#a83242;font-weight:bold")
        grid.addWidget(fwd, 0, 1); grid.addWidget(left, 1, 0); grid.addWidget(stop, 1, 1)
        grid.addWidget(right, 1, 2); grid.addWidget(back, 2, 1)
        for btn, val in ((fwd, (1, 0)), (back, (-1, 0)), (left, (0, 1)), (right, (0, -1))):
            btn.pressed.connect(lambda v=val: self.set_drive(*v)); btn.released.connect(lambda: self.set_drive(0, 0))
        stop.clicked.connect(self.cancel_and_stop)
        box.addWidget(drive_group)
        if self.exploration:
            self.mode_button = QPushButton("Switch to navigation mode")
            self.mode_button.clicked.connect(self.toggle_mode)
            box.addWidget(self.mode_button)
        export = QPushButton("Export map (PNG + YAML)")
        export.clicked.connect(self.export_map)
        box.addWidget(export)
        goal_group = QGroupBox("Navigation goal (map frame)"); goal_grid = QGridLayout(goal_group)
        self.xbox = self.spin(-20, 20, self.goal_x); self.ybox = self.spin(-20, 20, self.goal_y)
        self.yawbox = self.spin(-180, 180, 0)
        for i, (name, widget) in enumerate((("X (m)", self.xbox), ("Y (m)", self.ybox), ("Heading °", self.yawbox))):
            goal_grid.addWidget(QLabel(name), i, 0); goal_grid.addWidget(widget, i, 1)
        send = QPushButton("Navigate to goal"); send.clicked.connect(self.send_goal)
        goal_grid.addWidget(send, 3, 0, 1, 2)
        self.goal_group = goal_group
        goal_group.setEnabled(not self.exploration)
        box.addWidget(goal_group)
        self.pose_label = QLabel("Robot pose: waiting for localization"); box.addWidget(self.pose_label)
        box.addStretch(1)
        return panel

    @staticmethod
    def spin(lo, hi, value):
        w = QDoubleSpinBox(); w.setRange(lo, hi); w.setSingleStep(.1); w.setValue(value); return w

    def set_drive(self, linear, angular):
        if linear != 0 or angular != 0:
            self.cancel_active_goal()
            self.linear, self.angular = linear, angular
            if not self.drive_timer.isActive():
                self.drive_timer.start()
            self.publish_drive()
        elif self.drive_timer.isActive():
            self.linear, self.angular = 0, 0
            self.publish_drive()
            self.drive_timer.stop()

    def publish_drive(self):
        msg = Twist(); msg.linear.x = self.linear * .22; msg.angular.z = self.angular * .45
        self.publisher.publish(msg)

    def cancel_and_stop(self):
        self.set_drive(0, 0); self.cancel_active_goal(); self.status.setText("Stop sent; cancel requested")

    def stop_exploration(self):
        client = self.node.create_client(Trigger, "/explorer/stop")
        if not client.service_is_ready():
            self.status.setText("Explorer is not ready yet; try again shortly")
            return
        future = client.call_async(Trigger.Request())
        future.add_done_callback(self.on_exploration_stopped)

    def toggle_mode(self):
        if self.mode == "exploration":
            self.mode = "navigation"
            self.canvas.navigation_enabled = True
            self.goal_group.setEnabled(False)
            self.mode_button.setText("Resume exploration")
            self.stop_exploration()
            self.status.setText("Switching to navigation mode; explorer is stopping")
            self.canvas.update()
            return
        self.cancel_active_goal()
        client = self.node.create_client(Trigger, "/explorer/resume")
        if not client.service_is_ready():
            self.status.setText("Explorer is not ready to resume; try again shortly")
            return
        future = client.call_async(Trigger.Request())
        future.add_done_callback(self.on_exploration_resumed)

    def on_exploration_resumed(self, future):
        try:
            response = future.result()
            if not response.success:
                self.status.setText(response.message or "Could not resume exploration")
                return
            self.mode = "exploration"
            self.canvas.navigation_enabled = False
            self.goal_group.setEnabled(False)
            self.mode_button.setText("Switch to navigation mode")
            self.canvas.update()
            self.status.setText(response.message)
        except Exception as exc:
            self.status.setText(f"Could not resume exploration: {exc}")

    def export_map(self):
        if self.canvas.grid is None:
            self.status.setText("No map received yet; wait for /map before exporting")
            return
        filename, _ = QFileDialog.getSaveFileName(self, "Export map", "map.png", "PNG map (*.png);;YAML map (*.yaml)")
        if not filename:
            return
        base = filename[:-5] if filename.lower().endswith(".yaml") else filename[:-4] if filename.lower().endswith(".png") else filename
        self.map_saver.setProgram("ros2")
        self.map_saver.setArguments(["run", "nav2_map_server", "map_saver_cli", "-t", "/map", "-f", base, "--fmt", "png", "--ros-args", "-p", "use_sim_time:=true"])
        self.map_saver.start()
        self.status.setText(f"Exporting {base}.png and {base}.yaml…")

    def on_map_saved(self, exit_code, _exit_status):
        output = bytes(self.map_saver.readAllStandardOutput()).decode(errors="replace")
        errors = bytes(self.map_saver.readAllStandardError()).decode(errors="replace")
        if exit_code == 0:
            self.status.setText("Map exported as PNG image and YAML metadata")
        else:
            detail = (errors or output).strip().splitlines()
            self.status.setText(f"Map export failed: {detail[-1] if detail else 'map_saver_cli exited with an error'}")

    def on_exploration_stopped(self, future):
        try:
            self.status.setText(future.result().message)
            if self.mode == "navigation":
                self.goal_group.setEnabled(True)
        except Exception as exc:
            self.status.setText(f"Could not stop exploration: {exc}")

    def on_map(self, msg):
        self.canvas.set_map(msg); self.status.setText("Map received — click a location or enter a goal")

    def on_pose(self, msg):
        p = msg.pose.pose.position; q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.canvas.set_robot(p.x, p.y, yaw); self.pose_label.setText(f"Robot pose: x {p.x:.2f} m, y {p.y:.2f} m, yaw {math.degrees(yaw):.1f}°")

    def map_goal(self, x, y, yaw):
        self.xbox.setValue(x); self.ybox.setValue(y); self.yawbox.setValue(math.degrees(yaw))
        self.goal_x, self.goal_y = x, y
        self.canvas.goal_yaw = yaw
        self.status.setText(f"Goal pose selected ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f}°); sending to Nav2")
        self.send_goal()

    def send_goal(self):
        if not self.action.wait_for_server(timeout_sec=.15):
            self.status.setText("Nav2 unavailable: /navigate_to_pose action server not ready"); return
        goal = NavigateToPose.Goal(); goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x = self.xbox.value(); goal.pose.pose.position.y = self.ybox.value()
        half = math.radians(self.yawbox.value()) / 2
        goal.pose.pose.orientation.z = math.sin(half); goal.pose.pose.orientation.w = math.cos(half)
        self.cancel_pending_goal = False
        self.action.send_goal_async(goal).add_done_callback(self.on_goal_response)
        self.status.setText("Navigation goal sent")

    def cancel_active_goal(self):
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None
        else:
            self.cancel_pending_goal = True

    def on_goal_response(self, future):
        try:
            handle = future.result()
        except Exception as exc:
            self.status.setText(f"Could not send navigation goal: {exc}")
            return
        if not handle.accepted:
            self.status.setText("Nav2 rejected the navigation goal")
            return
        self.goal_handle = handle
        if self.cancel_pending_goal:
            self.cancel_active_goal()
            return
        handle.get_result_async().add_done_callback(self.on_goal_result)

    def on_goal_result(self, _future):
        self.goal_handle = None

    def spin_ros(self):
        rclpy.spin_once(self.node, timeout_sec=0)
        try:
            transform = self.tf_buffer.lookup_transform("map", "base_footprint", Time())
            t = transform.transform.translation
            q = transform.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            current = self.canvas.robot
            if current is None or math.hypot(t.x - current[0], t.y - current[1]) > 0.005 or abs(yaw - current[2]) > 0.01:
                self.canvas.set_robot(t.x, t.y, yaw)
        except TransformException:
            # AMCL's map-to-robot transform may not exist until localization
            # has received its first scan. Keep any AMCL pose already received.
            pass

    def closeEvent(self, event):
        self.timer.stop(); self.drive_timer.stop()
        self.set_drive(0, 0)
        super().closeEvent(event)


def main():
    rclpy.init()
    app = QApplication(sys.argv)
    node = rclpy.create_node("aiot_autocar_desktop")
    window = ControlWindow(node); window.show()
    code = app.exec_()
    node.destroy_node(); rclpy.shutdown(); sys.exit(code)


if __name__ == "__main__":
    main()
