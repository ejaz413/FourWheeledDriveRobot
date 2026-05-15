#!/usr/bin/env python3
import math
import sys
import threading
from typing import Dict

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Float64MultiArray

try:
    from controller_manager_msgs.srv import SwitchController
except ImportError:
    SwitchController = None

try:
    from PyQt5 import QtCore, QtWidgets
except ImportError:
    print("PyQt5 is not installed. Install it with: sudo apt install python3-pyqt5")
    sys.exit(1)


class FourWheelTeleopNode(Node):
    def __init__(self):
        super().__init__("four_wheel_teleop_gui")

        self.declare_parameter("cmd_topic", "/diff_drive_controller/cmd_vel")
        self.declare_parameter("frame_id", "base_link")

        self.declare_parameter("front_left_cmd_topic", "/front_left_wheel_controller/commands")
        self.declare_parameter("front_right_cmd_topic", "/front_right_wheel_controller/commands")
        self.declare_parameter("rear_left_cmd_topic", "/rear_left_wheel_controller/commands")
        self.declare_parameter("rear_right_cmd_topic", "/rear_right_wheel_controller/commands")

        self.declare_parameter("controller_manager", "/controller_manager")

        self.cmd_topic = self.get_parameter("cmd_topic").value
        self.frame_id = self.get_parameter("frame_id").value

        self.front_left_cmd_topic = self.get_parameter("front_left_cmd_topic").value
        self.front_right_cmd_topic = self.get_parameter("front_right_cmd_topic").value
        self.rear_left_cmd_topic = self.get_parameter("rear_left_cmd_topic").value
        self.rear_right_cmd_topic = self.get_parameter("rear_right_cmd_topic").value

        self.controller_manager = self.get_parameter("controller_manager").value

        self.vehicle_pub = self.create_publisher(TwistStamped, self.cmd_topic, 10)

        self.individual_pubs: Dict[str, rclpy.publisher.Publisher] = {
            "front_left": self.create_publisher(Float64MultiArray, self.front_left_cmd_topic, 10),
            "front_right": self.create_publisher(Float64MultiArray, self.front_right_cmd_topic, 10),
            "rear_left": self.create_publisher(Float64MultiArray, self.rear_left_cmd_topic, 10),
            "rear_right": self.create_publisher(Float64MultiArray, self.rear_right_cmd_topic, 10),
        }

        self.switch_client = None
        if SwitchController is not None:
            self.switch_client = self.create_client(
                SwitchController,
                f"{self.controller_manager}/switch_controller"
            )

        self.get_logger().info(
            f"FASTECH 4WD GUI started. Vehicle topic: {self.cmd_topic}"
        )

    def publish_vehicle(self, linear_mps: float, angular_rps: float):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.twist.linear.x = linear_mps
        msg.twist.angular.z = angular_rps
        self.vehicle_pub.publish(msg)

    def publish_one_wheel(self, wheel_name: str, wheel_rad_s: float):
        if wheel_name not in self.individual_pubs:
            return

        msg = Float64MultiArray()
        msg.data = [float(wheel_rad_s)]
        self.individual_pubs[wheel_name].publish(msg)

    def publish_all_wheels(self, commands_rad_s: Dict[str, float]):
        for wheel_name, value in commands_rad_s.items():
            self.publish_one_wheel(wheel_name, value)

    def stop_vehicle(self):
        for _ in range(3):
            self.publish_vehicle(0.0, 0.0)

    def stop_individual_wheels(self):
        zero_cmd = {
            "front_left": 0.0,
            "front_right": 0.0,
            "rear_left": 0.0,
            "rear_right": 0.0,
        }

        for _ in range(5):
            self.publish_all_wheels(zero_cmd)

    def switch_to_vehicle_mode(self):
        if self.switch_client is None:
            self.get_logger().warn("controller_manager_msgs is not available. Cannot switch controllers.")
            return

        if not self.switch_client.service_is_ready():
            self.get_logger().warn("Switch controller service is not ready yet.")
            return

        req = SwitchController.Request()
        req.activate_controllers = ["diff_drive_controller"]
        req.deactivate_controllers = [
            "front_left_wheel_controller",
            "front_right_wheel_controller",
            "rear_left_wheel_controller",
            "rear_right_wheel_controller",
        ]
        req.strictness = 2
        req.activate_asap = True
        req.timeout.sec = 3
        req.timeout.nanosec = 0

        future = self.switch_client.call_async(req)
        future.add_done_callback(lambda f: self._log_switch_result(f, "Vehicle AWD Mode"))

    def switch_to_individual_mode(self):
        if self.switch_client is None:
            self.get_logger().warn("controller_manager_msgs is not available. Cannot switch controllers.")
            return

        if not self.switch_client.service_is_ready():
            self.get_logger().warn("Switch controller service is not ready yet.")
            return

        req = SwitchController.Request()
        req.activate_controllers = [
            "front_left_wheel_controller",
            "front_right_wheel_controller",
            "rear_left_wheel_controller",
            "rear_right_wheel_controller",
        ]
        req.deactivate_controllers = ["diff_drive_controller"]
        req.strictness = 2
        req.activate_asap = True
        req.timeout.sec = 3
        req.timeout.nanosec = 0

        future = self.switch_client.call_async(req)
        future.add_done_callback(lambda f: self._log_switch_result(f, "Individual Wheel Test Mode"))

    def _log_switch_result(self, future, mode_name: str):
        try:
            result = future.result()
            if result.ok:
                self.get_logger().info(f"Controller switch successful: {mode_name}")
            else:
                self.get_logger().warn(f"Controller switch failed: {mode_name}")
        except Exception as exc:
            self.get_logger().error(f"Controller switch exception: {exc}")


class MainWindow(QtWidgets.QWidget):
    def __init__(self, node: FourWheelTeleopNode):
        super().__init__()

        self.node = node

        self.control_mode = "vehicle"

        self.drive_state = "stop"
        self.steer_state = "straight"

        self.individual_running = False

        self.current_linear_mps = 0.0
        self.current_angular_rps = 0.0

        self.timer_dt = 0.1

        self.min_turn_radius_m = 1.2
        self.max_linear_accel_mps2 = 0.15
        self.max_angular_accel_rps2 = 0.25
        self.max_pivot_angular_rps = 0.05

        self.wheel_radius_m = 0.085

        self.setWindowTitle("FASTECH 4WD AWD + Individual Wheel GUI")
        self.setMinimumWidth(780)

        self._build_ui()
        self._connect_signals()
        self._set_individual_panel_enabled(False)

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.publish_current_command)
        self.timer.start(int(self.timer_dt * 1000))

    def _build_ui(self):
        main_layout = QtWidgets.QVBoxLayout(self)

        title = QtWidgets.QLabel("FASTECH 4WD Robot Control")
        title.setAlignment(QtCore.Qt.AlignCenter)
        title.setStyleSheet("font-size: 20px; font-weight: bold;")
        main_layout.addWidget(title)

        scenario = QtWidgets.QLabel(
            "Vehicle AWD Mode: normal driving with diff_drive_controller\n"
            "Individual Wheel Test Mode: wheels do not run until Run Individual Wheels is pressed"
        )
        scenario.setAlignment(QtCore.Qt.AlignCenter)
        scenario.setStyleSheet("font-size: 13px; color: #333333; padding: 6px;")
        main_layout.addWidget(scenario)

        mode_box = QtWidgets.QGroupBox("Control Mode")
        mode_layout = QtWidgets.QGridLayout(mode_box)

        self.vehicle_mode_btn = QtWidgets.QPushButton("Vehicle AWD Mode")
        self.individual_mode_btn = QtWidgets.QPushButton("Individual Wheel Test Mode")

        self.vehicle_mode_btn.setCheckable(True)
        self.individual_mode_btn.setCheckable(True)
        self.vehicle_mode_btn.setChecked(True)

        self.vehicle_mode_btn.setMinimumHeight(45)
        self.individual_mode_btn.setMinimumHeight(45)

        mode_layout.addWidget(self.vehicle_mode_btn, 0, 0)
        mode_layout.addWidget(self.individual_mode_btn, 0, 1)

        main_layout.addWidget(mode_box)

        speed_box = QtWidgets.QGroupBox("Vehicle AWD Speed Settings")
        speed_layout = QtWidgets.QFormLayout(speed_box)

        self.linear = QtWidgets.QDoubleSpinBox()
        self.linear.setRange(0.0, 3000.0)
        self.linear.setValue(300.0)
        self.linear.setSingleStep(100.0)
        self.linear.setSuffix(" cm/min")

        self.angular = QtWidgets.QDoubleSpinBox()
        self.angular.setRange(0.0, 3000.0)
        self.angular.setValue(300.0)
        self.angular.setSingleStep(100.0)
        self.angular.setSuffix(" deg/min")

        self.radius_spin = QtWidgets.QDoubleSpinBox()
        self.radius_spin.setRange(0.3, 5.0)
        self.radius_spin.setValue(self.min_turn_radius_m)
        self.radius_spin.setSingleStep(0.1)
        self.radius_spin.setSuffix(" m")

        self.linear_accel_spin = QtWidgets.QDoubleSpinBox()
        self.linear_accel_spin.setRange(0.02, 2.0)
        self.linear_accel_spin.setValue(self.max_linear_accel_mps2)
        self.linear_accel_spin.setSingleStep(0.05)
        self.linear_accel_spin.setSuffix(" m/s²")

        self.angular_accel_spin = QtWidgets.QDoubleSpinBox()
        self.angular_accel_spin.setRange(0.02, 2.0)
        self.angular_accel_spin.setValue(self.max_angular_accel_rps2)
        self.angular_accel_spin.setSingleStep(0.05)
        self.angular_accel_spin.setSuffix(" rad/s²")

        speed_layout.addRow("Linear speed", self.linear)
        speed_layout.addRow("Steering command", self.angular)
        speed_layout.addRow("Minimum turning radius", self.radius_spin)
        speed_layout.addRow("Linear acceleration limit", self.linear_accel_spin)
        speed_layout.addRow("Angular acceleration limit", self.angular_accel_spin)

        main_layout.addWidget(speed_box)

        drive_box = QtWidgets.QGroupBox("Vehicle Drive Direction")
        drive_layout = QtWidgets.QGridLayout(drive_box)

        self.forward_btn = QtWidgets.QPushButton("Forward")
        self.reverse_btn = QtWidgets.QPushButton("Reverse")
        self.vehicle_stop_btn = QtWidgets.QPushButton("Vehicle STOP")

        self.forward_btn.setCheckable(True)
        self.reverse_btn.setCheckable(True)

        self.forward_btn.setMinimumHeight(52)
        self.reverse_btn.setMinimumHeight(52)
        self.vehicle_stop_btn.setMinimumHeight(52)

        self.vehicle_stop_btn.setStyleSheet(
            "font-size: 16px; font-weight: bold; background-color: #ffd1d1;"
        )

        drive_layout.addWidget(self.forward_btn, 0, 0)
        drive_layout.addWidget(self.vehicle_stop_btn, 0, 1)
        drive_layout.addWidget(self.reverse_btn, 0, 2)

        main_layout.addWidget(drive_box)

        steer_box = QtWidgets.QGroupBox("Vehicle Steering While Moving")
        steer_layout = QtWidgets.QGridLayout(steer_box)

        self.left_btn = QtWidgets.QPushButton("Steer Left")
        self.straight_btn = QtWidgets.QPushButton("Straight")
        self.right_btn = QtWidgets.QPushButton("Steer Right")

        self.left_btn.setCheckable(True)
        self.right_btn.setCheckable(True)
        self.straight_btn.setCheckable(True)
        self.straight_btn.setChecked(True)

        self.left_btn.setMinimumHeight(52)
        self.straight_btn.setMinimumHeight(52)
        self.right_btn.setMinimumHeight(52)

        steer_layout.addWidget(self.left_btn, 0, 0)
        steer_layout.addWidget(self.straight_btn, 0, 1)
        steer_layout.addWidget(self.right_btn, 0, 2)

        main_layout.addWidget(steer_box)

        self.individual_box = QtWidgets.QGroupBox("Individual Wheel Control")
        individual_layout = QtWidgets.QGridLayout(self.individual_box)

        individual_layout.addWidget(QtWidgets.QLabel("Wheel"), 0, 0)
        individual_layout.addWidget(QtWidgets.QLabel("Speed"), 0, 1)
        individual_layout.addWidget(QtWidgets.QLabel("Direction"), 0, 2)

        self.wheel_speed_spins = {}
        self.wheel_direction_boxes = {}

        wheel_rows = [
            ("front_left", "Front Left"),
            ("front_right", "Front Right"),
            ("rear_left", "Rear Left"),
            ("rear_right", "Rear Right"),
        ]

        for row, (key, label) in enumerate(wheel_rows, start=1):
            wheel_label = QtWidgets.QLabel(label)

            speed_spin = QtWidgets.QDoubleSpinBox()
            speed_spin.setRange(0.0, 3000.0)
            speed_spin.setValue(100.0)
            speed_spin.setSingleStep(50.0)
            speed_spin.setSuffix(" cm/min")

            direction_box = QtWidgets.QComboBox()
            direction_box.addItems(["Forward", "Reverse"])

            self.wheel_speed_spins[key] = speed_spin
            self.wheel_direction_boxes[key] = direction_box

            individual_layout.addWidget(wheel_label, row, 0)
            individual_layout.addWidget(speed_spin, row, 1)
            individual_layout.addWidget(direction_box, row, 2)

        self.individual_run_btn = QtWidgets.QPushButton("Run Individual Wheels")
        self.individual_stop_btn = QtWidgets.QPushButton("Stop Individual Wheels")

        self.individual_run_btn.setMinimumHeight(52)
        self.individual_stop_btn.setMinimumHeight(52)

        self.individual_run_btn.setStyleSheet(
            "font-size: 15px; font-weight: bold; background-color: #d7ffd7;"
        )
        self.individual_stop_btn.setStyleSheet(
            "font-size: 15px; font-weight: bold; background-color: #ffd1d1;"
        )

        individual_layout.addWidget(self.individual_run_btn, 5, 0, 1, 1)
        individual_layout.addWidget(self.individual_stop_btn, 5, 1, 1, 2)


        main_layout.addWidget(self.individual_box)

        monitor_box = QtWidgets.QGroupBox("Live Command Monitor")
        monitor_layout = QtWidgets.QFormLayout(monitor_box)

        self.mode_label = QtWidgets.QLabel("Vehicle AWD Mode")
        self.individual_run_label = QtWidgets.QLabel("Individual: STOPPED")
        self.linear_cmd_label = QtWidgets.QLabel("0.000 m/s")
        self.angular_cmd_label = QtWidgets.QLabel("0.000 rad/s")
        self.radius_label = QtWidgets.QLabel("inf")

        monitor_layout.addRow("Current mode", self.mode_label)
        monitor_layout.addRow("Individual status", self.individual_run_label)
        monitor_layout.addRow("Vehicle linear", self.linear_cmd_label)
        monitor_layout.addRow("Vehicle angular", self.angular_cmd_label)
        monitor_layout.addRow("Estimated turn radius", self.radius_label)

        main_layout.addWidget(monitor_box)

        self.status = QtWidgets.QLabel("Ready. Mode: VEHICLE, Drive: STOP, Steering: STRAIGHT")
        self.status.setAlignment(QtCore.Qt.AlignCenter)
        self.status.setStyleSheet("font-size: 14px; font-weight: bold; padding: 8px;")
        main_layout.addWidget(self.status)

    def _connect_signals(self):
        self.vehicle_mode_btn.clicked.connect(self.set_vehicle_mode)
        self.individual_mode_btn.clicked.connect(self.set_individual_mode)

        self.forward_btn.clicked.connect(lambda: self.set_drive_state("forward"))
        self.reverse_btn.clicked.connect(lambda: self.set_drive_state("reverse"))
        self.vehicle_stop_btn.clicked.connect(self.stop_vehicle_mode)

        self.left_btn.clicked.connect(lambda: self.set_steer_state("left"))
        self.straight_btn.clicked.connect(lambda: self.set_steer_state("straight"))
        self.right_btn.clicked.connect(lambda: self.set_steer_state("right"))

        self.individual_run_btn.clicked.connect(self.run_individual_wheels)
        self.individual_stop_btn.clicked.connect(self.stop_individual_wheels)

    def _set_individual_panel_enabled(self, enabled: bool):
        self.individual_box.setEnabled(enabled)

    @staticmethod
    def clamp(value, low, high):
        return max(low, min(high, value))

    @staticmethod
    def rate_limit(target, current, max_delta):
        delta = target - current

        if delta > max_delta:
            return current + max_delta

        if delta < -max_delta:
            return current - max_delta

        return target

    def wheel_cm_min_to_rad_s(self, cm_min: float) -> float:
        mps = cm_min / 100.0 / 60.0
        return mps / self.wheel_radius_m

    def set_vehicle_mode(self):
        self.control_mode = "vehicle"

        self.vehicle_mode_btn.setChecked(True)
        self.individual_mode_btn.setChecked(False)

        self.individual_running = False
        self.individual_run_label.setText("Individual: STOPPED")

        self._set_individual_panel_enabled(False)

        self.node.stop_individual_wheels()
        self.node.switch_to_vehicle_mode()

        self.mode_label.setText("Vehicle AWD Mode")
        self.update_status()

    def set_individual_mode(self):
        self.control_mode = "individual"

        self.vehicle_mode_btn.setChecked(False)
        self.individual_mode_btn.setChecked(True)

        self.stop_vehicle_mode()

        self.individual_running = False
        self.individual_run_label.setText("Individual: STOPPED")

        self.node.stop_vehicle()
        self.node.stop_individual_wheels()
        self.node.switch_to_individual_mode()

        self._set_individual_panel_enabled(True)

        self.mode_label.setText("Individual Wheel Test Mode")
        self.update_status()

    def set_drive_state(self, state: str):
        if self.control_mode != "vehicle":
            return

        if state == "forward":
            self.drive_state = "forward"
            self.forward_btn.setChecked(True)
            self.reverse_btn.setChecked(False)

        elif state == "reverse":
            self.drive_state = "reverse"
            self.forward_btn.setChecked(False)
            self.reverse_btn.setChecked(True)

        self.update_status()

    def stop_vehicle_mode(self):
        self.drive_state = "stop"
        self.steer_state = "straight"

        self.forward_btn.setChecked(False)
        self.reverse_btn.setChecked(False)

        self.left_btn.setChecked(False)
        self.right_btn.setChecked(False)
        self.straight_btn.setChecked(True)

        self.current_linear_mps = 0.0
        self.current_angular_rps = 0.0

        self.node.stop_vehicle()
        self.update_status()

    def set_steer_state(self, state: str):
        if self.control_mode != "vehicle":
            return

        if state == "left":
            self.steer_state = "left"
            self.left_btn.setChecked(True)
            self.straight_btn.setChecked(False)
            self.right_btn.setChecked(False)

        elif state == "right":
            self.steer_state = "right"
            self.left_btn.setChecked(False)
            self.straight_btn.setChecked(False)
            self.right_btn.setChecked(True)

        else:
            self.steer_state = "straight"
            self.left_btn.setChecked(False)
            self.straight_btn.setChecked(True)
            self.right_btn.setChecked(False)

        self.update_status()

    def run_individual_wheels(self):
        if self.control_mode != "individual":
            return

        self.individual_running = True
        self.individual_run_label.setText("Individual: RUNNING")
        self.update_status()

    def stop_individual_wheels(self):
        self.individual_running = False
        self.individual_run_label.setText("Individual: STOPPED")

        self.node.stop_individual_wheels()
        self.update_status()

    def update_status(self):
        self.status.setText(
            f"Mode: {self.control_mode.upper()}, "
            f"Drive: {self.drive_state.upper()}, "
            f"Steering: {self.steer_state.upper()}, "
            f"Individual: {'RUNNING' if self.individual_running else 'STOPPED'}"
        )

    def publish_current_command(self):
        if self.control_mode == "vehicle":
            self.publish_vehicle_command()
        else:
            self.publish_individual_wheel_commands()

        self.update_monitor()

    def publish_vehicle_command(self):
        dt = self.timer_dt

        self.min_turn_radius_m = float(self.radius_spin.value())
        self.max_linear_accel_mps2 = float(self.linear_accel_spin.value())
        self.max_angular_accel_rps2 = float(self.angular_accel_spin.value())

        linear_cm_min = float(self.linear.value())
        steering_deg_min = float(self.angular.value())

        target_linear_mps = 0.0

        if self.drive_state == "forward":
            target_linear_mps = linear_cm_min / 100.0 / 60.0

        elif self.drive_state == "reverse":
            target_linear_mps = -linear_cm_min / 100.0 / 60.0

        user_angular_rps = math.radians(steering_deg_min) / 60.0
        target_angular_rps = 0.0

        if self.steer_state == "left":
            target_angular_rps = user_angular_rps

        elif self.steer_state == "right":
            target_angular_rps = -user_angular_rps

        abs_v = abs(target_linear_mps)

        if abs_v > 0.001:
            max_allowed_w = abs_v / self.min_turn_radius_m
            target_angular_rps = self.clamp(target_angular_rps, -max_allowed_w, max_allowed_w)
        else:
            target_angular_rps = self.clamp(
                target_angular_rps,
                -self.max_pivot_angular_rps,
                self.max_pivot_angular_rps
            )

        max_dv = self.max_linear_accel_mps2 * dt
        max_dw = self.max_angular_accel_rps2 * dt

        self.current_linear_mps = self.rate_limit(target_linear_mps, self.current_linear_mps, max_dv)
        self.current_angular_rps = self.rate_limit(target_angular_rps, self.current_angular_rps, max_dw)

        self.node.publish_vehicle(self.current_linear_mps, self.current_angular_rps)

    def publish_individual_wheel_commands(self):
        self.current_linear_mps = 0.0
        self.current_angular_rps = 0.0

        if not self.individual_running:
            self.node.stop_individual_wheels()
            return

        commands = {}

        for wheel_name, speed_spin in self.wheel_speed_spins.items():
            speed_cm_min = float(speed_spin.value())
            direction_text = self.wheel_direction_boxes[wheel_name].currentText()

            wheel_rad_s = self.wheel_cm_min_to_rad_s(speed_cm_min)

            if direction_text == "Reverse":
                wheel_rad_s = -wheel_rad_s

            commands[wheel_name] = wheel_rad_s

        self.node.publish_all_wheels(commands)

    def update_monitor(self):
        self.linear_cmd_label.setText(f"{self.current_linear_mps:.4f} m/s")
        self.angular_cmd_label.setText(f"{self.current_angular_rps:.4f} rad/s")

        if abs(self.current_angular_rps) > 0.001:
            radius = abs(self.current_linear_mps / self.current_angular_rps)
            self.radius_label.setText(f"{radius:.2f} m")
        else:
            self.radius_label.setText("inf")

    def closeEvent(self, event):
        self.node.stop_vehicle()
        self.node.stop_individual_wheels()
        event.accept()


def main():
    rclpy.init()

    node = FourWheelTeleopNode()

    executor = MultiThreadedExecutor()
    executor.add_node(node)

    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    app = QtWidgets.QApplication(sys.argv)

    win = MainWindow(node)
    win.show()

    try:
        code = app.exec_()
    finally:
        node.stop_vehicle()
        node.stop_individual_wheels()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()

    sys.exit(code)


if __name__ == "__main__":
    main()