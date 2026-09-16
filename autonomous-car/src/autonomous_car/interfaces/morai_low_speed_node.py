import time

import rclpy
from morai_ros2_msgs.msg import CtrlCmd, EgoVehicleStatus
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from autonomous_car.control.safety import LowSpeedController


class MoraiLowSpeedNode(Node):
    """Drive straight at low speed, then apply a full stop command."""

    def __init__(self) -> None:
        super().__init__("morai_low_speed_controller")
        self.declare_parameter("target_speed_mps", 1.0)
        self.declare_parameter("drive_seconds", 5.0)
        self.declare_parameter("status_timeout_seconds", 0.25)

        target = float(self.get_parameter("target_speed_mps").value)
        if not 0.0 < target <= 2.0:
            raise ValueError("target_speed_mps must be greater than 0 and at most 2")
        self._controller = LowSpeedController(target_speed_mps=target)
        self._drive_seconds = float(self.get_parameter("drive_seconds").value)
        self._status_timeout = float(self.get_parameter("status_timeout_seconds").value)
        self._publisher = self.create_publisher(CtrlCmd, "/ctrl_cmd", 10)
        self.create_subscription(EgoVehicleStatus, "/Ego_topic", self._on_status, 10)
        self.create_timer(0.05, self._control_tick)
        self._last_status_time: float | None = None
        self._speed_mps = 0.0
        self._drive_started: float | None = None
        self._stop_started: float | None = None
        self._done = False
        self.get_logger().info(
            f"Waiting for /Ego_topic; then drive straight at {target:.1f} m/s "
            f"for {self._drive_seconds:.1f} s"
        )

    def _on_status(self, message: EgoVehicleStatus) -> None:
        self._speed_mps = (message.velocity.x**2 + message.velocity.y**2) ** 0.5
        self._last_status_time = time.monotonic()

    def _publish(self, throttle: float, brake: float, steering: float) -> None:
        message = CtrlCmd()
        message.longl_cmd_type = 1  # direct acceleration/brake command
        message.accel = throttle
        message.brake = brake
        message.front_steer = steering
        message.rear_steer = 0.0
        self._publisher.publish(message)

    def _control_tick(self) -> None:
        now = time.monotonic()
        if self._last_status_time is None or now - self._last_status_time > self._status_timeout:
            self._publish(0.0, 1.0, 0.0)
            return

        if self._drive_started is None:
            self._drive_started = now
            self.get_logger().info("Fresh MORAI status received; low-speed control started")

        if now - self._drive_started < self._drive_seconds:
            command = self._controller.command(self._speed_mps)
            self._publish(command.throttle, command.brake, command.steering_rad)
            return

        self._publish(0.0, 1.0, 0.0)
        if self._stop_started is None:
            self._stop_started = now
            self.get_logger().info("Drive interval complete; applying stop command")
        elif now - self._stop_started >= 2.0:
            self._done = True

    @property
    def done(self) -> bool:
        return self._done

    def emergency_stop(self) -> None:
        for _ in range(5):
            self._publish(0.0, 1.0, 0.0)


def main() -> None:
    rclpy.init()
    node = MoraiLowSpeedNode()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.emergency_stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
