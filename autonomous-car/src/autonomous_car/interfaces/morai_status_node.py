import math

import rclpy
from morai_ros2_msgs.msg import EgoVehicleStatus
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from autonomous_car.domain import EgoState, Point2D


def from_ros(message: EgoVehicleStatus) -> EgoState:
    return EgoState(
        position=Point2D(message.position.x, message.position.y),
        velocity_x_mps=message.velocity.x,
        velocity_y_mps=message.velocity.y,
        heading_deg=message.heading,
        steering_rad=message.front_steer_angle,
    )


class MoraiStatusNode(Node):
    def __init__(self) -> None:
        super().__init__("morai_status_reader")
        self._latest: EgoState | None = None
        self.create_subscription(EgoVehicleStatus, "/Ego_topic", self._on_ego, 10)
        self.create_timer(0.5, self._print_status)
        self.get_logger().info("Waiting for MORAI data on /Ego_topic")

    def _on_ego(self, message: EgoVehicleStatus) -> None:
        self._latest = from_ros(message)

    def _print_status(self) -> None:
        if self._latest is None:
            self.get_logger().warning("No /Ego_topic message received yet")
            return
        state = self._latest
        self.get_logger().info(
            f"position=({state.position.x:.2f}, {state.position.y:.2f}) m, "
            f"speed={state.speed_mps:.2f} m/s, heading={state.heading_deg:.2f} deg, "
            f"steering={math.degrees(state.steering_rad):.2f} deg"
        )


def main() -> None:
    rclpy.init()
    node = MoraiStatusNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
