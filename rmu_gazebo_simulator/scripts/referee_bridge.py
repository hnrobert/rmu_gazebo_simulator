#!/usr/bin/env python3
# Bridge node that converts simulator referee topics (rmoss_interfaces)
# to pb_rm_interfaces topics expected by pb2025_sentry_behavior.

import time

import rclpy
from rclpy.node import Node

from rmoss_interfaces.msg import RefereeCmd, RfidStatusArray
from rmoss_interfaces.msg import RobotStatus as RmossRobotStatus

from pb_rm_interfaces.msg import GameStatus as PbGameStatus
from pb_rm_interfaces.msg import RobotStatus as PbRobotStatus
from pb_rm_interfaces.msg import RfidStatus as PbRfidStatus


class RefereeBridge(Node):
    def __init__(self):
        super().__init__("referee_bridge")

        # Parameters
        self.declare_parameter("robot_name", "red_standard_robot1")
        self.declare_parameter("total_game_time", 420)
        self.robot_name = self.get_parameter("robot_name").value
        self.total_game_time = self.get_parameter("total_game_time").value

        # Internal state — game
        # Default to RUNNING for simulation (behavior tree requires game_progress=4)
        # Will be updated if/when actual referee commands are received
        self.game_progress = PbGameStatus.RUNNING
        self.game_timer_running = True
        self.game_elapsed = 0.0
        self.game_start_stamp = time.time()
        self.received_referee_cmd = False
        self.receiving_robot_status = False

        # Internal state — last-known robot & rfid status (with defaults)
        self.last_robot_status = PbRobotStatus()
        self.last_robot_status.current_hp = 500
        self.last_robot_status.maximum_hp = 500
        self.last_robot_status.projectile_allowance_17mm = 100
        self.last_robot_status.shooter_barrel_heat_limit = 400
        self.last_robot_status.shooter_barrel_cooling_value = 40
        self.last_rfid_status = PbRfidStatus()

        # --- Publishers (pb_rm_interfaces) ---
        # Publish under the robot's namespace to match behavior tree subscriptions
        ns = f"/{self.robot_name}" if self.robot_name else ""
        self.game_status_pub = self.create_publisher(
            PbGameStatus, f"{ns}/referee/game_status", 10
        )
        self.robot_status_pub = self.create_publisher(
            PbRobotStatus, f"{ns}/referee/robot_status", 10
        )
        self.rfid_status_pub = self.create_publisher(
            PbRfidStatus, f"{ns}/referee/rfid_status", 10
        )

        # --- Subscribers (rmoss_interfaces / simulator) ---
        self.create_subscription(
            RefereeCmd, "/referee_system/referee_cmd",
            self.referee_cmd_cb, 10
        )
        self.create_subscription(
            RmossRobotStatus,
            f"/referee_system/{self.robot_name}/robot_status",
            self.robot_status_cb, 10
        )
        self.create_subscription(
            RfidStatusArray, "/referee_system/rfid_info",
            self.rfid_status_cb, 10
        )

        # Publish all bridge topics at 2 Hz
        self.create_timer(0.5, self.publish_all)

        self.get_logger().info(
            f"Referee bridge started for robot '{self.robot_name}', "
            f"publishing {ns}/referee/game_status, {ns}/referee/robot_status, {ns}/referee/rfid_status"
        )

    # ---- Callbacks ----

    def referee_cmd_cb(self, msg: RefereeCmd):
        self.received_referee_cmd = True
        if msg.cmd == msg.PREPARATION:
            self.game_progress = PbGameStatus.PREPARATION
            self.game_timer_running = False
            self.game_elapsed = 0.0
            self.game_start_stamp = None
        elif msg.cmd == msg.SELF_CHECKING:
            self.game_progress = PbGameStatus.SELF_CHECKING
            self.game_timer_running = False
            self.game_elapsed = 0.0
            self.game_start_stamp = None
        elif msg.cmd == msg.START_GAME:
            self.game_progress = PbGameStatus.RUNNING
            self.game_timer_running = True
            self.game_start_stamp = time.time() - self.game_elapsed
        elif msg.cmd == msg.STOP_GAME:
            self.game_progress = PbGameStatus.GAME_OVER
            if self.game_timer_running and self.game_start_stamp is not None:
                self.game_elapsed = time.time() - self.game_start_stamp
            self.game_timer_running = False
        self.get_logger().info(
            f"Referee cmd={msg.cmd} -> game_progress={self.game_progress}"
        )

    def robot_status_cb(self, msg: RmossRobotStatus):
        # If we receive robot_status but never got a referee_cmd,
        # the game was already started before this bridge launched.
        if not self.received_referee_cmd and not self.receiving_robot_status:
            self.receiving_robot_status = True
            self.game_progress = PbGameStatus.RUNNING
            self.game_timer_running = True
            self.game_start_stamp = time.time()
            self.get_logger().info(
                "Auto-detected game RUNNING (robot_status received without prior referee_cmd)"
            )

        # Update last-known robot status
        self.last_robot_status.current_hp = max(0, msg.remain_hp)
        self.last_robot_status.maximum_hp = max(0, msg.max_hp)
        self.last_robot_status.projectile_allowance_17mm = max(
            0, msg.total_projectiles - msg.used_projectiles
        )

    def rfid_status_cb(self, msg: RfidStatusArray):
        for rfid in msg.robot_rfid_status:
            if self.robot_name in rfid.robot_name:
                self.last_rfid_status.friendly_supply_zone_non_exchange = (
                    rfid.supplier_area_is_triggered
                )
                self.last_rfid_status.center_gain_point = (
                    rfid.center_area_is_triggered
                )
                break

    def publish_all(self):
        # Game status
        game_msg = PbGameStatus()
        game_msg.game_progress = self.game_progress
        if self.game_timer_running and self.game_start_stamp is not None:
            elapsed = int(time.time() - self.game_start_stamp)
        else:
            elapsed = int(self.game_elapsed)
        game_msg.stage_remain_time = max(0, self.total_game_time - elapsed)
        self.game_status_pub.publish(game_msg)

        # Robot status (always publish last-known or defaults)
        self.robot_status_pub.publish(self.last_robot_status)

        # RFID status (always publish last-known or defaults)
        self.rfid_status_pub.publish(self.last_rfid_status)


def main(args=None):
    rclpy.init(args=args)
    node = RefereeBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
