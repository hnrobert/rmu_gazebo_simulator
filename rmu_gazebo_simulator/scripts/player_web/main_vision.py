# Copyright 2021 Zhenpeng Ge
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.


# =====================================================================  libs   ==========================================

# ==========================================
#    flask
# ==========================================
import base64
import logging
import sys
import threading
from threading import Lock

import cv2
import numpy as np

# ==========================================
#   packages for ros
# ==========================================
import rclpy
from engineio.payload import Payload
from flask import Flask, render_template, request
from flask_cors import CORS
from flask_socketio import Namespace, SocketIO, emit
from rclpy.qos import QoSProfile, QoSReliabilityPolicy

# ==========================================
#    ros functions
# ==========================================
from ros_handler import (
    publish_chassis_cmd_msg,
    publish_gimbal_cmd_msg,
    publish_shoot_cmd_msg,
)
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Bool  # 【新增】用于自瞄激活话题
from vision_interfaces.msg import AutoAim

from rmoss_interfaces.msg import (
    ChassisCmd,
    Gimbal,
    GimbalCmd,
    RfidStatus,
    RfidStatusArray,
    RobotStatus,
    ShootCmd,
)
from rmoss_interfaces.srv import ExchangeAmmon

# ==========================================
#    robot list
# ==========================================
robot_names = ["red_standard_robot1", "blue_standard_robot1"]
chosen_robot_dict = {}
node = None

# ==========================================
#    用于调试
# ==========================================
counter = 0
start_time = 0

# ==========================================
#    config
# ==========================================
async_mode = "threading"
Payload.max_decode_packets = 10000
app = Flask(__name__)
app.config["SECRET_KEY"] = "secret!"
CORS(app)
socketio = SocketIO(app, async_mode=async_mode)
info_thread = None
thread_lock = Lock()
log = logging.getLogger("werkzeug")
log.setLevel(logging.ERROR)
lock = threading.Lock()


# =====================================================================  Classes   ==========================================
# ==========================================
#    handle each robot player
# ==========================================
class RobotSocketHandler(Namespace):
    def __init__(self, namespace):
        super().__init__(namespace=namespace)
        self.robot_name = namespace[1:]
        print("self.robot_name:" + self.robot_name)
        # self.node = None
        self.info_thread = None

        # ==========================================
        #   some states
        # ==========================================
        self.counter = 0
        self.start_time = 0
        self.gimbal_pitch = 0.0
        self.gimbal_yaw = 0.0
        self.speed = 1.0
        self.yaw_upper_bound = 1.37
        self.yaw_lower_bound = -1.37
        self.pitch_upper_bound = 1.1
        self.pitch_lower_bound = -0.9
        self.rfid_status = RfidStatus()
        self.auto_aim_cmd = AutoAim()
        self.rfid_status.robot_name = self.robot_name
        self.supply_active = False

        # ==========================================
        #   srv
        # ==========================================
        self.ammo_exchange_client = node.create_client(ExchangeAmmon, "/exchange_ammo")

        # ==========================================
        #   pubs
        # ==========================================
        self.chassis_cmd_pub = node.create_publisher(
            ChassisCmd, "/%s/robot_base/chassis_cmd" % (robot_name), 10
        )
        self.gimbal_cmd_pub = node.create_publisher(
            GimbalCmd, "/%s/robot_base/gimbal_cmd" % (robot_name), 10
        )
        self.shoot_cmd_pub = node.create_publisher(
            ShootCmd, "/%s/robot_base/shoot_cmd" % (robot_name), 10
        )
        # 【新增】自瞄激活发布器 - 用于步兵右键激活功能
        self.auto_aim_activate_pub = node.create_publisher(
            Bool, "/%s/auto_aim_activate" % (robot_name), 10
        )
        self.last_auto_aim_state = False  # 缓存上次状态，避免重复发布
        # ==========================================
        #   subs
        # ==========================================
        qos_profile = QoSProfile(depth=10)
        qos_profile.reliability = QoSReliabilityPolicy.BEST_EFFORT
        self.rfid_status_sub = node.create_subscription(
            RfidStatusArray,
            "/referee_system/rfid_info",
            self.rfid_status_callback,
            10,
        )
        self.auto_aim_cmd_sub = node.create_subscription(
            AutoAim,
            "/%s/auto_aim_cmd" % (robot_name),
            self.auto_aim_callback,
            qos_profile,
        )
        # Subscribe to gimbal state to get actual gimbal angles
        self.gimbal_state_sub = node.create_subscription(
            Gimbal,
            "/%s/robot_base/gimbal_state" % (robot_name),
            self.gimbal_state_callback,
            10,
        )
        self.actual_gimbal_yaw = 0.0  # Actual gimbal yaw from sensor (continuous)
        
        # Subscribe to joint states to get gimbal_yaw_odom_joint angle
        # This is needed to convert aim_yaw from gimbal_pitch_odom frame to world frame
        self.joint_state_sub = node.create_subscription(
            JointState,
            "/%s/joint_states" % (robot_name),
            self.joint_state_callback,
            10,
        )
        self.gimbal_yaw_odom_joint = 0.0  # Rotation of gimbal_pitch_odom relative to world

    def rfid_status_callback(self, message):
        for status in message.robot_rfid_status:
            if status.robot_name == self.robot_name:
                if status.supplier_area_is_triggered is True:
                    self.rfid_status.supplier_area_is_triggered = True
                else:
                    self.rfid_status.supplier_area_is_triggered = False
                if status.center_area_is_triggered is True:
                    self.rfid_status.center_area_is_triggered = True
                else:
                    self.rfid_status.center_area_is_triggered = False

    def auto_aim_callback(self, message):
        self.auto_aim_cmd = message

    def gimbal_state_callback(self, message):
        old_yaw = self.actual_gimbal_yaw
        self.actual_gimbal_yaw = message.yaw
        # DEBUG: Print when value changes significantly
        if abs(message.yaw - old_yaw) > 0.1:
            import math
            print(f"[GIMBAL_STATE] actual_yaw: {math.degrees(old_yaw):.1f}° -> {math.degrees(message.yaw):.1f}°")

    def joint_state_callback(self, message):
        # Find gimbal_yaw_odom_joint in joint states
        try:
            idx = message.name.index('gimbal_yaw_odom_joint')
            new_val = message.position[idx]
            # DEBUG: Print when value changes significantly
            if abs(new_val - self.gimbal_yaw_odom_joint) > 0.1:
                import math
                print(f"[JOINT_STATE] odom_joint: {math.degrees(self.gimbal_yaw_odom_joint):.1f}° -> {math.degrees(new_val):.1f}°")
            self.gimbal_yaw_odom_joint = new_val
        except ValueError:
            pass  # Joint not found in this message

    def on_exchange(self, message):
        ammo_request = message.get("ammo_request", 0)
        req = ExchangeAmmon.Request()
        req.robot_name = self.robot_name
        req.ammo_amount = ammo_request
        future = self.ammo_exchange_client.call_async(req)
        future.add_done_callback(self.exchange_callback)

    def exchange_callback(self, future):
        with lock:
            try:
                response = future.result()
                if response.success:
                    print("Exchange ammo request sent successfully")
                else:
                    print("Failed to exchange ammo: " + response.message)
            except Exception as e:
                print(f"Service call failed: {e!r}")

    def on_connect(self):
        global info_thread, node, robot_names, chosen_robot_dict
        chosen_robot_dict[self.robot_name] = True
        with thread_lock:
            if info_thread is None:
                info_thread = socketio.start_background_task(
                    ros_info_thread, node, robot_name
                )

    def on_control(self, message):
        chassis_x = 0.0
        chassis_y = 0.0
        shoot = False
        autoAim = False
        if message["w"]:
            chassis_x = chassis_x + 1 * self.speed
        if message["s"]:
            chassis_x = chassis_x - 1 * self.speed
        if message["a"]:
            chassis_y = chassis_y + 1 * self.speed
        if message["d"]:
            chassis_y = chassis_y - 1 * self.speed
        if message["q"]:
            self.speed = min((self.speed + 1), 5.0)
        if message["e"]:
            self.speed = max((self.speed - 1), 1.0)
        if message["shoot"]:
            shoot = True
        if message["autoAim"]:
            autoAim = True
        
        # 【新增】发布自瞄激活状态（仅当状态变化时发布）
        if autoAim != self.last_auto_aim_state:
            activate_msg = Bool()
            activate_msg.data = autoAim
            self.auto_aim_activate_pub.publish(activate_msg)
            self.last_auto_aim_state = autoAim
            print(f"[AUTO_AIM_ACTIVATE] 发布激活状态: {autoAim}")
        
        if message["o"]:
            if self.rfid_status.supplier_area_is_triggered is True:
                self.supply_active = True
                emit("supply", {"value": "active"}, namespace="/" + self.robot_name)
        print("message['movementX']:", message["movementX"])
        print("message['movementY']:", message["movementY"])

        # if message['movementX']>=0.0125:
        #     movement_yaw=0.0125
        # elif message['movementX']<=-0.0125:
        #     movement_yaw=-0.0125
        # else:
        #     movement_yaw = message['movementX']
        movement_yaw = message["movementX"]

        # if message['movementY']>=0.0125 :
        #     movement_pitch=0.0125
        # elif message['movementY']<=-0.0125:
        #     movement_pitch=-0.0125
        # else:
        #     movement_pitch = message['movementY']
        movement_pitch = message["movementY"]

        # ==========================================
        #   自瞄控制设置和限制yaw和pitch的范围
        # ==========================================
        # print("self.gimbal_yaw: ",self.gimbal_yaw)
        if autoAim and self.auto_aim_cmd.tracking:
            # Auto-aim mode: aim_pitch and aim_yaw from projectile_motion
            #
            # 【坐标系分析 - 修复版】
            # 
            # 修改后的 projectile_motion：
            #   1. target 消息在 odom 坐标系（固定，不随云台旋转）
            #   2. 目标位置被完整转换到 gimbal_pitch 坐标系（包括旋转）
            #   3. aim_yaw = atan2(y, x) 是目标相对于云台当前方向的角度
            #
            # 这意味着：
            #   - 当云台对准目标时，aim_yaw ≈ 0
            #   - aim_yaw 是需要调整的角度误差
            #
            # gimbal_controller 期望：相对于底盘的目标角度
            # 计算公式：target_yaw = actual_gimbal_yaw + aim_yaw
            
            import math
            
            # Set pitch directly (with limits)
            self.gimbal_pitch = max(min(self.auto_aim_cmd.aim_pitch, self.pitch_upper_bound), self.pitch_lower_bound)
            
            # aim_yaw 是目标相对于云台当前方向的角度误差
            aim_yaw_error = self.auto_aim_cmd.aim_yaw
            
            # 目标云台角度 = 当前云台角度 + 角度误差
            target_yaw = self.actual_gimbal_yaw + aim_yaw_error
            
            # DEBUG: Print detailed info
            print(f"[AUTO_AIM] aim_error={math.degrees(aim_yaw_error):.1f}°, "
                  f"actual_gimbal={math.degrees(self.actual_gimbal_yaw):.1f}°, "
                  f"target={math.degrees(target_yaw):.1f}°, "
                  f"pitch={math.degrees(self.gimbal_pitch):.1f}°")
            
            # Use the target as gimbal command
            self.gimbal_yaw = target_yaw
            
            if self.auto_aim_cmd.fire:
                shoot = True
            # Set movement to 0 since we're using auto-aim control
            movement_pitch = 0
            movement_yaw = 0
        elif autoAim and not self.auto_aim_cmd.tracking:
            movement_pitch = 0
            movement_yaw = 0
            # Sync gimbal_yaw with actual when not tracking to avoid jumps
            self.gimbal_yaw = self.actual_gimbal_yaw
            # print("auto_aim holding but not tracking")
        else:
            if movement_pitch <= 0:
                self.gimbal_pitch = max(
                    self.gimbal_pitch + movement_pitch, self.pitch_lower_bound
                )
            else:
                self.gimbal_pitch = min(
                    self.gimbal_pitch + movement_pitch, self.pitch_upper_bound
                )

        self.gimbal_yaw = self.gimbal_yaw + movement_yaw

        # ==========================================
        #   发送指令
        # ==========================================
        send_instruction(
            chassis_x,
            chassis_y,
            self.gimbal_pitch,
            self.gimbal_yaw,
            shoot,
            autoAim,
            self.shoot_cmd_pub,
            self.chassis_cmd_pub,
            self.gimbal_cmd_pub,
        )

    def on_default_error_handler(self, e):
        print("======================= ERROR =======================")
        print(e)
        print(request.event["message"])
        print(request.event["args"])
        print("=====================================================")

    def on_disconnect(self):
        # print['1']
        chosen_robot_dict[self.robot_name] = False
        print(chosen_robot_dict)


class BaseSocketHandler(Namespace):
    # ==========================================
    #    连接事件
    # ==========================================
    def on_connect(self):
        emit("robot_names", {"list": robot_names, "chosen": chosen_robot_dict})

    # ==========================================
    #    延迟
    # ==========================================
    def on_ping(self):
        emit("pong")

    # ==========================================
    #    错误处理
    # ==========================================
    def on_default_error_handler(self, e):
        print("======================= ERROR =======================")
        print(e)
        print(request.event["message"])
        print(request.event["args"])
        print("=====================================================")


# =============================================================================================================================

# =====================================================================  functions   ==========================================


# ==========================================
#    发送控制指令
# ==========================================
def send_instruction(
    chassis_x,
    chassis_y,
    gimbal_pitch,
    gimbal_yaw,
    shoot,
    autoAim,
    shoot_cmd_pub,
    chassis_cmd_pub,
    gimbal_cmd_pub,
):
    if shoot:
        publish_shoot_cmd_msg(shoot_cmd_pub, 1, 20.0)
    publish_chassis_cmd_msg(chassis_cmd_pub, chassis_x, chassis_y, 0.0)
    publish_gimbal_cmd_msg(gimbal_cmd_pub, gimbal_pitch, gimbal_yaw)


# ==========================================
#       重置血量
# ==========================================
# def reset_hp():
#     publish_reset_cmd_msg(reset_cmd_pub)


# ==========================================
#    发送血量、弹药量、图像数据给前端的线程
# ==========================================
def send_img_callback(robot_name):
    def func(msg: Image):
        # ==========================================
        #   发送帧率代码计算
        #
        # global counter, start_time
        # if start_time == 0 or time.time() - start_time >1:
        #     print(counter)
        #     counter = 0
        #     start_time = time.time()
        # counter = counter + 1
        # ==========================================
        # print('send')
        np_img = np.reshape(msg.data, (msg.height, msg.width, 3)).astype(np.uint8)
        img = cv2.cvtColor(np_img, cv2.COLOR_RGB2BGR)
        image = cv2.imencode(".jpg", img)[1]
        image_code = str(base64.b64encode(image))[2:-1]
        socketio.emit("image", {"img": image_code}, namespace="/" + robot_name)

    return func


# ==========================================
#    发送血量、弹药量、图像数据给前端
# ==========================================
def send_refere_info_callback(robot_name):
    global BLUE_HP, RED_HP, ATTACK_INFO

    def func(message):
        socketio.emit("hp", {"value": message.remain_hp}, namespace="/" + robot_name)
        # if kind == BLUE_HP:
        #     socketio.emit('blue_hp', {'value': message.remain_hp}, namespace='/'+robot_name)
        # elif kind == RED_HP:
        #     socketio.emit('red_hp', {'value': message.remain_hp}, namespace='/'+robot_name)
        # else:
        #     socketio.emit('attack', {'value': message.remain_hp}, namespace='/'+robot_name)

    return func


# ==========================================
#    信息发送线程
# ==========================================
def ros_info_thread(node, robot_name):
    global BLUE_HP, RED_HP, ATTACK_INFO
    for robot_name in robot_names:
        node.create_subscription(
            Image,
            "/%s/front_industrial_camera/image" % (robot_name),
            send_img_callback(robot_name),
            45,
        )
        node.create_subscription(
            RobotStatus,
            "/referee_system/%s/robot_status" % (robot_name),
            send_refere_info_callback(robot_name),
            10,
        )
    rclpy.spin(node)
    node.destroy_node()


# ==========================================
#    返回页面
# ==========================================
@app.route("/")
def index():
    return render_template("index.html", async_mode=socketio.async_mode)


# ============================================================================================================================
# =====================================================================  others   ============================================


# ==========================================
#    init node
# ==========================================
rclpy.init()
node = rclpy.create_node("player_web")

# ==========================================
#    init namespace class
# ==========================================
socketio.on_namespace(BaseSocketHandler("/"))
for robot_name in robot_names:
    print("robot_name:" + robot_name)
    socketio.on_namespace(RobotSocketHandler("/" + robot_name))
# reset_cmd_pub = node.create_publisher(Int32, '/referee_system/reset', 10)

if __name__ == "__main__":
    port = 5000
    if len(sys.argv) == 3:
        robot_name = str(sys.argv[1])
        port = int(sys.argv[2])
    socketio.run(app, host="0.0.0.0")
