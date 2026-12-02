#!/usr/bin/env python3
# -*-coding:utf8-*-
# This file controls a single robotic arm node and handles the movement of the robotic arm with a gripper.
import rclpy
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Empty
from piper.command_guard import CommandGuard
from piper.can_diagnostics import FeedbackMonitor
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from piper.sdk_backend import ERR_FIELDS, create_backend, fresh
import time
import threading
import argparse
import math
from piper_msgs.msg import PiperStatusMsg, PosCmd
from piper_msgs.srv import Enable
from geometry_msgs.msg import Pose, PoseStamped
from scipy.spatial.transform import Rotation as R  # For Euler angle to quaternion conversion
from builtin_interfaces.msg import Time

class PiperRosNode(Node):
    """ROS2 node for the robotic arm"""

    def __init__(self) -> None:
        super().__init__('piper_ctrl_single_node')
        # ROS parameters
        self.declare_parameter('can_port', 'can0')
        self.declare_parameter('auto_enable', False)
        self.declare_parameter('gripper_exist', True)
        self.declare_parameter('gripper_val_mutiple', 1)
        self.declare_parameter('require_hardware_feedback', False)
        # 'pyagxarm' (default) or 'piper_sdk' (previous SDK, kept as fallback).
        self.declare_parameter('sdk_backend', 'pyagxarm')
        # pyAgxArm firmware profile; S-V1.8-6 resolves to v183.
        self.declare_parameter('agx_firmware', 'v183')
        self.sdk_backend = self.get_parameter('sdk_backend').value
        self.agx_firmware = self.get_parameter('agx_firmware').value
        self.guarded = self.get_parameter('require_hardware_feedback').value

        self.can_port = self.get_parameter('can_port').get_parameter_value().string_value
        self.auto_enable = self.get_parameter('auto_enable').get_parameter_value().bool_value
        self.gripper_exist = self.get_parameter('gripper_exist').get_parameter_value().bool_value
        self.gripper_val_mutiple = self.get_parameter('gripper_val_mutiple').get_parameter_value().integer_value
        self.gripper_val_mutiple = max(0, min(self.gripper_val_mutiple, 10))

        self.get_logger().info(f"can_port is {self.can_port}")
        self.get_logger().info(f"auto_enable is {self.auto_enable}")
        self.get_logger().info(f"gripper_exist is {self.gripper_exist}")
        self.get_logger().info(f"gripper_val_mutiple is {self.gripper_val_mutiple}")
        self.get_logger().info(f"sdk_backend is {self.sdk_backend}")
        # Publishers
        self.joint_pub = self.create_publisher(JointState, 'joint_states_single', 1)
        self.joint_feedback_pub = self.create_publisher(JointState, 'joint_states_feedback', 1)
        self.joint_ctrl_pub = self.create_publisher(JointState, 'joint_ctrl', 1)
        self.arm_status_pub = self.create_publisher(PiperStatusMsg, 'arm_status', 1)
        self.end_pose_pub = self.create_publisher(Pose, 'end_pose', 1)
        self.end_pose_stamped_pub = self.create_publisher(PoseStamped, 'end_pose_stamped', 1)
        # Polling enable service runs separately so stop/watchdog callbacks cannot be starved.
        self.can_command_lock = threading.RLock()
        self.service_group = MutuallyExclusiveCallbackGroup()
        self.motor_srv = self.create_service(Enable, 'enable_srv', self.handle_enable_service,
                                             callback_group=self.service_group)
        # Joint
        self.joint_states = JointState()
        self.joint_states.name = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6', 'gripper']
        self.joint_states.position = [0.0] * 7
        self.joint_states.velocity = [0.0] * 7
        self.joint_states.effort = [0.0] * 7

        self.joint_states_feedback = JointState()
        self.joint_states_feedback.name = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6', 'gripper']
        self.joint_states_feedback.position = [0.0] * 7
        self.joint_states_feedback.velocity = [0.0] * 7
        self.joint_states_feedback.effort = [0.0] * 7
        # Joint ctrl
        self.joint_ctrl = JointState()
        self.joint_ctrl.name = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6', 'gripper']
        self.joint_ctrl.position = [0.0] * 7
        self.joint_ctrl.velocity = [0.0] * 7
        self.joint_ctrl.effort = [0.0] * 7
        # Enable flag
        self.__enable_flag = False
        # Create piper class and open CAN interface
        self.arm = create_backend(self.sdk_backend, self.can_port, self.gripper_exist,
                                  self.agx_firmware, self.get_logger())
        self.arm.connect()

        self.guard = CommandGuard(self.gripper_exist)
        # CAN feedback health on /diagnostics (1 Hz): rate/age, firmware error bits, guard.
        self.feedback_monitor = FeedbackMonitor(self.can_port, ERR_FIELDS)
        # Firmware/profile check retried after feedback flows (connect() is too early).
        self.firmware_attempts = 0
        self.firmware_next_try = 0.0
        self.firmware_thread = None
        self.diag_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.create_timer(1.0, self.publish_diagnostics)
        if self.guarded:
            self.create_subscription(JointState, '/joint_states', self.measured_callback, 1)
            self.create_subscription(Bool, '/piper/hardware_ready', self.ready_callback, 1)
            self.create_subscription(Bool, '/piper/teaching', self.teaching_callback, 1)
            self.create_subscription(Empty, '/piper/stop', self.stop_callback, 1)
            self.create_timer(0.05, self.command_watchdog)

        # Start subscription thread
        self.create_subscription(PosCmd, 'pos_cmd', self.pos_callback, 1)
        self.create_subscription(JointState, 'joint_ctrl_single', self.joint_callback, 1)
        self.create_subscription(Bool, 'enable_flag', self.enable_callback, 1)

        # Daemon: after executor shutdown the ROS rate never fires again.
        self.publisher_thread = threading.Thread(target=self.publish_thread, daemon=True)
        self.publisher_thread.start()

    def destroy_node(self):
        # pyAgxArm reader/monitor threads are non-daemon; without this the process never exits.
        try:
            self.arm.close()
        except Exception as exc:
            self.get_logger().error(f'CAN backend close failed: {exc}')
        return super().destroy_node()

    def GetEnableFlag(self):
        return self.__enable_flag

    def publish_thread(self):
        """Publish messages from the robotic arm
        """
        rate = self.create_rate(200)  # 200 Hz
        enable_flag = False
        # Set timeout (seconds)
        timeout = 5
        # Record the time before entering the loop
        start_time = time.time()
        elapsed_time_flag = False
        while rclpy.ok():
            if(self.auto_enable):
                while not (enable_flag):
                    elapsed_time = time.time() - start_time
                    self.get_logger().info("--------------------")
                    enable_flag = all(self.arm.motors_enabled())
                    self.get_logger().info(f"Enable status:{enable_flag}")
                    self.arm.enable()
                    self.set_gripper_enabled(True)
                    if(enable_flag):
                        self.__enable_flag = True
                    self.get_logger().info("--------------------")
                    # Check if the timeout has been exceeded
                    if elapsed_time > timeout:
                        self.get_logger().info("Timeout....")
                        elapsed_time_flag = True
                        enable_flag = True
                        break
                    time.sleep(1)
                    pass
            if(elapsed_time_flag):
                self.get_logger().info("Automatic enable timeout, exiting program")
                rclpy.shutdown()

            if self.arm.is_ok():
                try:
                    self.PublishArmState()
                    self.PublishArmJointAndGripper()
                    self.PublishArmCtrlAndGripper()
                    self.PublishArmEndPose()
                except Exception:
                    if not rclpy.ok():
                        return  # shutdown raced this thread: the publishers are gone (no traceback)
                    raise
            else:
                self.feedback_monitor.lost = True
                self.publish_diagnostics()
                self.get_logger().error(f"{self.can_port} is loss")
                self.get_logger().error(f"exit...")
                self.hold(True, f'{self.can_port} lost')
                rclpy.shutdown()

            rate.sleep()

    def PublishArmState(self):
        status = self.arm.status()
        if status is None:
            return
        self.feedback_monitor.status = status
        arm_status = PiperStatusMsg()
        arm_status.ctrl_mode = status.ctrl_mode
        arm_status.arm_status = status.arm_status
        arm_status.mode_feedback = status.mode_feed
        arm_status.teach_status = status.teach_status
        arm_status.motion_status = status.motion_status
        arm_status.trajectory_num = status.trajectory_num
        arm_status.err_code = status.err_code
        for field in ERR_FIELDS:
            setattr(arm_status, field, getattr(status, field))
        self.arm_status_pub.publish(arm_status)

    def float_to_ros_time(self, t: float) -> Time:
        ros_time = Time()
        ros_time.sec = int(t)
        ros_time.nanosec = int((t - ros_time.sec) * 1e9)
        return ros_time

    def PublishArmJointAndGripper(self):
        joints, motors = self.arm.joints(), self.arm.motors()
        if joints is None or motors is None:
            return
        gripper = self.arm.gripper_state() or (0.0, 0.0, 0.0)
        # Stamp is the newer of joint and motor CAN frames (previous behaviour).
        self.joint_states.header.stamp = self.float_to_ros_time(max(joints[1], motors[2]))
        position = joints[0] + [gripper[0]]
        velocity = list(motors[0])
        effort = list(motors[1]) + [gripper[1]]
        self.joint_states.position = position
        self.joint_states.velocity = velocity
        self.joint_states.effort = effort

        self.joint_states_feedback.position = list(position)
        self.joint_states_feedback.velocity = list(velocity)
        self.joint_states_feedback.effort = list(effort)
        self.joint_states_feedback.header.stamp = self.joint_states.header.stamp
        # 发布所有消息
        if any(abs(pos) > 3.5 for pos in self.joint_states_feedback.position):
            self.feedback_monitor.abnormal_value()
            self.get_logger().warn("Joint state abnormal: value exceeds ±3.5 rad")
        else:
            self.joint_feedback_pub.publish(self.joint_states_feedback)
            self.joint_pub.publish(self.joint_states)
            self.feedback_monitor.frame(max(joints[1], motors[2]))

    def retry_firmware_check(self):
        """Ask for the firmware version again once CAN feedback is fresh and no command
        stream is active (the query must not delay commands); up to 3 tries, 5 s apart."""
        check = getattr(self.arm, 'check_firmware', None)
        if check is None or self.feedback_monitor.firmware is not None or self.firmware_attempts >= 3:
            return
        now = time.time()
        stamp = self.feedback_monitor.last_stamp
        if now < self.firmware_next_try or stamp is None or now - stamp > 0.25 or self.guard.active:
            return
        if self.firmware_thread is not None and self.firmware_thread.is_alive():
            return
        self.firmware_attempts += 1
        self.firmware_next_try = now + 5.0
        final = self.firmware_attempts >= 3

        def run():
            if not self.can_command_lock.acquire(blocking=False):
                return
            try:
                result = check(final=final, timeout=1.0)
            except Exception as exc:  # the SDK must not take the node down over a version query
                self.get_logger().warn(f'Firmware check failed: {exc}')
                return
            finally:
                self.can_command_lock.release()
            if result is not None:
                self.feedback_monitor.firmware = 'matches profile' if result else 'PROFILE MISMATCH'
            elif final:
                self.feedback_monitor.firmware = 'not verified (no answer)'

        self.firmware_thread = threading.Thread(target=run, daemon=True)
        self.firmware_thread.start()

    def publish_diagnostics(self):
        self.retry_firmware_check()
        try:
            checks = self.feedback_monitor.statuses(self.guard, self.guarded, self._PiperRosNode__enable_flag)
            array = DiagnosticArray()
            array.header.stamp = self.get_clock().now().to_msg()
            for check in checks:
                array.status.append(DiagnosticStatus(
                    level=bytes([check['level']]), name=f'{self.get_name()}: {check["name"]}',
                    hardware_id=f'piper/{self.can_port}', message=check['message'],
                    values=[KeyValue(key=k, value=v) for k, v in check['values'].items()]))
            self.diag_pub.publish(array)
        except Exception as exc:  # diagnostics must never stop the CAN loop
            self.get_logger().warn(f'Diagnostics publish failed: {exc}', throttle_duration_sec=30.0)

    def PublishArmCtrlAndGripper(self):
        joints = self.arm.joint_ctrl()
        if joints is None:
            return  # No 0x155-0x157 seen on the bus (no leader arm / other sender).
        gripper = self.arm.gripper_ctrl() or (0.0, 0.0)
        self.joint_ctrl.header.stamp = self.float_to_ros_time(max(joints[1], gripper[1]))
        self.joint_ctrl.position = joints[0] + [gripper[0]]
        if any(abs(pos) > 3.5 for pos in self.joint_ctrl.position):
            self.get_logger().warn("Joint state abnormal: value exceeds ±3.5 rad")
        else:
            self.joint_ctrl_pub.publish(self.joint_ctrl)

    def PublishArmEndPose(self):
        sample = self.arm.end_pose()
        if sample is None:
            return
        pose, new_time = sample
        # End effector pose
        endpos = Pose()
        endpos.position.x, endpos.position.y, endpos.position.z = pose[:3]
        quaternion = R.from_euler('xyz', pose[3:]).as_quat()
        endpos.orientation.x = quaternion[0]
        endpos.orientation.y = quaternion[1]
        endpos.orientation.z = quaternion[2]
        endpos.orientation.w = quaternion[3]
        self.end_pose_pub.publish(endpos)
        #  时间戳的endpose
        end_pos_stamp = PoseStamped()
        end_pos_stamp.pose = endpos
        end_pos_stamp.header.stamp = self.float_to_ros_time(new_time)
        self.end_pose_stamped_pub.publish(end_pos_stamp)

    def pos_callback(self, pos_data):
        """Callback function for subscribing to the end effector pose

        Args:
            pos_data (): The position data
        """
        if self.guarded:
            self.get_logger().warning('Cartesian command rejected: ros2_control owns this arm')
            return
        # Position keeps the previous 1 mm command resolution.
        pose = [round(v * 1000) / 1000 for v in (pos_data.x, pos_data.y, pos_data.z)]
        pose += [pos_data.roll, pos_data.pitch, pos_data.yaw]
        if(self.GetEnableFlag()):
            self.arm.move_p(pose, 50)
            if self.gripper_exist:
                self.arm.gripper_command(max(0.0, min(0.08, pos_data.gripper)))

    def joint_callback(self, joint_data):
        """Callback function for joint angles

        Args:
            joint_data (): The joint data
        """
        with self.can_command_lock:
            if not self.GetEnableFlag():
                return
            if self.guarded:
                stamp = joint_data.header.stamp.sec + joint_data.header.stamp.nanosec * 1e-9
                values = self.guard.accept(joint_data.name, joint_data.position, stamp,
                                           time.time(), time.monotonic())
                if values is None:
                    return
            else:
                mapping = dict(zip(joint_data.name, joint_data.position))
                names = [f'joint{i}' for i in range(1, 7)]
                if not all(n in mapping and math.isfinite(mapping[n]) for n in names):
                    return
                values = [mapping[n] for n in names]
                if self.gripper_exist:
                    if 'joint7' not in mapping or not math.isfinite(mapping['joint7']):
                        return
                    values.append(mapping['joint7'])
            self.arm.move_j(values[:6])  # MOVE J, 100 %
            if self.gripper_exist:
                # joint7 is one finger's displacement. CAN uses full jaw opening.
                self.arm.gripper_command(max(0.0, min(0.08, values[6] * 2)))

    def measured_callback(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.guard.set_feedback(msg.name, msg.position, stamp, time.time(), time.monotonic())

    def ready_callback(self, msg):
        self.guard.ready = msg.data
        self.guard.ready_at = time.monotonic()
        self.command_watchdog()

    def teaching_callback(self, msg):
        self.guard.set_teaching(msg.data, time.monotonic())

    def command_watchdog(self):
        with self.can_command_lock:
            now = time.monotonic()
            if not self.guard.expired(now):
                return
            if self.guard.healthy(now):
                # Normal end of the command stream (ros2_control stopped or restarted).
                self.hold(False, 'Command stream ended')
            else:
                self.hold(True, 'Feedback stale or driver not ready')

    def stop_callback(self, _msg):
        self.hold(True, 'Stop requested on /piper/stop')

    def hold(self, latch, reason):
        """Stop forwarding commands; the firmware keeps the last MOVE J target.

        Sends no CAN frame: the protocol quick-stop is a damped e-stop under which
        the arm sinks under gravity, and DisableArm releases it. Never send the 0x02
        reset automatically. latch=True blocks commands until enable_flag/enable_srv.
        """
        with self.can_command_lock:
            if self.guard.stopped:
                return
            self.guard.active = False
            # The next command stream must start at the measured pose (CommandGuard.accept).
            self.guard.synchronized = False
            if not latch:
                self.get_logger().warning(f'{reason}; PiPER holds its last target')
                return
            self.guard.stopped = True
            self.__enable_flag = False
            self.get_logger().error(f'{reason}; PiPER holds its last target (no e-stop sent), '
                                    'commands blocked until enable_flag/enable_srv')


    def set_gripper_enabled(self, enabled):
        if not self.gripper_exist:
            return
        measured = self.arm.gripper_state()
        if not fresh(measured, 0.25):
            return  # Unknown position must never be replaced by a zero command.
        if enabled:
            self.arm.gripper_command(measured[0])
        else:
            self.arm.gripper_disable()

    def enable_callback(self, enable_flag: Bool):
        with self.can_command_lock:
            if enable_flag.data:
                if self.guarded and self.guard.stopped:
                    if not self.guard.healthy(time.monotonic()):
                        self.get_logger().error('Clear firmware fault and restore feedback before enabling')
                        return
                    self.guard.stopped = False
                self.guard.synchronized = False
                self.__enable_flag = True
                self.arm.enable()
                self.set_gripper_enabled(True)
            else:
                self.__enable_flag = False
                self.guard.active = False
                self.guard.synchronized = False
                self.arm.disable()
                self.set_gripper_enabled(False)

    def handle_enable_service(self, req, resp):
        # Separate callback group + two executor workers: polling cannot block quick-stop.
        self.enable_callback(Bool(data=req.enable_request))
        until = time.monotonic() + 5.0
        while rclpy.ok() and time.monotonic() < until:
            if req.enable_request and self.guard.stopped:
                break
            flags = self.arm.motors_enabled()
            if all(value == req.enable_request for value in flags):
                resp.enable_response = True
                return resp
            time.sleep(0.02)
        resp.enable_response = False
        return resp


def main(args=None):
    rclpy.init(args=args)
    piper_single_node = PiperRosNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(piper_single_node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        piper_single_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
