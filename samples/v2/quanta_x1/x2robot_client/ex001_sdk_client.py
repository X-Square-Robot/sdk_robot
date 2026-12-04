import logging
import subprocess
import threading
import time
from typing import Dict, List, Optional
import os
import datetime
import cv2
import numpy as np
import matplotlib
import typer
# Set backend to Agg to avoid display issues
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from scipy.spatial import transform
from x2robot_sdk import CameraFrame, connect
from x2robot.geometry_msgs import Point, Pose, Quaternion
from x2robot.sdk.v2 import (
    ChassisControlMode,
    ChassisControlModeParam,
    ChassisPosition,
    ChassisPositionList,
    ChassisVelocity,
    CoordinateSystemMode,
    CoordinateSystemModeParam,
    GripperPosition,
    HeadPose,
    JointPositions,
    LiftPosition,
    ManipulatorControlMode,
    ManipulatorControlModeParam,
    NavigationMode,
    NavigationModeParam,
    RobotModeParam,
    RobotWorkMode,
    SaveMapParam,
    StartLocalizationParam,
)
from x2robot_client.command_dispatcher import LatestCommandDispatcher
from x2robot_client.robot_client_base import RobotClientBase
from x2robot_client.sdk_utils import (
    compressed_image_to_numpy,
    interpolate_end_pose_to_quat_trajectory,
    interpolate_trajectory,
)


class SDKClientLogger:
    """Logger class for EX001 SDK Client."""

    def __init__(self, name: str = "ex001_sdk_client", level: int = logging.INFO):
        """
        Initialize logger.

        Args:
            name: Logger name
            level: Logging level (default: INFO)
        """
        self.logger = logging.getLogger(name)
        self.logger.setLevel(level)

        # Create console handler if not exists
        if not self.logger.handlers:
            handler = logging.StreamHandler()
            handler.setLevel(level)

            # Create formatter
            formatter = logging.Formatter(
                "%(asctime)s - %(name)s - %(levelname)s - %(message)s",
                datefmt="%Y-%m-%d %H:%M:%S",
            )
            handler.setFormatter(formatter)

            self.logger.addHandler(handler)

    def debug(self, message: str):
        """Log debug message."""
        self.logger.debug(message)

    def info(self, message: str):
        """Log info message."""
        self.logger.info(message)

    def warning(self, message: str):
        """Log warning message."""
        self.logger.warning(message)

    def error(self, message: str):
        """Log error message."""
        self.logger.error(message)

    def critical(self, message: str):
        """Log critical message."""
        self.logger.critical(message)


# Create logger instance
logger = SDKClientLogger(__name__)


class EX001SDKClient(RobotClientBase):
    """EX001 Robot Client."""

    def __init__(
        self,
        model_address: str,
        model_port: int,
        instruction: str = "",
        control_mode: str = "end_pose",  # "end_pose" or "joints"
        camera_history_k: int = 1,
        camera_capture_hz: int = 30,
        max_retries: int = 3,
        interpolate_multiplier: int = 1,
        debug_step: bool = False,
        use_car_pose_odom: bool = False,
        wait_for_chassis_target: bool = False,
        use_map_navigation: bool = False,
        robot_sdk_url: str = "",
        save_debug_plot: bool = False,
    ):
        self.control_mode = control_mode
        self.camera_history_k = camera_history_k
        self.camera_capture_hz = camera_capture_hz
        self.interpolate_multiplier = interpolate_multiplier
        self.debug_step = debug_step
        self.use_car_pose_odom = use_car_pose_odom
        self.wait_for_chassis_target = wait_for_chassis_target
        self.use_map_navigation = use_map_navigation
        self.save_debug_plot = save_debug_plot
        self.robot_controller = None
        # self.last_car_pose_odom_actions = None
        self.last_velocity_actions = None
        self.last_sensor_state = None  # Store last sensor state for visualization
        self.plot_dir = None
        self.robot_sdk_url = robot_sdk_url
        self._command_dispatcher = None
        # Chassis pose reads keep failing for the whole run once the virtual zero
        # point is missing, so warn once instead of on every control loop.
        self._chassis_pose_warned = False
        # Episode-start odometry pose, used to derive a relative chassis pose when
        # /tracked_pose is absent. Captured in start_control.
        self._odom_origin: Optional[np.ndarray] = None
        # 相对本次 episode 起点的累计偏航角(rad)与累计相对位置，对齐训练侧
        # odom_yaw_angle / odom_pos_relative。与 x2robot_client.ex001_client 一致。
        self._yaw_lock = threading.Lock()
        self._yaw_acc: float = 0.0
        self._yaw_last_ts: Optional[float] = None
        self._odom_pos_relative: np.ndarray = np.zeros(2, dtype=np.float32)
        if self.save_debug_plot:
            timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
            # Use absolute path so user can find it reliably (based on current working directory).
            self.plot_dir = os.path.abspath(f"debug_plots_{timestamp}")
            os.makedirs(self.plot_dir, exist_ok=True)
            self.plot_counter = 0
            cwd = os.getcwd()
            logger.info(
                f"[DEBUG PLOT] Saving action_chunk plots to: {self.plot_dir} (cwd when started: {cwd})"
            )
        super().__init__(model_address, model_port, instruction, max_retries)

    def _init_robot_controller(self):
        """Connect to the SDK2 server and configure the control mode."""
        connected = connect(self.robot_sdk_url)
        if not connected.is_success:
            raise RuntimeError(
                f"connect failed: {connected.error} (request_id={connected.request_id})"
            )
        self.robot_controller = connected.data
        if self.robot_controller.model_name != "quanta_x1":
            raise ValueError(f"Expected quanta_x1, connected to {self.robot_controller.model_name}")
        result = self.robot_controller.system.set_work_mode(
            RobotModeParam(mode=RobotWorkMode.SDK)
        )
        if not result.is_success:
            raise RuntimeError(
                f"system.set_work_mode failed: {result.error} (request_id={result.request_id})"
            )


        # Set arm modes
        mode_map = {
            "end_pose": ManipulatorControlModeParam(
                mode=ManipulatorControlMode.MANIPULATOR_END_POSE
            ),
            "joints": ManipulatorControlModeParam(
                mode=ManipulatorControlMode.MANIPULATOR_JOINT_POSITIONS
            ),
        }
        if self.control_mode not in mode_map:
            raise ValueError(f"Unsupported control_mode: {self.control_mode}")

        result = self.robot_controller.robot_control.set_manipulator_control_mode(
            mode_map[self.control_mode]
        )
        if not result.is_success:
            raise RuntimeError(
                f"robot_control.set_manipulator_control_mode failed: {result.error} (request_id={result.request_id})"
            )

        self._enable_built_in_navigation()

        # Initialize chassis mode to relative
        result = self.robot_controller.chassis.set_control_mode(
            ChassisControlModeParam(mode=ChassisControlMode.RELATIVE)
        )
        if not result.is_success:
            raise RuntimeError(
                f"chassis.set_control_mode failed: {result.error} (request_id={result.request_id})"
            )
        self._init_command_dispatcher()

    def _enable_built_in_navigation(self):
        """Request built-in navigation, tolerating an unresponsive nav stack.

        set_navigation_mode 会触发机器人端 StartAllNavigationModules，冷启动或
        模块已在运行时该服务可能超时。内置导航通常开机即在运行(x2robot_client
        全程不调这个接口也能控底盘)，所以只有地图导航模式才把失败当致命错误。
        """
        try:
            result = self.robot_controller.navigation.set_navigation_mode(
                NavigationModeParam(mode=NavigationMode.BUILT_IN_NAVIGATION)
            )
            message = None if result.is_success else f"{result.error} (request_id={result.request_id})"
        except Exception as exc:
            message = str(exc)

        if message is None:
            return
        if self.use_map_navigation:
            raise RuntimeError(f"Failed to set navigation mode: {message}")
        logger.warning(
            f"set_navigation_mode failed ({message}); continuing on the assumption "
            "that built-in navigation is already running."
        )

    def _init_command_dispatcher(self):
        """Create non-blocking, latest-value command channels per actuator."""
        if self.control_mode == "end_pose":
            left_arm_handler = self.robot_controller.left_arm_controller.set_end_pose
            right_arm_handler = self.robot_controller.right_arm_controller.set_end_pose
        else:
            left_arm_handler = self.robot_controller.left_arm_controller.set_joint_positions
            right_arm_handler = self.robot_controller.right_arm_controller.set_joint_positions

        self._command_dispatcher = LatestCommandDispatcher(
            {
                "left_arm": left_arm_handler,
                "right_arm": right_arm_handler,
                "left_gripper": self.robot_controller.left_gripper.set_position,
                "right_gripper": self.robot_controller.right_gripper.set_position,
                "head": self.robot_controller.head.set_pose,
                "lift": self.robot_controller.lift.set_lift_position,
                "chassis": self.robot_controller.chassis.send_relative_pose_to_navigation,
            }
        )

    def _move_around_to_build_map(self):
        """Move around to build map."""
        result = self.robot_controller.chassis.set_control_mode(
            ChassisControlModeParam(mode=ChassisControlMode.VELOCITY)
        )
        if not result.is_success:
            raise RuntimeError(
                f"chassis.set_control_mode failed: {result.error} (request_id={result.request_id})"
            )
        for i in range(100):
            cur_velocity = ChassisVelocity(vel_x=-0.2, vel_y=0.0, vel_yaw=0.0)
            result = self.robot_controller.chassis.set_velocity(cur_velocity)
            if not result.is_success:
                raise RuntimeError(
                    f"chassis.set_velocity failed: {result.error} (request_id={result.request_id})"
                )
            time.sleep(0.01)
        for i in range(100):
            cur_velocity = ChassisVelocity(vel_x=0.2, vel_y=0.0, vel_yaw=0.0)
            result = self.robot_controller.chassis.set_velocity(cur_velocity)
            if not result.is_success:
                raise RuntimeError(
                    f"chassis.set_velocity failed: {result.error} (request_id={result.request_id})"
                )
            time.sleep(0.01)

        time.sleep(0.5)
        for i in range(800):
            cur_velocity = ChassisVelocity(vel_x=0.0, vel_y=0.0, vel_yaw=0.4)
            result = self.robot_controller.chassis.set_velocity(cur_velocity)
            if not result.is_success:
                raise RuntimeError(
                    f"chassis.set_velocity failed: {result.error} (request_id={result.request_id})"
                )
            time.sleep(0.01)
        time.sleep(0.5)
        for i in range(800):
            cur_velocity = ChassisVelocity(vel_x=0.0, vel_y=0.0, vel_yaw=-0.4)
            result = self.robot_controller.chassis.set_velocity(cur_velocity)
            if not result.is_success:
                raise RuntimeError(
                    f"chassis.set_velocity failed: {result.error} (request_id={result.request_id})"
                )
            time.sleep(0.01)
        for i in range(10):
            cur_velocity = ChassisVelocity(vel_x=0.0, vel_y=0.0, vel_yaw=0.0)
            result = self.robot_controller.chassis.set_velocity(cur_velocity)
            if not result.is_success:
                raise RuntimeError(
                    f"chassis.set_velocity failed: {result.error} (request_id={result.request_id})"
                )
            time.sleep(0.01)
        time.sleep(1.0)
        result = self.robot_controller.chassis.set_control_mode(
            ChassisControlModeParam(mode=ChassisControlMode.RELATIVE)
        )
        if not result.is_success:
            raise RuntimeError(
                f"chassis.set_control_mode failed: {result.error} (request_id={result.request_id})"
            )

    def _prepare_map_navigation(self, map_name: str = "test"):
        """Build (optionally) and localize against a map before control starts."""
        if typer.confirm("Do you want to build new map?", default=True):
            result = self.robot_controller.navigation.start_mapping()
            if not result.is_success:
                raise RuntimeError(
                    f"navigation.start_mapping failed: {result.error} (request_id={result.request_id})"
                )
            self._move_around_to_build_map()
            time.sleep(3.0)
            result = self.robot_controller.navigation.stop_mapping(
                SaveMapParam(map_name=map_name)
            )
            if not result.is_success:
                raise RuntimeError(
                    f"navigation.stop_mapping failed: {result.error} (request_id={result.request_id})"
                )

        result = self.robot_controller.navigation.start_localization(
            StartLocalizationParam(map_name=map_name, use_init_pose=False)
        )
        if not result.is_success:
            raise RuntimeError(
                f"navigation.start_localization failed: {result.error} (request_id={result.request_id})"
            )
        time.sleep(3.0)

    def _set_chassis_virtual_zero(self):
        """Anchor RELATIVE chassis control to the current pose.

        This is a prerequisite, not a nicety: with no virtual zero point every
        get_relative_position() fails with FAILED_PRECONDITION for the rest of the
        run. The pose comes from /tracked_pose, whose first message can be late
        enough to time out, so retry before giving up.
        """
        attempts = 3
        current_pose = None
        for attempt in range(attempts):
            try:
                result = self.robot_controller.chassis.get_global_position()
                if not result.is_success:
                    raise RuntimeError(
                        f"chassis.get_global_position failed: {result.error} (request_id={result.request_id})"
                    )
                current_pose = result.data
            except Exception as exc:
                logger.warning(
                    f"Failed to read chassis global position "
                    f"(attempt {attempt + 1}/{attempts}): {exc}"
                )
            if current_pose is not None:
                break
            if attempt + 1 < attempts:
                time.sleep(1.0)

        if current_pose is None:
            logger.warning(
                "Could not set the chassis virtual zero point (/tracked_pose is "
                "likely not publishing because localization is not running). "
                "Falling back to /odom for the chassis pose."
            )
            return

        result = self.robot_controller.chassis.set_virtual_zero_point(current_pose)
        if not result.is_success:
            raise RuntimeError(
                f"chassis.set_virtual_zero_point failed: {result.error} (request_id={result.request_id})"
            )
        logger.info(f"Chassis virtual zero set to: {current_pose}")

    def _configure_chassis_trajectory_frame(self):
        """Put chassis trajectory chunks in the odometry frame.

        ODOMETRY regardless of use_map_navigation, because that flag decides
        whether we build a map to make the virtual zero point valid -- a separate
        question from how chunks are framed. Chunks go to
        /trajectory_chunk/odom_from_start_position, whose Nav2 consumer resolves
        them through the virtual zero back into /odom, so the odometry frame is
        what that path expects either way. The robot defaults to MAP, so this call
        is a prerequisite; it is a service round-trip that can time out on a busy
        navigation stack, hence the retries.
        """
        coord_system_mode = CoordinateSystemModeParam(
            coordinate_system_mode=CoordinateSystemMode.ODOMETRY
        )

        attempts = 3
        last_exc = None
        for attempt in range(attempts):
            try:
                result = self.robot_controller.chassis.set_trajectory_coord_system_mode(
                    coord_system_mode
                )
                if not result.is_success:
                    raise RuntimeError(
                        f"chassis.set_trajectory_coord_system_mode failed: {result.error} (request_id={result.request_id})"
                    )
                result = self.robot_controller.chassis.reset_navigation_chunk_id()
                if not result.is_success:
                    raise RuntimeError(
                        f"chassis.reset_navigation_chunk_id failed: {result.error} (request_id={result.request_id})"
                    )
            except Exception as exc:
                last_exc = exc
                logger.warning(
                    f"Chassis trajectory setup failed "
                    f"(attempt {attempt + 1}/{attempts}): {exc}"
                )
                if attempt + 1 < attempts:
                    time.sleep(1.0)
                continue

            logger.info(f"Chassis coordinate system mode set to: {coord_system_mode}")
            return

        if self.use_map_navigation:
            raise RuntimeError(
                f"Failed to select the chassis trajectory frame: {last_exc}"
            )
        logger.warning(
            "Could not switch the chassis trajectory frame to ODOMETRY, so it is "
            "still the default MAP frame. Map-frame chunks need localization, "
            "which is not running, so the chassis will likely ignore them. Arms, "
            "head and lift are unaffected."
        )

    def start_control(self):
        """Start control and sensors."""
        if self.robot_controller.chassis:
            self._configure_chassis_trajectory_frame()

        # 虚拟零点要在建图移动结束后再设，保证锚定的是控制起始位姿
        if self.robot_controller:
            if self.use_map_navigation:
                self._prepare_map_navigation()
            self._set_chassis_virtual_zero()

        # 重置 odom 积分，与 x2robot_client.ex001_client.start_control 一致
        with self._yaw_lock:
            self._yaw_acc = 0.0
            self._yaw_last_ts = None
            self._odom_pos_relative = np.zeros(2, dtype=np.float32)

        # 记录本 episode 的里程计起点，作为 /tracked_pose 缺失时的相对位姿锚点
        self._odom_origin = self._read_odom_pose()
        if self._odom_origin is not None:
            logger.info(f"Odometry origin for this episode: {self._odom_origin}")

        super().start_control()

    def safe_stop(self):
        """Stop control and sensors."""
        super().safe_stop()
        dispatcher = self._command_dispatcher
        if dispatcher is not None:
            self._command_dispatcher = None
            try:
                dispatcher.close()
            except Exception as exc:
                logger.warning(f"Failed to stop SDK command dispatcher: {exc}")

    @staticmethod
    def _compress_image(image_np):
        """Compress image to JPEG base64 string."""
        if image_np is None:
            return None

        # Ensure image_np is a numpy array
        if not isinstance(image_np, np.ndarray):
            logger.warning(f"Image is not a numpy array, got type: {type(image_np)}")
            return None

        success, encoded = cv2.imencode(".jpg", cv2.cvtColor(image_np, cv2.COLOR_RGB2BGR))
        if not success:
            return None
        import base64

        base64_str = base64.b64encode(encoded).decode("utf-8")
        return base64_str

    def _get_camera_image(self, camera_name, resize_height=None):
        """Get compressed image from robot controller directly."""

        img = None

        try:
            if camera_name == "left_camera":
                result = self.robot_controller.left_arm_camera.get_raw_image()
            elif camera_name == "right_camera":
                result = self.robot_controller.right_arm_camera.get_raw_image()
            elif camera_name == "head_camera":
                result = self.robot_controller.head_camera.get_rgb_image()
            else:
                return None

            if not result.is_success:
                logger.warning(f"{camera_name} read failed: {result.error} (request_id={result.request_id})")
                return None
            img_raw = result.data

            # Convert CompressedImage to numpy array if needed
            if isinstance(img_raw, CameraFrame):
                img = compressed_image_to_numpy(img_raw)
            elif isinstance(img_raw, np.ndarray):
                img = img_raw
            else:
                logger.warning(
                    f"Unexpected image type from {camera_name}: {type(img_raw)}"
                )
                return None

            if img is not None and resize_height is not None:
                h, w = img.shape[:2]
                if h > resize_height:
                    scale = resize_height / h
                    new_w = int(w * scale)
                    new_h = int(resize_height)
                    img = cv2.resize(img, (new_w, new_h), interpolation=cv2.INTER_AREA)

            return self._compress_image(img)
        except Exception as e:
            logger.warning(f"Failed to get image from {camera_name}: {e}")
            return None

    @staticmethod
    def velocity_to_pose(vx_body, vy_body, vyaw, dt, start_pose):
        """Converts body frame velocity to global frame pose.

        与 x2robot_client.ex001_client.velocity_to_pose 一致：硬置 vy_body=0，
        底盘只沿机身前向移动(加上纯转向)，不积分横向速度。
        """
        x, y, theta = start_pose
        vy_body = 0
        cos_theta, sin_theta = np.cos(theta), np.sin(theta)
        dx_global = (vx_body * cos_theta - vy_body * sin_theta) * dt
        dy_global = (vx_body * sin_theta + vy_body * cos_theta) * dt
        dtheta = vyaw * dt
        x_new, y_new = x + dx_global, y + dy_global
        theta_new = (theta + dtheta + np.pi) % (2 * np.pi) - np.pi
        return np.array([x_new, y_new, theta_new])

    def _collect_sensor_data(self) -> Dict:
        """Collect sensor data."""
        if self.debug_step:
            input(
                f"\n[DEBUG STEP] Press Enter to collect data and request next chunk..."
            )

        # 1. Get Cartesian Pose (Always collected for follow1_pos standard)
        result = self.robot_controller.left_arm_controller.get_end_pose()
        if not result.is_success:
            raise RuntimeError(
                f"left_arm_controller.get_end_pose failed: {result.error} (request_id={result.request_id})"
            )
        l_end_pose = result.data
        # [x, y, z, qx, qy, qz, qw] list
        result = self.robot_controller.right_arm_controller.get_end_pose()
        if not result.is_success:
            raise RuntimeError(
                f"right_arm_controller.get_end_pose failed: {result.error} (request_id={result.request_id})"
            )
        r_end_pose = result.data

        def _process_end_pose(pose, gripper_val):
            pos = list(pose.pose.position)
            quat = list(pose.pose.orientation)

            # Convert to numpy array for easier manipulation
            quat = np.array(quat, dtype=np.float64)

            # Check for invalid values (NaN, Inf)
            if np.any(np.isnan(quat)) or np.any(np.isinf(quat)):
                # Use identity quaternion [0, 0, 0, 1] as fallback
                quat = np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64)
            else:
                # Check for zero norm quaternion and handle it
                quat_norm = np.linalg.norm(quat)
                if quat_norm < 1e-6:  # Very small norm, treat as zero
                    # Use identity quaternion [0, 0, 0, 1] as fallback
                    quat = np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64)
                else:
                    # Normalize the quaternion to ensure it's valid
                    quat = quat / quat_norm

            # Convert to list format expected by scipy (scipy can handle numpy arrays, but list is safer)
            quat_list = quat.tolist()

            # Try to convert quaternion to Euler angles, with fallback to identity quaternion
            try:
                euler = transform.Rotation.from_quat(quat_list).as_euler("xyz").tolist()
            except ValueError:
                # If conversion still fails, use identity quaternion [0, 0, 0, 1] -> [0, 0, 0] Euler
                logging.warning(f"Invalid quaternion detected: {quat_list}, using identity rotation")
                euler = [0.0, 0.0, 0.0]
            return pos + euler + [gripper_val]

        # Get Gripper State
        result = self.robot_controller.left_gripper.get_position()
        if not result.is_success:
            raise RuntimeError(
                f"left_gripper.get_position failed: {result.error} (request_id={result.request_id})"
            )
        l_gripper_obj = result.data
        result = self.robot_controller.right_gripper.get_position()
        if not result.is_success:
            raise RuntimeError(
                f"right_gripper.get_position failed: {result.error} (request_id={result.request_id})"
            )
        r_gripper_obj = result.data

        # Extract numeric position value from GripperPosition object
        l_gripper = (
            l_gripper_obj.position
            if hasattr(l_gripper_obj, "position")
            else float(l_gripper_obj)
        )
        r_gripper = (
            r_gripper_obj.position
            if hasattr(r_gripper_obj, "position")
            else float(r_gripper_obj)
        )

        arm_l_pos = _process_end_pose(l_end_pose, l_gripper)
        arm_r_pos = _process_end_pose(r_end_pose, r_gripper)

        # Read one snapshot per arm and reuse it for position, effort and velocity.
        # The previous implementation made six RPC/stream reads here, including four
        # potentially-blocking next(stream) calls, before every inference request.
        result = self.robot_controller.left_arm_controller.get_joint_states()
        if not result.is_success:
            raise RuntimeError(
                f"left_arm_controller.get_joint_states failed: {result.error} (request_id={result.request_id})"
            )
        l_arm_joint_state = result.data
        result = self.robot_controller.right_arm_controller.get_joint_states()
        if not result.is_success:
            raise RuntimeError(
                f"right_arm_controller.get_joint_states failed: {result.error} (request_id={result.request_id})"
            )
        r_arm_joint_state = result.data
        arm_l_joints = list(l_arm_joint_state.position)
        arm_r_joints = list(r_arm_joint_state.position)
        arm_l_cur = list(l_arm_joint_state.effort)
        arm_r_cur = list(r_arm_joint_state.effort)

        def _get_joint_state_snapshot(controller):
            stream = controller.get_joint_states_stream()
            try:
                result = next(stream)
                if not result.is_success:
                    raise RuntimeError(
                        f"gripper joint state stream failed: {result.error} (request_id={result.request_id})"
                    )
                return result.data
            finally:
                stream.close()

        # Read one gripper state from each stream.
        l_gripper_joint_state = _get_joint_state_snapshot(
            self.robot_controller.left_gripper
        )
        l_gripper_effort = l_gripper_joint_state.effort[0]
        r_gripper_joint_state = _get_joint_state_snapshot(
            self.robot_controller.right_gripper
        )
        r_gripper_effort = r_gripper_joint_state.effort[0]
        arm_l_cur.append(float(l_gripper_effort) if l_gripper_effort is not None else 0.0)
        arm_r_cur.append(float(r_gripper_effort) if r_gripper_effort is not None else 0.0)

        # 3.5 Get Joint Velocities (dev = velocity/deviation) (6 joints + 1 gripper = 7)
        arm_l_vel = list(l_arm_joint_state.velocity)
        arm_r_vel = list(r_arm_joint_state.velocity)
        # Gripper velocity not available in robocontrol, append 0.0
        arm_l_vel.append(0.0)
        arm_r_vel.append(0.0)

        # 4. Get Head, Lift, Chassis Data
        result = self.robot_controller.head.get_pose()
        if not result.is_success:
            raise RuntimeError(
                f"head.get_pose failed: {result.error} (request_id={result.request_id})"
            )
        head_state = result.data
        head_pos = [head_state.pitch, head_state.yaw]

        result = self.robot_controller.lift.get_lift_position()
        if not result.is_success:
            raise RuntimeError(
                f"lift.get_lift_position failed: {result.error} (request_id={result.request_id})"
            )
        lift_state_obj = result.data
        # Extract numeric position value from LiftPosition object
        lift_state = (
            lift_state_obj.position
            if hasattr(lift_state_obj, "position")
            else float(lift_state_obj)
        )

        # Reported as car_pose below. Absent when the virtual zero point could not
        # be set; zeros keep the observation well-formed since the policy's state
        # vector does not read car_pose.
        chassis_state = self._read_chassis_relative_pose() or [0.0, 0.0, 0.0]

        # Measured body-frame velocity in m/s, m/s and rad/s.
        result = self.robot_controller.chassis.get_odometry()
        if not result.is_success:
            raise RuntimeError(
                f"chassis.get_odometry failed: {result.error} (request_id={result.request_id})"
            )
        twist = result.data.twist.twist
        chassis_vel_state = [twist.linear.x, twist.linear.y, twist.angular.z]

        # 5. Get Camera Data
        cam_left = self._get_camera_image("left_camera")
        cam_right = self._get_camera_image("right_camera")
        cam_front = self._get_camera_image("head_camera", resize_height=480)

        # odom 积分：与 x2robot_client.ex001_client._collect_state_snapshot 一致，
        # 用底盘速度观测按时间步积分得到本次 episode 的累计偏航角与相对位置，
        # 对齐训练侧 odom_yaw_angle / odom_pos_relative。
        with self._yaw_lock:
            now_ts = time.monotonic()
            dt = 0.0 if self._yaw_last_ts is None else max(0.0, now_ts - self._yaw_last_ts)
            cos_t = float(np.cos(self._yaw_acc))
            sin_t = float(np.sin(self._yaw_acc))
            vx = float(chassis_vel_state[0])
            vy = float(chassis_vel_state[1])
            self._odom_pos_relative[0] += (cos_t * vx - sin_t * vy) * dt
            self._odom_pos_relative[1] += (sin_t * vx + cos_t * vy) * dt
            self._yaw_acc += float(chassis_vel_state[2]) * dt
            self._yaw_last_ts = now_ts
            yaw_acc = self._yaw_acc
            odom_pos_relative = np.asarray(self._odom_pos_relative, dtype=np.float32)

        def _gripper_as_list(value):
            if value is None:
                return [0.0]
            if isinstance(value, np.ndarray):
                return [float(value.reshape(-1)[0])] if value.size else [0.0]
            if isinstance(value, (list, tuple)):
                return [float(value[0])] if value else [0.0]
            return [float(value)]

        l_gripper_list = _gripper_as_list(l_gripper)
        r_gripper_list = _gripper_as_list(r_gripper)

        try:
            result = self.robot_controller.system.get_static_info()
            if not result.is_success:
                raise RuntimeError(
                    f"system.get_static_info failed: {result.error} (request_id={result.request_id})"
                )
            robot_id = result.data.device_sn
        except Exception:
            robot_id = ""

        # Construct inputs following API.md / x2robot_client.ex001_client 字段集
        inputs = {
            "robot_id": robot_id,
            "state": {
                # 新版拆分键(server 优先读这些)
                "follow_left_position": np.array(arm_l_pos[:3], dtype=np.float32),
                "follow_left_rotation": np.array(arm_l_pos[3:6], dtype=np.float32),
                "follow_left_gripper": np.array(l_gripper_list, dtype=np.float32),
                "follow_right_position": np.array(arm_r_pos[:3], dtype=np.float32),
                "follow_right_rotation": np.array(arm_r_pos[3:6], dtype=np.float32),
                "follow_right_gripper": np.array(r_gripper_list, dtype=np.float32),
                "follow_left_joint_pos": np.array(
                    arm_l_joints + l_gripper_list, dtype=np.float32
                ),
                "follow_right_joint_pos": np.array(
                    arm_r_joints + r_gripper_list, dtype=np.float32
                ),
                "follow_left_joint_cur": np.array(arm_l_cur, dtype=np.float32),
                "follow_right_joint_cur": np.array(arm_r_cur, dtype=np.float32),
                "follow_left_joint_dev": np.array(arm_l_vel, dtype=np.float32),
                "follow_right_joint_dev": np.array(arm_r_vel, dtype=np.float32),
                # 旧版兼容键(server 同样会读)
                "follow1_pos": np.array(arm_l_pos, dtype=np.float32),
                "follow2_pos": np.array(arm_r_pos, dtype=np.float32),
                "follow1_joints": np.array(arm_l_joints, dtype=np.float32),
                "follow2_joints": np.array(arm_r_joints, dtype=np.float32),
                "follow1_joints_cur": np.array(arm_l_cur, dtype=np.float32),
                "follow2_joints_cur": np.array(arm_r_cur, dtype=np.float32),
                "follow1_joints_dev": np.array(arm_l_vel, dtype=np.float32),
                "follow2_joints_dev": np.array(arm_r_vel, dtype=np.float32),
                # 头 / 升降 / 底盘
                "head_pos": np.array(head_pos, dtype=np.float32),
                "lift": np.array([lift_state], dtype=np.float32),
                "car_pose": np.array(chassis_state, dtype=np.float32),
                "velocity_decomposed": np.array(chassis_vel_state, dtype=np.float32),
                "velocity_decomposed_odom": np.array(
                    chassis_vel_state, dtype=np.float32
                ),
                # 训练侧期望的累计里程计量
                "odom_yaw_angle": np.array([yaw_acc], dtype=np.float32),
                "odom_pos_relative": odom_pos_relative,
            },
            "views": {
                "camera_left": cam_left,
                "camera_front": cam_front,
                "camera_right": cam_right,
            },
            "instruction": np.array([self.instruction], dtype=np.object_),
        }

        return inputs

    def _wait_for_chassis_target(self, target_pose, timeout=5.0):
        """Wait for chassis to reach target pose."""
        t0 = time.time()
        POS_TOL = 0.05  # 5 cm
        ANG_TOL = 0.1  # ~5.7 degrees

        dist = 999.0
        yaw_diff = 999.0

        while time.time() - t0 < timeout:
            try:
                curr_pose = self._read_chassis_start_pose()
                if curr_pose is None:
                    # No pose source; spinning here would only burn the timeout.
                    return
                if len(curr_pose) < 3:
                    time.sleep(0.02)
                    continue

                dist = np.linalg.norm(target_pose[:2] - curr_pose[:2])
                yaw_diff = abs(
                    (target_pose[2] - curr_pose[2] + np.pi) % (2 * np.pi) - np.pi
                )

                if dist < POS_TOL and yaw_diff < ANG_TOL:
                    return
            except Exception as e:
                logger.warning(f"Error in wait_for_chassis: {e}")

            time.sleep(0.02)

        logger.warning(
            f"Timeout waiting for chassis. Dist={dist:.3f}, YawDiff={yaw_diff:.3f}"
        )


    @staticmethod
    def _extract_lift_action(
        lift_actions: np.ndarray, step_idx: int
    ) -> Optional[float]:
        """Extract lift action from lift_actions array.

        与 x2robot_client.ex001_client._extract_lift_action 一致：超出长度时取
        最后一个值，标量解包后裁剪到硬件安全范围 [-0.01, 0.78]。
        """
        idx = min(step_idx, len(lift_actions) - 1)
        lift_action = lift_actions[idx]
        if isinstance(lift_action, (list, np.ndarray)):
            if len(lift_action) > 0:
                lift_action = lift_action[0]
            else:
                return None
        lift_action = float(lift_action)
        # 范围限制：lift 硬件安全范围 [-0.01, 0.78]
        lift_action = max(-0.01, min(0.78, lift_action))
        return lift_action

    def _decode_split_end_pose_actions(self, outputs: Dict, side: str):
        """解码新版 follow_left/right 的 position + rotation + gripper 动作。

        与 x2robot_client.ex001_client._decode_split_end_pose_actions 一致，拼成
        [x, y, z, roll, pitch, yaw, gripper] 的 (T, 7) 数组。
        """
        position = self._decode_ndarray(outputs.get(f"{side}_position"))
        rotation = self._decode_ndarray(outputs.get(f"{side}_rotation"))
        if position is None or rotation is None:
            return None

        position = np.asarray(position)
        rotation = np.asarray(rotation)
        if position.ndim == 1:
            position = position.reshape(1, -1)
        if rotation.ndim == 1:
            rotation = rotation.reshape(1, -1)
        steps = min(len(position), len(rotation))
        if steps == 0:
            return None

        gripper = self._decode_ndarray(outputs.get(f"{side}_gripper"))
        if gripper is None:
            gripper = np.zeros((steps, 1), dtype=position.dtype)
        else:
            gripper = np.asarray(gripper)
            if gripper.ndim == 0:
                gripper = np.full((steps, 1), float(gripper), dtype=position.dtype)
            elif gripper.ndim == 1:
                gripper = gripper.reshape(-1, 1)
            if len(gripper) < steps:
                gripper = np.repeat(gripper[-1:], steps, axis=0)

        return np.concatenate(
            [position[:steps, :3], rotation[:steps, :3], gripper[:steps, :1]],
            axis=1,
        )

    def _decode_arm_actions(self, outputs: Dict):
        """Decode arm actions based on control mode.

        与 x2robot_client.ex001_client._decode_arm_actions 一致：end_pose 优先读
        拆分键 follow_left/right_position|rotation|gripper，回退到 follow1/2_pos；
        joints 优先读 follow_left/right_joint_pos，回退到 follow1/2_joints 再到
        follow1/2_pos。
        """
        if self.control_mode == "end_pose":
            arm1_actions = self._decode_split_end_pose_actions(outputs, "follow_left")
            arm2_actions = self._decode_split_end_pose_actions(outputs, "follow_right")
            if arm1_actions is None:
                arm1_actions = self._decode_ndarray(outputs.get("follow1_pos"))
            if arm2_actions is None:
                arm2_actions = self._decode_ndarray(outputs.get("follow2_pos"))
        else:  # joints
            arm1_actions = self._decode_ndarray(outputs.get("follow_left_joint_pos"))
            arm2_actions = self._decode_ndarray(outputs.get("follow_right_joint_pos"))
            if arm1_actions is None:
                arm1_actions = self._decode_ndarray(outputs.get("follow1_joints"))
            if arm2_actions is None:
                arm2_actions = self._decode_ndarray(outputs.get("follow2_joints"))
            # joints 专用 key 缺失时回退到 follow1_pos / follow2_pos
            if arm1_actions is None:
                arm1_actions = self._decode_ndarray(outputs.get("follow1_pos"))
            if arm2_actions is None:
                arm2_actions = self._decode_ndarray(outputs.get("follow2_pos"))
        return arm1_actions, arm2_actions

    @staticmethod
    def _decode_ndarray(data):
        """Decode msgpack-numpy dictionary to numpy array."""
        if data is None:
            return None
        if isinstance(data, dict) and (b"__ndarray__" in data or "__ndarray__" in data):
            try:
                # Handle both bytes and string keys just in case
                dtype_key = b"dtype" if b"dtype" in data else "dtype"
                shape_key = b"shape" if b"shape" in data else "shape"
                data_key = b"data" if b"data" in data else "data"

                dtype = np.dtype(data[dtype_key])
                shape = data[shape_key]
                return np.frombuffer(data[data_key], dtype=dtype).reshape(shape)
            except Exception as e:
                logger.warning(f"Failed to decode ndarray: {e}")
                return data
        return data


    def _decode_auxiliary_actions(self, outputs: Dict):
        """Decode head, lift, chassis and odom actions."""
        head_actions = self._decode_ndarray(outputs.get("head_pos"))
        lift_actions = self._decode_ndarray(outputs.get("lift"))

        chassis_vel_actions = self._decode_ndarray(outputs.get("velocity_decomposed"))
        if chassis_vel_actions is None:
            chassis_vel_actions = self._decode_ndarray(outputs.get("velocity_decomposed_odom"))
            print("!!!velocity_decomposed_odom:",chassis_vel_actions)

        car_pose_odom_actions = self._decode_ndarray(outputs.get("car_pose_odom"))
        return head_actions, lift_actions, chassis_vel_actions, car_pose_odom_actions


    def _interpolate_arm_actions(self, actions):
        """Interpolate arm actions trajectory.

        与 x2robot_client.ex001_client._interpolate_arm_actions 一致：end_pose 模式
        走 interpolate_end_pose_to_quat_trajectory，在四元数空间做 slerp，输出
        [x, y, z, qx, qy, qz, qw, gripper] 的 8D 序列；joints 模式走线性插值。
        """
        if actions is not None:
            if self.control_mode == "end_pose":
                return interpolate_end_pose_to_quat_trajectory(
                    actions, self.interpolate_multiplier
                )
            return interpolate_trajectory(
                actions, self.interpolate_multiplier, self.control_mode
            )
        return None

    def _read_odom_pose(self) -> Optional[np.ndarray]:
        """Chassis pose in the odometry frame as [x, y, yaw], or None.

        /odom is wheel odometry, published by the chassis driver itself, so unlike
        /tracked_pose it needs neither a map nor a running localization node.
        """
        try:
            result = self.robot_controller.chassis.get_odometry()
            if not result.is_success:
                raise RuntimeError(
                    f"chassis.get_odometry failed: {result.error} (request_id={result.request_id})"
                )
            odom = result.data
        except Exception as exc:
            logger.warning(f"Failed to read chassis odometry: {exc}")
            return None
        if odom is None:
            return None

        try:
            position = odom.pose.pose.position
            orientation = odom.pose.pose.orientation
            yaw = transform.Rotation.from_quat(
                [orientation.x, orientation.y, orientation.z, orientation.w]
            ).as_euler("xyz")[2]
        except Exception as exc:
            logger.warning(f"Unexpected chassis odometry payload: {exc}")
            return None

        return np.array([position.x, position.y, yaw], dtype=float)

    def _odom_relative_pose(self) -> Optional[List[float]]:
        """Odometry pose expressed in the frame of this episode's starting pose."""
        if self._odom_origin is None:
            return None
        current = self._read_odom_pose()
        if current is None:
            return None

        x0, y0, yaw0 = self._odom_origin
        dx, dy = current[0] - x0, current[1] - y0
        cos0, sin0 = np.cos(yaw0), np.sin(yaw0)
        rel_yaw = (current[2] - yaw0 + np.pi) % (2 * np.pi) - np.pi
        return [
            float(cos0 * dx + sin0 * dy),
            float(-sin0 * dx + cos0 * dy),
            float(rel_yaw),
        ]

    def _read_chassis_relative_pose(self) -> Optional[List[float]]:
        """Chassis pose relative to this episode's starting pose, as [x, y, yaw].

        Prefers the SDK's virtual-zero-anchored pose, which is what the robot uses
        when localization is up. Falls back to integrating nothing more exotic than
        /odom against the episode's starting pose, which matches the frame the
        trajectory topic (/trajectory_chunk/odom_from_start_position) names.

        Never raises: this pose feeds car_pose, the chassis trajectory anchor and
        convergence waiting -- none of which the policy's state vector contains --
        so losing it must not abort the inference loop.
        """
        try:
            result = self.robot_controller.chassis.get_relative_position()
            if not result.is_success:
                raise RuntimeError(
                    f"chassis.get_relative_position failed: {result.error} (request_id={result.request_id})"
                )
            pose = result.data
        except Exception as exc:
            fallback = self._odom_relative_pose()
            if not self._chassis_pose_warned:
                self._chassis_pose_warned = True
                if fallback is None:
                    logger.warning(
                        f"Chassis pose unavailable ({exc}) and /odom gave nothing "
                        "either; the chassis will hold still while arms, head and "
                        "lift keep running. Repeat occurrences are not logged."
                    )
                else:
                    logger.warning(
                        f"Virtual-zero chassis pose unavailable ({exc}); using "
                        "/odom relative to the episode start instead. Repeat "
                        "occurrences are not logged."
                    )
            return fallback

        if pose is None:
            return self._odom_relative_pose()
        if all(hasattr(pose, axis) for axis in ("x", "y", "yaw")):
            return [float(pose.x), float(pose.y), float(pose.yaw)]
        if hasattr(pose, "__iter__"):
            return [float(value) for value in pose]
        return [float(pose)]

    def _read_chassis_start_pose(self) -> Optional[np.ndarray]:
        """Pose the chassis velocity integration starts from, or None to skip it."""
        pose = self._read_chassis_relative_pose()
        return None if pose is None else np.array(pose, dtype=float)

    def _prepare_chassis_trajectory(self, chassis_vel_actions, car_pose_odom_actions, dt_model):
        """Compute chassis pose trajectory from actions."""
        pose_actions = None
        if (
            self.use_car_pose_odom
            and car_pose_odom_actions is not None
            and len(car_pose_odom_actions) > 0
        ):
            pose_actions = interpolate_trajectory(
                car_pose_odom_actions, self.interpolate_multiplier, mode="joints"
            )
        else:
            if self.use_car_pose_odom:
                logger.warning(
                    "use_car_pose_odom enabled but car_pose_odom not provided; falling back to velocity integration"
                )
            if chassis_vel_actions is not None and len(chassis_vel_actions) > 0:
                start_pose = self._read_chassis_start_pose()
                if start_pose is None:
                    return None
                logger.info(f"start_pose is: {start_pose}")
                pose_actions = []
                pose_curr = start_pose.copy()
                for vel in chassis_vel_actions:
                    assert (
                        len(vel) >= 3
                    ), f"chassis_vel_actions element is not len>=3: {vel}"
                    pose_curr = self.velocity_to_pose(vel[0], vel[1], vel[2], dt_model, pose_curr)
                    pose_actions.append(pose_curr.copy())
                logger.info(f"pose_actions before interpolate_trajectory are: {pose_actions}")
                pose_actions = interpolate_trajectory(pose_actions, self.interpolate_multiplier, mode="joints")
                self.last_velocity_actions = pose_actions

        return pose_actions

    def _submit_command(self, actuator, command):
        dispatcher = self._command_dispatcher
        if dispatcher is None:
            raise RuntimeError("SDK command dispatcher is not running")
        dispatcher.submit(actuator, command)

    def _control_arms(self, i, arm1_actions, arm2_actions, steps):
        """Control arms.

        与 x2robot_client.ex001_client._control_arms 一致：end_pose 模式下动作序列
        经 interpolate_end_pose_to_quat_trajectory 插值后是 8D
        [x, y, z, qx, qy, qz, qw, gripper]，直接取四元数下发，无需再做
        euler->quat 转换；夹爪裁剪到 [0, 5.0]。
        """
        if self.control_mode == "end_pose":
            # arm*_actions: [x, y, z, qx, qy, qz, qw, gripper]
            a1 = arm1_actions[i]
            p1 = list(a1[:3])
            q1 = list(a1[3:7])
            g1 = float(a1[7]) if len(a1) > 7 else 0.0

            a2 = arm2_actions[i]
            p2 = list(a2[:3])
            q2 = list(a2[3:7])
            g2 = float(a2[7]) if len(a2) > 7 else 0.0

            if i % 10 == 0:
                logger.info(
                    f"Step {i}/{steps}: L_Arm_Pos={p1}, R_Arm_Pos={p2}, "
                    f"L_Grip={g1:.3f}, R_Grip={g2:.3f}"
                )

            # 夹爪裁剪到 [0, 5] 防止越界
            if g1 < 0.0:
                g1 = 0.0
            if g1 > 5.0:
                g1 = 5.0
            if g2 < 0.0:
                g2 = 0.0
            if g2 > 5.0:
                g2 = 5.0

            left_pose = Pose(
                position=Point(x=float(p1[0]), y=float(p1[1]), z=float(p1[2])),
                orientation=Quaternion(
                    x=float(q1[0]),
                    y=float(q1[1]),
                    z=float(q1[2]),
                    w=float(q1[3]),
                ),
            )
            right_pose = Pose(
                position=Point(x=float(p2[0]), y=float(p2[1]), z=float(p2[2])),
                orientation=Quaternion(
                    x=float(q2[0]),
                    y=float(q2[1]),
                    z=float(q2[2]),
                    w=float(q2[3]),
                ),
            )
            self._submit_command("left_arm", left_pose)
            self._submit_command("right_arm", right_pose)
            self._submit_command(
                "left_gripper",
                GripperPosition(position=g1),
            )
            self._submit_command(
                "right_gripper",
                GripperPosition(position=g2),
            )
        else:
            a1 = arm1_actions[i]
            a2 = arm2_actions[i]
            # Assume last is gripper if length > joint_dof (7)
            if len(a1) > 7:
                j1 = list(a1[:-1])
                g1 = float(a1[-1])
            else:
                j1 = list(a1)
                g1 = None  # Should we hold last gripper?
            if len(a2) > 7:
                j2 = list(a2[:-1])
                g2 = float(a2[-1])
            else:
                j2 = list(a2)
                g2 = None
            j1_cmd = JointPositions(positions=j1)
            j2_cmd = JointPositions(positions=j2)
            self._submit_command("left_arm", j1_cmd)
            self._submit_command("right_arm", j2_cmd)
            if g1 is not None:
                self._submit_command(
                    "left_gripper", GripperPosition(position=g1)
                )
            if g2 is not None:
                self._submit_command(
                    "right_gripper", GripperPosition(position=g2)
                )

    def _control_head(self, i, head_actions, steps):
        """Send control commands to head."""
        if head_actions is not None:
            # Handle different lengths (chunk vs single vs hold)
            idx = min(i, len(head_actions) - 1)
            h_cmd = head_actions[idx]
            assert (
                len(h_cmd) >= 2
            ), f"head_actions[idx] is not a list of length 2: {h_cmd}"
            # Model order is [pitch, yaw]. Preserve the DVT1+ travel limits.
            pitch = float(np.clip(h_cmd[0], -0.9, 0.58))
            yaw = float(np.clip(h_cmd[1], -1.2, 1.2))
            self._submit_command("head", HeadPose(pitch=pitch, yaw=yaw))
            if i % 10 == 0:
                logger.info(f"Step {i}/{steps}: Head Cmd=[{pitch:.3f}, {yaw:.3f}]")
        else:
            if i == 0:
                logger.warning(
                    f"HEAD: head_actions is None, skipping head control"
                )

    def _control_lift(self, i, lift_actions, steps):
        """Send control commands to lift."""
        if lift_actions is not None:
            lift_action = self._extract_lift_action(lift_actions, i)
            if lift_action is None:
                if i == 0:
                    logger.warning(
                        f"LIFT: _extract_lift_action returned None at step 0"
                    )
                return
            self._submit_command(
                "lift",
                LiftPosition(position=float(lift_action))
            )
            if i % 10 == 0:
                logger.info(f"Step {i}/{steps}: Lift Cmd={lift_action:.3f}")
        else:
            if i == 0:
                logger.warning(
                    f"LIFT: lift_actions is None, skippinremote_controlg lift control"
                )

    def _dispatch_chassis_trajectory(self, pose_actions):
        """Send one complete navigation chunk instead of one blocking RPC per point."""
        if pose_actions is None or len(pose_actions) == 0:
            logger.warning("CHASSIS: pose_actions is empty, skipping chassis control")
            return

        pose_list = ChassisPositionList()
        for target_pose in pose_actions:
            pose_list.positions.append(
                ChassisPosition(
                    x=float(target_pose[0]),
                    y=float(target_pose[1]),
                    yaw=float(target_pose[2]),
                )
            )
        logger.info(f"CHASSIS: sending trajectory chunk with {len(pose_actions)} points")
        self._submit_command("chassis", pose_list)

    def _execute_control_loop(self, steps, arm1_actions, arm2_actions, head_actions, lift_actions, pose_actions):
        """Schedule commands at 5 ms without waiting for individual SDK RPCs."""
        self._dispatch_chassis_trajectory(pose_actions)
        period_s = 0.005
        deadline = time.monotonic()
        for i in range(steps):
            if self.remote_control:
                logger.info("Remote control enabled; stopping current action chunk")
                break

            self._control_arms(i, arm1_actions, arm2_actions, steps)
            self._control_head(i, head_actions, steps)
            self._control_lift(i, lift_actions, steps)

            deadline += period_s
            remaining = deadline - time.monotonic()
            if remaining > 0:
                time.sleep(remaining)

        dispatcher = self._command_dispatcher
        if dispatcher is None:
            raise RuntimeError("SDK command dispatcher stopped during action execution")
        # Ensure each actuator has applied its newest command before collecting the
        # next observation. Intermediate stale commands may have been coalesced.
        dispatcher.flush(timeout=5.0)

    def _visualize_actions(self, arm1_actions, arm2_actions, head_actions, lift_actions, chassis_actions, chassis_vel_actions=None, raw_arm1=None, raw_arm2=None):
        """Visualize actions."""
        if not self.save_debug_plot:
            return
        if self.plot_dir is None:
            logger.warning("[DEBUG PLOT] Skipped: plot_dir is None (save_debug_plot was False at init?).")
            return
        if self.last_sensor_state is None:
            logger.warning("[DEBUG PLOT] Skipped: last_sensor_state is None (save_debug_plot was False at init?).")
            return

        try:
            # Prepare data
            current_state = self.last_sensor_state

            # Helper to pad or reshape data
            def get_current(key, expected_dim):
                val = current_state.get(key)
                if val is None:
                    return np.zeros(expected_dim)
                return np.array(val).flatten()

            # --- Extract Current State ---
            curr_arm1 = get_current("follow1_pos", 7)
            curr_arm2 = get_current("follow2_pos", 7)
            curr_head = get_current("head_pos", 2)
            curr_lift = get_current("lift", 1)
            curr_chassis_vel = get_current("velocity_decomposed_odom", 3)
            curr_chassis_pos = get_current("car_pose", 3)

            def _to_2d_action(act, expected_dim: int) -> Optional[np.ndarray]:
                """
                Convert action to shape (T, expected_dim).
                - If act is None: return None
                - If 1D:
                  - expected_dim==1: treat as (T,1)
                  - size==expected_dim: treat as (1,expected_dim)
                  - size%expected_dim==0: reshape to (-1,expected_dim)
                - If 2D: return as-is (and we'll pad/trim columns later)
                """
                if act is None:
                    return None
                arr = np.asarray(act)
                if arr.ndim == 0:
                    # Scalar
                    if expected_dim != 1:
                        return np.full((1, expected_dim), np.nan)
                    return arr.reshape(-1, 1)
                if arr.ndim == 1:
                    if expected_dim == 1:
                        return arr.reshape(-1, 1)
                    if arr.size == expected_dim:
                        return arr.reshape(1, expected_dim)
                    if arr.size % expected_dim == 0:
                        return arr.reshape(-1, expected_dim)
                    # Unknown 1D layout, keep as single row and pad later
                    out = np.full((1, expected_dim), np.nan)
                    out[0, : min(expected_dim, arr.size)] = arr[: min(expected_dim, arr.size)]
                    return out
                if arr.ndim >= 2:
                    return arr.reshape(arr.shape[0], -1)
                return None

            def _pad_or_trim_cols(arr2d: Optional[np.ndarray], expected_dim: int) -> Optional[np.ndarray]:
                if arr2d is None:
                    return None
                if arr2d.shape[1] == expected_dim:
                    return arr2d
                out = np.full((arr2d.shape[0], expected_dim), np.nan, dtype=float)
                take = min(expected_dim, arr2d.shape[1])
                out[:, :take] = arr2d[:, :take]
                return out
            def _drop_action0(arr2d: Optional[np.ndarray]) -> Optional[np.ndarray]:
                if arr2d is None:
                    return None
                if arr2d.shape[0] <= 1:
                    return arr2d[:0]  # empty, so plot will just show current pose
                return arr2d[1:]
            pred_arm1_full = _pad_or_trim_cols(_to_2d_action(arm1_actions, 7), 7)
            pred_arm2_full = _pad_or_trim_cols(_to_2d_action(arm2_actions, 7), 7)
            pred_head_full = _pad_or_trim_cols(_to_2d_action(head_actions, 2), 2)
            pred_lift_full = _pad_or_trim_cols(_to_2d_action(lift_actions, 1), 1)
            pred_chassis_vel_full = _pad_or_trim_cols(_to_2d_action(chassis_vel_actions, 3), 3)
            pred_chassis_pos_full = _pad_or_trim_cols(_to_2d_action(chassis_actions, 3), 3)

            pred_arm1 = pred_arm1_full
            pred_arm2 = pred_arm2_full
            pred_head = _drop_action0(pred_head_full)
            pred_lift = _drop_action0(pred_lift_full)
            pred_chassis_vel = pred_chassis_vel_full
            pred_chassis_pos = pred_chassis_pos_full

            def _raw_on_interp_axis(raw_2d, interp_len):
                if raw_2d is None or raw_2d.shape[0] == 0:
                    return None, None
                R = raw_2d.shape[0]
                M = self.interpolate_multiplier
                j_max = min(R, (interp_len - 1) // M) if interp_len > 0 else 0
                if j_max <= 0:
                    return None, None
                x_raw = np.array([j * M for j in range(1, j_max + 1)], dtype=float)
                y_raw = raw_2d[1:j_max + 1]  # skip prepended agent_pos at index 0
                return x_raw, y_raw
            raw_arm1_2d = _pad_or_trim_cols(_to_2d_action(raw_arm1, 7), 7) if raw_arm1 is not None else None
            raw_arm2_2d = _pad_or_trim_cols(_to_2d_action(raw_arm2, 7), 7) if raw_arm2 is not None else None
            L1 = pred_arm1.shape[0] if pred_arm1 is not None and pred_arm1.ndim == 2 else 0
            L2 = pred_arm2.shape[0] if pred_arm2 is not None and pred_arm2.ndim == 2 else 0
            x_raw_1, y_raw_1 = _raw_on_interp_axis(raw_arm1_2d, L1) if raw_arm1_2d is not None else (None, None)
            x_raw_2, y_raw_2 = _raw_on_interp_axis(raw_arm2_2d, L2) if raw_arm2_2d is not None else (None, None)

            dim = 23
            fig, axes = plt.subplots(dim, 1, figsize=(12, 4 * dim))

            action_labels = [
                'Left Arm X', 'Left Arm Y', 'Left Arm Z',  # 0-2
                'Left Arm Roll', 'Left Arm Pitch', 'Left Arm Yaw',  # 3-5
                'Left Gripper',  # 6
                'Right Arm X', 'Right Arm Y', 'Right Arm Z',  # 7-9
                'Right Arm Roll', 'Right Arm Pitch', 'Right Arm Yaw',  # 10-12
                'Right Gripper',  # 13
                'Velocity X (model output)', 'Velocity Y (model output)', 'Velocity Yaw (model output)',  # 14-16
                'Chassis Pos X (integrated)', 'Chassis Pos Y (integrated)', 'Chassis Pos Yaw (integrated)',  # 17-19
                'Height (Lift)',  # 20
                'Head Pitch', 'Head Yaw'  # 21-22
            ]

            # Collect data for plotting
            # Format: [(current_val, pred_seq), ...]

            for i in range(7):
                curr = curr_arm1[i]
                if pred_arm1 is not None and pred_arm1.ndim == 2 and pred_arm1.shape[1] > i:
                    pred = pred_arm1[:, i]
                    x = np.arange(pred.shape[0])  # 0, 1, ..., 800，首点即 agent_pos
                else:
                    pred = np.array([])
                    x = np.array([])

                ax = axes[i]
                ax.plot([0], [curr], "bo", markersize=8, label="current state")
                if pred.size > 0:
                    ax.plot(x, pred, "r.-", label="interpolated trajectory")
                if x_raw_1 is not None and y_raw_1 is not None and y_raw_1.shape[1] > i:
                    ax.plot(x_raw_1, y_raw_1[:, i], "g^", markersize=6, label="raw model output")
                ax.set_title(f"{action_labels[i]}")
                ax.grid(True)
                if i == 0:
                    ax.legend(loc="upper right", fontsize=8)

            # Right Arm (7-13)
            for i in range(7):
                curr = curr_arm2[i]
                if pred_arm2 is not None and pred_arm2.ndim == 2 and pred_arm2.shape[1] > i:
                    pred = pred_arm2[:, i]
                    x = np.arange(pred.shape[0])
                else:
                    pred = np.array([])
                    x = np.array([])

                idx = i + 7
                ax = axes[idx]
                ax.plot([0], [curr], "bo", markersize=8, label="current state")
                if pred.size > 0:
                    ax.plot(x, pred, "r.-", label="interpolated trajectory")
                if x_raw_2 is not None and y_raw_2 is not None and y_raw_2.shape[1] > i:
                    ax.plot(x_raw_2, y_raw_2[:, i], "g^", markersize=6, label="raw model output")
                ax.set_title(f"{action_labels[idx]}")
                ax.grid(True)
                if i == 0:
                    ax.legend(loc="upper right", fontsize=8)

            for i in range(3):
                curr = curr_chassis_vel[i]
                if pred_chassis_vel is not None and pred_chassis_vel.ndim == 2 and pred_chassis_vel.shape[1] > i:
                    pred = pred_chassis_vel[:, i]
                    x = np.arange(pred.shape[0])
                else:
                    pred = np.array([])
                    x = np.array([])

                idx = i + 14
                ax = axes[idx]
                ax.plot([0], [curr], "bo", markersize=8, label="velocity obs fed to model")
                if pred.size > 0:
                    ax.plot(x, pred, "r.-", label="model output velocity")
                ax.set_title(f"{action_labels[idx]}")
                ax.grid(True)
                if i == 0:
                    ax.legend(loc="upper right", fontsize=8)

            for i in range(3):
                curr = curr_chassis_pos[i]
                if pred_chassis_pos is not None and pred_chassis_pos.ndim == 2 and pred_chassis_pos.shape[1] > i:
                    pred = pred_chassis_pos[:, i]
                    x = np.arange(pred.shape[0])
                else:
                    pred = np.array([])
                    x = np.array([])

                idx = i + 17
                ax = axes[idx]
                ax.plot([0], [curr], "bo", markersize=8, label="current chassis pose")
                if pred.size > 0:
                    ax.plot(x, pred, "r.-", label="velocity-integrated pose (interpolated)")
                ax.set_title(f"{action_labels[idx]}")
                ax.grid(True)
                if i == 0:
                    ax.legend(loc="upper right", fontsize=8)

            # Lift (20)
            idx = 20
            curr = curr_lift[0] if len(curr_lift) > 0 else 0
            if pred_lift is not None and pred_lift.ndim == 2 and pred_lift.shape[1] >= 1:
                pred = pred_lift[:, 0]
                x = np.arange(pred.shape[0]) + 1
            else:
                pred = np.array([])
                x = np.array([])

            ax = axes[idx]
            ax.plot([0], [curr], "bo", markersize=8, label="agent_pos")
            if pred.size > 0:
                ax.plot(x, pred, "r.-", label="raw_action(action_before_interpolation)")
            ax.set_title(f"{action_labels[idx]}")
            ax.grid(True)

            # Head (21-22)
            for i in range(2):
                curr = curr_head[i]
                if pred_head is not None and pred_head.ndim == 2 and pred_head.shape[1] > i:
                    pred = pred_head[:, i]
                    x = np.arange(pred.shape[0]) + 1
                else:
                    pred = np.array([])
                    x = np.array([])

                idx = i + 21
                ax = axes[idx]
                ax.plot([0], [curr], "bo", markersize=8, label="agent_pos")
                if pred.size > 0:
                    ax.plot(x, pred, "r.-", label="raw_action(action_before_interpolation)")
                ax.set_title(f"{action_labels[idx]}")
                ax.grid(True)

            plt.tight_layout()
            # Atomic save: write tmp then rename. Use .tmp.png so matplotlib recognizes PNG format.
            save_path = os.path.join(self.plot_dir, f"chunk_{self.plot_counter:04d}.png")
            tmp_path = save_path + ".tmp.png"
            plt.savefig(tmp_path)
            os.replace(tmp_path, save_path)
            plt.close(fig)
            self.plot_counter += 1
            logger.info(f"[DEBUG PLOT] Saved chunk plot: {save_path}")

        except Exception as e:
            logger.warning(f"Failed to visualize actions: {e}")
            try:
                plt.close('all')
            except:
                pass

    def _execute_actions(self, outputs: Dict):
        """Execute actions."""
        # 2. Decode actions
        arm1_actions, arm2_actions = self._decode_arm_actions(outputs)
        (
            head_actions,
            lift_actions,
            chassis_vel_actions,
            car_pose_odom_actions,
        ) = self._decode_auxiliary_actions(outputs)

        # Update last odom actions for next iteration velocity calculation
        self.last_car_pose_odom_actions = car_pose_odom_actions
        # Save raw (pre-interpolation) model output for visualization
        raw_arm1 = np.asarray(arm1_actions).copy() if arm1_actions is not None else None
        raw_arm2 = np.asarray(arm2_actions).copy() if arm2_actions is not None else None

        arm1_actions = self._interpolate_arm_actions(arm1_actions)
        arm2_actions = self._interpolate_arm_actions(arm2_actions)
        if arm1_actions is None or len(arm1_actions) == 0:
            return
        steps = len(arm1_actions)
        dt_model = 1.0 / self.camera_capture_hz
        pose_actions = self._prepare_chassis_trajectory(chassis_vel_actions, car_pose_odom_actions, dt_model)
        if self.save_debug_plot:
            self._visualize_actions(arm1_actions, arm2_actions, head_actions, lift_actions, pose_actions,
            chassis_vel_actions=chassis_vel_actions,
            raw_arm1=raw_arm1,
            raw_arm2=raw_arm2,
            )
        self._execute_control_loop(steps, arm1_actions, arm2_actions, head_actions, lift_actions, pose_actions)
        # Waiting for navigation convergence can add up to five seconds between
        # inference requests. Keep it available for strict waypoint execution,
        # but disable it by default for continuous policy control.
        if (
            self.wait_for_chassis_target
            and pose_actions is not None
            and len(pose_actions) > 0
        ):
            self._wait_for_chassis_target(pose_actions[-1], timeout=5.0)
