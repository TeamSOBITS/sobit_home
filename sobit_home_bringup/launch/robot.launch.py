import math
import os
import subprocess
from ament_index_python.packages import get_package_share_directory, PackageNotFoundError

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, IncludeLaunchDescription, RegisterEventHandler, TimerAction, GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.substitutions import PathJoinSubstitution, LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node, SetRemap

import xacro
import yaml

def _isolated_cpus():
    # Isolated RT cores from the kernel (isolcpus), e.g. '2-7'; empty when the host has none
    try:
        with open('/sys/devices/system/cpu/isolated') as f:
            return f.read().strip()
    except OSError:
        return ''


def _parse_cpu_list(cpus):
    result = set()
    for part in filter(None, cpus.split(',')):
        lo, _, hi = part.partition('-')
        result.update(range(int(lo), int(hi or lo) + 1))
    return result


def _keep_launch_off_isolated_cpus():
    # Every node this launch starts inherits this, so only nodes with an explicit RT prefix reach the isolated cores
    isolated = _parse_cpu_list(_isolated_cpus())
    allowed = os.sched_getaffinity(0) - isolated
    if isolated and allowed:
        os.sched_setaffinity(0, allowed)


def _bool(val):
    """Normalize CLI true/True/1 → True, false/False/0 → False."""
    return val.lower() in ('true', '1', 'yes')


def sim_depth_float_topic(raw_topic):
    """Where a simulator publishes its 32FC1 depth (metres): depth/image_raw -> depth/image_float. sobits_sim_worlds'
    sim_depth_to_mm republishes it as 16UC1 millimetres on the descriptor's raw topic, the encoding of the real
    drivers (and the descriptor's). The hand cameras have no depth in the descriptor (colour-only ELP), so MuJoCo
    renders none for them (mujoco_robot cameras_on)."""
    return raw_topic.replace('_raw', '_float')


def _descriptor_depth_ranges(robot_id):
    """{camera: (min_m, max_m)} of the robot descriptor's depth streams with a range_m"""
    from sobits_robot_descriptor import load
    return {cam.name: tuple(cam.depth.range_m) for cam in load(robot_id).cameras
            if cam.depth and cam.depth.range_m}


def generate_launch_description():
    arg_robot_name = DeclareLaunchArgument('robot_name', default_value='sobit_home')

    arg_enable_lidar = DeclareLaunchArgument('enable_lidar', default_value='true')

    arg_robot_coords_x = DeclareLaunchArgument('robot_coords_x', default_value='0')
    arg_robot_coords_y = DeclareLaunchArgument('robot_coords_y', default_value='0')
    arg_robot_coords_z = DeclareLaunchArgument('robot_coords_z', default_value='0')
    arg_robot_coords_Y = DeclareLaunchArgument('robot_coords_Y', default_value='0')

    arg_simulator                   = DeclareLaunchArgument(
        'simulator', default_value='none',
        description="none (real hardware) | gz | isaac (started externally) | mujoco")
    arg_mujoco_robot                = DeclareLaunchArgument(
        'mujoco_robot', default_value='',
        description='simulator:=mujoco only: robot MJCF spawned into the running mujoco_sim_server '
                    '(sobits_sim_worlds sim_world.launch.py)')
    arg_mujoco_plugins_config       = DeclareLaunchArgument(
        'mujoco_plugins_config', default_value='',
        description="simulator:=mujoco only: camera / lidar settings ('' = this package's config/mujoco_plugins.yaml)")
    arg_enable_display              = DeclareLaunchArgument('enable_display', default_value='false')
    arg_enable_mobile_base          = DeclareLaunchArgument('enable_mobile_base', default_value='true')
    arg_enable_arm_left             = DeclareLaunchArgument('enable_arm_left', default_value='true')
    arg_enable_arm_right            = DeclareLaunchArgument('enable_arm_right', default_value='true')
    arg_enable_hand_left            = DeclareLaunchArgument('enable_hand_left', default_value='true')
    arg_enable_hand_right           = DeclareLaunchArgument('enable_hand_right', default_value='true')
    arg_enable_head                 = DeclareLaunchArgument('enable_head', default_value='true')
    arg_enable_body                 = DeclareLaunchArgument('enable_body', default_value='true')
    arg_enable_head_cam_color       = DeclareLaunchArgument('enable_head_cam_color', default_value='true')
    arg_enable_head_cam_depth       = DeclareLaunchArgument('enable_head_cam_depth', default_value='true')
    arg_enable_hand_left_cam_color  = DeclareLaunchArgument('enable_hand_left_cam_color', default_value='true')
    arg_enable_hand_right_cam_color = DeclareLaunchArgument('enable_hand_right_cam_color', default_value='true')
    arg_hand_left_type              = DeclareLaunchArgument(
        'hand_left_type', default_value='en02_op', choices=['en02_op', 'yubi', 'none'],
        description='Left end effector: en02_op (EN02-OP hand) | yubi (YUBI gripper) | none')
    arg_hand_right_type             = DeclareLaunchArgument(
        'hand_right_type', default_value='en02_op', choices=['en02_op', 'yubi', 'none'],
        description='Right end effector: en02_op (EN02-OP hand) | yubi (YUBI gripper) | none')
    arg_yubi_model                  = DeclareLaunchArgument(
        'yubi_model', default_value='lab', choices=['lab', 'official'],
        description='YUBI build for hand_*_type:=yubi: lab (YUBI4SOBIT_HOME) | official (AIRoA yubi-real2sim)')
    # Head camera model. Selects the URDF camera (camera_head_<type>.urdf.xacro), the driver
    # node and the default config file, so swapping cameras is a one-argument change.
    arg_head_cam_type               = DeclareLaunchArgument(
        'head_cam_type', default_value='orbbec',
        description='Head RGB-D camera model: orbbec (Gemini 336L) | realsense (D415)')
    arg_head_cam_config_file        = DeclareLaunchArgument(
        'head_cam_config_file', default_value='',
        description='Driver config YAML for the head camera. Empty = config/head_camera_<head_cam_type>.yaml')
    arg_enable_teleop          = DeclareLaunchArgument('enable_teleop',          default_value='false')
    arg_enable_rm_motors       = DeclareLaunchArgument('enable_rm_motors',       default_value='true')
    arg_enable_dxl_pro         = DeclareLaunchArgument('enable_dxl_pro',         default_value='true')
    arg_rt_cm_cpu              = DeclareLaunchArgument(
        'rt_cm_cpu', default_value='6',
        description='Isolated core for the controller_manager update thread; shared with the uirobot lift I/O thread (controllers.urdf.xacro)')
    arg_enable_moveit          = DeclareLaunchArgument('enable_moveit',          default_value='true')
    arg_enable_moveit_rviz     = DeclareLaunchArgument('enable_moveit_rviz',     default_value='false')
    arg_enable_tf_prefix       = DeclareLaunchArgument('enable_tf_prefix',       default_value='false')
    arg_enable_action_server   = DeclareLaunchArgument(
        'enable_action_server', default_value='true',
        description='Set false when the action server (with pose config) is started externally, e.g. from doinglaundry.launch.py on the dev PC.')

    # Pose config: prefer rc_doinglaundry override if the package is installed, else library default.
    _lib_config = os.path.join(get_package_share_directory('sobit_home_library'), 'config')
    try:
        _rc_config = get_package_share_directory('rc_doinglaundry')
        _default_pose_config            = os.path.join(_rc_config, 'config', 'pose_list.yaml')
    except PackageNotFoundError:
        _default_pose_config            = os.path.join(_lib_config, 'pose_list.yaml')

    arg_pose_config            = DeclareLaunchArgument(
        'pose_config', default_value=_default_pose_config,
        description='Path to whole-body pose YAML (overridable).')
    arg_right_hand_pose_config = DeclareLaunchArgument(
        'right_hand_pose_config', default_value='',
        description="Path to right-hand pose YAML. '' = the hand type's list in sobit_home_library/config (en02_op)")
    arg_left_hand_pose_config  = DeclareLaunchArgument(
        'left_hand_pose_config', default_value='',
        description="Path to left-hand pose YAML. '' = the hand type's list in sobit_home_library/config (en02_op)")

    return LaunchDescription([
        arg_robot_name,
        arg_enable_lidar,
        arg_robot_coords_x,
        arg_robot_coords_y,
        arg_robot_coords_z,
        arg_robot_coords_Y,
        arg_simulator,
        arg_mujoco_robot,
        arg_mujoco_plugins_config,
        arg_enable_display,
        arg_enable_mobile_base,
        arg_enable_arm_left,
        arg_enable_arm_right,
        arg_enable_hand_left,
        arg_enable_hand_right,
        arg_enable_head,
        arg_enable_body,
        arg_enable_head_cam_color,
        arg_enable_head_cam_depth,
        arg_enable_hand_left_cam_color,
        arg_enable_hand_right_cam_color,
        arg_hand_left_type,
        arg_hand_right_type,
        arg_yubi_model,
        arg_head_cam_type,
        arg_head_cam_config_file,
        arg_enable_teleop,
        arg_enable_rm_motors,
        arg_enable_dxl_pro,
        arg_rt_cm_cpu,
        arg_enable_moveit,
        arg_enable_moveit_rviz,
        arg_enable_tf_prefix,
        arg_enable_action_server,
        arg_pose_config,
        arg_right_hand_pose_config,
        arg_left_hand_pose_config,
        OpaqueFunction(function = launch_gz),
    ])


# Size of the YUBI hand camera render in Isaac (urdf2usd_ros config/sobit_home.yaml, image_width/height)
YUBI_CAM_RENDER = (816, 612)


def _yubi_cam_crop():
    """crop_decimate parameters giving the calibrated ELP frame (yubi_description camera_info file) back from the
    YUBI_CAM_RENDER image, whose centre holds the principal point (urdf2usd_ros utils/camera_info.crop_offset)."""
    with open(os.path.join(get_package_share_directory('yubi_description'), 'config',
                           'elp_fisheye_640x480.yaml')) as f:
        info = yaml.safe_load(f)
    k = info['camera_matrix']['data']
    w, h = YUBI_CAM_RENDER
    return {'offset_x': math.floor(w / 2 - k[2] + 0.5), 'offset_y': math.floor(h / 2 - k[5] + 0.5),
            'width': info['image_width'], 'height': info['image_height']}


def launch_gz(context, *args, **kwargs):
    _keep_launch_off_isolated_cpus()
    robot_name = LaunchConfiguration('robot_name').perform(context)
    bringup_package = 'sobit_home_bringup'

    enable_lidar = _bool(LaunchConfiguration('enable_lidar').perform(context))

    robot_coords_x = LaunchConfiguration('robot_coords_x').perform(context)
    robot_coords_y = LaunchConfiguration('robot_coords_y').perform(context)
    robot_coords_z = LaunchConfiguration('robot_coords_z').perform(context)
    robot_coords_Y = LaunchConfiguration('robot_coords_Y').perform(context)

    enable_mobile_base          = _bool(LaunchConfiguration('enable_mobile_base').perform(context))
    enable_body                 = _bool(LaunchConfiguration('enable_body').perform(context))
    enable_arm_left             = _bool(LaunchConfiguration('enable_arm_left').perform(context))
    enable_arm_right            = _bool(LaunchConfiguration('enable_arm_right').perform(context))
    enable_hand_left            = _bool(LaunchConfiguration('enable_hand_left').perform(context))
    enable_hand_right           = _bool(LaunchConfiguration('enable_hand_right').perform(context))
    enable_head                 = _bool(LaunchConfiguration('enable_head').perform(context))
    enable_head_cam_color       = _bool(LaunchConfiguration('enable_head_cam_color').perform(context))
    enable_head_cam_depth       = _bool(LaunchConfiguration('enable_head_cam_depth').perform(context))
    enable_hand_left_cam_color  = _bool(LaunchConfiguration('enable_hand_left_cam_color').perform(context))
    enable_hand_right_cam_color = _bool(LaunchConfiguration('enable_hand_right_cam_color').perform(context))
    hand_left_type              = LaunchConfiguration('hand_left_type').perform(context)
    hand_right_type             = LaunchConfiguration('hand_right_type').perform(context)
    # The wrist camera is part of the end effector: no hand, no camera
    enable_hand_left_cam_color  = enable_hand_left_cam_color and hand_left_type != 'none'
    enable_hand_right_cam_color = enable_hand_right_cam_color and hand_right_type != 'none'
    yubi_model                  = LaunchConfiguration('yubi_model').perform(context)
    head_cam_type               = LaunchConfiguration('head_cam_type').perform(context).lower()
    head_cam_config_file        = LaunchConfiguration('head_cam_config_file').perform(context)
    enable_display              = _bool(LaunchConfiguration('enable_display').perform(context))
    enable_teleop               = _bool(LaunchConfiguration('enable_teleop').perform(context))
    simulator                   = LaunchConfiguration('simulator').perform(context).strip().lower()
    mujoco_robot                = LaunchConfiguration('mujoco_robot').perform(context)
    enable_rm_motors            = _bool(LaunchConfiguration('enable_rm_motors').perform(context))
    enable_dxl_pro              = _bool(LaunchConfiguration('enable_dxl_pro').perform(context))
    enable_moveit               = _bool(LaunchConfiguration('enable_moveit').perform(context))
    enable_moveit_rviz          = _bool(LaunchConfiguration('enable_moveit_rviz').perform(context))
    enable_tf_prefix            = _bool(LaunchConfiguration('enable_tf_prefix').perform(context))
    enable_action_server        = _bool(LaunchConfiguration('enable_action_server').perform(context))
    pose_config                 = LaunchConfiguration('pose_config').perform(context)
    right_hand_pose_config      = LaunchConfiguration('right_hand_pose_config').perform(context)
    left_hand_pose_config       = LaunchConfiguration('left_hand_pose_config').perform(context)

    if head_cam_type not in ('orbbec', 'realsense'):
        print(f"Unknown head_cam_type '{head_cam_type}'. Use 'orbbec' or 'realsense'.")
        exit(1)
    # enable_gz was a second way to pick Gazebo or real hardware; an unknown launch argument is silently ignored,
    # so fail instead of starting something the caller did not ask for
    if 'enable_gz' in context.launch_configurations:
        print("enable_gz was removed: use simulator:=none (real hardware), gz, isaac or mujoco.")
        exit(1)
    if simulator not in ('none', 'gz', 'isaac', 'mujoco'):
        print(f"Unknown simulator '{simulator}'. Use 'none', 'gz', 'isaac' or 'mujoco'.")
        exit(1)
    if simulator == 'mujoco' and not os.path.isfile(mujoco_robot):
        print(f"simulator:=mujoco needs mujoco_robot:=<robot.xml>; '{mujoco_robot}' does not exist.")
        exit(1)
    enable_gz = simulator == 'gz'
    is_sim = simulator in ('gz', 'isaac', 'mujoco')
    # Isaac's controller_manager lives in the robot USD and only appears once the sim plays;
    # the first switch can land before sim time ticks (Isaac 6.2), so give it a longer window
    spawner_timeout = ['--controller-manager-timeout', '120', '--switch-timeout', '30'] if simulator == 'isaac' else []

    if not head_cam_config_file:
        head_cam_config_file = os.path.join(
            get_package_share_directory(bringup_package), 'config', f'head_camera_{head_cam_type}.yaml')

    # Find Dynamixel Port name from DXL_LOWER_PORT/DXL_UPPER_PORT environment variable
    dxl_x_lower_body_port = ''
    dxl_x_upper_body_port = ''
    dxl_p_upper_body_port = ''
    dxl_x_hand_port = ''
    um_body_port = ''
    um_body_id = ''
    rm_can_port = 'can0'
    # Find USB Cam port name from HOME_CAM_LEFT_PORT/HOME_CAM_RIGHT_PORT environment variable
    cam_left_port = ''
    cam_right_port = ''
    if simulator == 'none':
        dxl_x_lower_body_port = str(os.environ.get('DXL_X_LOWER_PORT'))
        dxl_x_upper_body_port = str(os.environ.get('DXL_X_UPPER_PORT'))
        dxl_p_upper_body_port = str(os.environ.get('DXL_P_UPPER_PORT'))
        dxl_x_hand_port = str(os.environ.get('DXL_X_HAND_PORT'))

        um_body_port = str(os.environ.get('UM_PORT'))
        um_body_id = str(os.environ.get('UM_ID', '5'))
        print('Dynamixel Lower Body Port : ' + dxl_x_lower_body_port)
        print('Dynamixel Upper Body Port : ' + dxl_x_upper_body_port)
        print('Dynamixel PRO Upper Port  : ' + dxl_p_upper_body_port)
        print('Dynamixel Hand Port : ' + dxl_x_hand_port)
        print('Uirobot Gateway Port : ' + um_body_port)
        print('Uirobot Body Node ID : ' + um_body_id)

        if enable_mobile_base and enable_rm_motors:
            # RM_CAN_PORT is resolved in .bashrc from the SH-C31G adapter's USB serial
            # (like the DXL_*_PORT realpath lookups). Unset keeps the historical can0;
            # set-but-empty means the pinned adapter was not found, so fail loudly
            # rather than silently driving through whichever adapter took can0.
            if 'RM_CAN_PORT' in os.environ and not os.environ['RM_CAN_PORT']:
                print('RM_CAN_PORT is empty: the pinned USB-CAN adapter was not found. '
                      'Check its USB connection, then re-source ~/.bashrc.')
                exit(1)
            rm_can_port = os.environ.get('RM_CAN_PORT', 'can0')
            print('RM Motors CAN Port : ' + rm_can_port)

            can_setup_cmds = [
                ['sudo', 'ip', 'link', 'set', rm_can_port, 'down'],
                ['sudo', 'ip', 'link', 'set', rm_can_port, 'type', 'can', 'bitrate', '1000000'],
                # The default 10-frame TX queue jams with ENOBUFS if the bus briefly stops draining
                # Kernel 6.8.1-1065-realtime rejects txqueuelen > 32767 (integer out of range).
                ['sudo', 'ip', 'link', 'set', rm_can_port, 'txqueuelen', '32767'],
                ['sudo', 'ip', 'link', 'set', rm_can_port, 'up'],
            ]
            if any(subprocess.run(cmd).returncode != 0 for cmd in can_setup_cmds):
                print(f'Failed to set up {rm_can_port} interface. Please check CAN adapter connection.')
                exit(1)
            print(f'{rm_can_port} interface is set up.')

            # Powered RM motors broadcast feedback at 1 kHz; a silent bus cannot ACK
            # our frames and ros2_control write() would fail with ENOBUFS (os error 105)
            try:
                subprocess.run(['candump', '-n', '1', rm_can_port],
                               timeout=1.5, stdout=subprocess.DEVNULL, check=True)
                print(f'{rm_can_port} bus is alive (motor feedback detected).')
            except (subprocess.TimeoutExpired, subprocess.CalledProcessError, FileNotFoundError):
                print(f'No traffic on {rm_can_port}. Is the emergency stop released and motor power on?')
                exit(1)

        # Find USB Cam port
        cam_left_port = str(os.environ.get('HOME_CAM_LEFT_PORT'))
        cam_right_port = str(os.environ.get('HOME_CAM_RIGHT_PORT'))
        print(f'USB Cam (Left) : {cam_left_port}')
        print(f'USB Cam (RIGHT) : {cam_right_port}')

    robot_description = os.path.join(get_package_share_directory(
        'sobit_home_description'),
        'robots',
        'sobit_home_robot.urdf.xacro'
    )

    urg_configs = [
        os.path.join(get_package_share_directory(bringup_package), "config", "front_urg_node_param.yaml"),
        os.path.join(get_package_share_directory(bringup_package), "config", "back_urg_node_param.yaml"),
    ]
    merge_scan_config = os.path.join(get_package_share_directory(bringup_package), "config", "laser_scan_merger.yaml")
    swerve_config = os.path.join(get_package_share_directory(bringup_package), "config", "swerve_config.yaml")
    mujoco_plugins_config = (LaunchConfiguration('mujoco_plugins_config').perform(context)
                             or os.path.join(get_package_share_directory(bringup_package), "config", "mujoco_plugins.yaml"))
    hand_left_cam_config  = os.path.join(get_package_share_directory(bringup_package), "config", "hand_left_cam.yaml")
    hand_right_cam_config = os.path.join(get_package_share_directory(bringup_package), "config", "hand_right_cam.yaml")

    xacro_mappings = {
            'robot_name': robot_name,
            'simulator' : simulator,
            'enable_mobile_base': 'True' if enable_mobile_base else 'False',
            'enable_body': 'True' if enable_body else 'False',
            'enable_arm_left': 'True' if enable_arm_left else 'False',
            'enable_arm_right': 'True' if enable_arm_right else 'False',
            'enable_hand_left': 'True' if enable_hand_left else 'False',
            'enable_hand_right': 'True' if enable_hand_right else 'False',
            'enable_head': 'True' if enable_head else 'False',
            'enable_head_cam_color' : 'True' if enable_head_cam_color else 'False',
            'enable_head_cam_depth' : 'True' if enable_head_cam_depth else 'False',
            'head_cam_type': head_cam_type,
            'enable_hand_left_cam_color' : 'True' if enable_hand_left_cam_color else 'False',
            'enable_hand_right_cam_color' : 'True' if enable_hand_right_cam_color else 'False',
            'hand_left_type': hand_left_type,
            'hand_right_type': hand_right_type,
            'yubi_model': yubi_model,
            'enable_rm_motors': 'True' if enable_rm_motors else 'False',
            'enable_dxl_pro': 'True' if enable_dxl_pro else 'False',
            'enable_tf_prefix': 'True' if enable_tf_prefix else 'False',
            'dxl_x_lower_body_port': dxl_x_lower_body_port,
            'dxl_x_upper_body_port': dxl_x_upper_body_port,
            'dxl_p_upper_body_port': dxl_p_upper_body_port,
            'dxl_x_hand_port': dxl_x_hand_port,
            'um_body_port': um_body_port,
            'um_body_id': um_body_id,
            'can_interface': rm_can_port,
        }
    robot_description_config = xacro.process_file(robot_description, mappings=xacro_mappings)

    # Simulators keep every module: robot_description gets the disabled ones frozen at their home pose (full
    # TF, so their sensors keep their frames) and only the enabled modules' ros2_control joints; Gazebo spawns
    # the full model with the disabled joints held. Sensors follow their own flags.
    robot_description_xml = robot_description_config.toxml()
    gz_spawn_file = None
    if is_sim:
        from sobits_sim_worlds import sim_launch
        modules = ('enable_mobile_base', 'enable_body', 'enable_arm_left', 'enable_arm_right',
                   'enable_hand_left', 'enable_hand_right', 'enable_head')
        full = xacro.process_file(robot_description,
                                  mappings=dict(xacro_mappings, **{m: 'True' for m in modules})).toxml()
        if enable_gz:
            gz_spawn_file = sim_launch.gz_full_model(full, robot_description_xml)
        robot_description_xml = sim_launch.frozen_description(full, robot_description_xml)

    robot_state_publisher_params = [
        {"robot_description": robot_description_xml},
        {"use_sim_time": is_sim},
        {"publish_frequency": 50.0},
    ]
    if enable_tf_prefix:
        robot_state_publisher_params.append({"frame_prefix": robot_name + '/'})

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        namespace=robot_name,
        parameters=robot_state_publisher_params,
        output="screen",
    )

    sobits_display_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('sobits_display'),
                'launch',
                'sobits_display.launch.py'
            ])
        ]),
        launch_arguments={
            'robot_type': 'sobit_home',
            'namespace': robot_name,
        }.items(),
        condition=IfCondition('true' if enable_display else 'false'),
    )

    controllers = []
    nodes = []

    controller_config = os.path.join(get_package_share_directory(
        'sobit_home_control'),
        'config',
        'controllers.yaml'
    )

    # RT threads go on one isolated core; nothing is pinned on hosts without isolcpus or in sim.
    # Only the update thread is FIFO, above the async hardware I/O threads (79); executor and DDS threads stay off the RT cores.
    rt_cm_cpu = int(LaunchConfiguration('rt_cm_cpu').perform(context))
    rt_pinning = bool(_isolated_cpus()) and not is_sim
    cm_rt_params = {'thread_priority': 80, 'cpu_affinity': rt_cm_cpu} if rt_pinning else {}

    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        name="controller_manager",
        namespace=robot_name,
        parameters=[
            controller_config,
            # MuJoCo: ros2_control keeps the joints at their URDF limits (not used in Gazebo)
            *([os.path.join(get_package_share_directory('sobit_home_control'), 'config', 'sim_command_limits.yaml')]
              if simulator == 'mujoco' else []),
            {"use_sim_time": is_sim},
            cm_rt_params,
        ],
        remappings=[
            ("controller_manager/robot_description", "robot_description"),
        ],
        output="both",
    )

    if simulator == 'mujoco':
        from sobits_sim_worlds import sim_launch
        # Spawns the robot into the running mujoco_sim_server (deleted again on exit); the controller_manager above
        # reaches it through SimEntitySystem
        mujoco_spawn = sim_launch.mujoco_robot(
            robot_name, mujoco_robot, (robot_coords_x, robot_coords_y, robot_coords_z, robot_coords_Y),
            mujoco_plugins_config,
            {
                'head_camera':       (enable_head_cam_color, enable_head_cam_depth),
                'hand_left_camera':  (enable_hand_left_cam_color, False),   # colour-only ELP
                'hand_right_camera': (enable_hand_right_cam_color, False),
            },
            robot_name + '/' if enable_tf_prefix else '',
            sim_depth_float_topic, lidars_on=enable_lidar)

    if (simulator == 'none' and enable_lidar):
        urg_node = IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('urg_node'),
                    'launch',
                    'multi_urg.launch.py'
                ])
            ]),
            launch_arguments={
                'namespace' : robot_name,
                'lidar_num' : '2',
                'config_file1': urg_configs[0],
                'topic_namespace1': 'lidar_front',
                'config_file2': urg_configs[1],
                'topic_namespace2': 'lidar_back',
                'enable_tf_prefix': 'true' if enable_tf_prefix else 'false',
            }.items()
        )
        controllers.append(urg_node)

    if enable_lidar:
        merge_lidar_node = IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('ros2_laser_scan_merger'),
                    'launch',
                    'merge_2_scan.launch.py'
                ])
            ]),
            launch_arguments={
                'config_file' : merge_scan_config,
                'pointcloud_remapping' : '/' + robot_name + '/lidar_scan/points',
                'scan_remapping': '/' + robot_name + '/lidar_scan',
                'use_sim_time': 'true' if is_sim else 'false',
            }.items()
        )
        controllers.append(merge_lidar_node)

    if enable_mobile_base:
        wheel_steer_position_controller = Node(
            package='controller_manager',
            executable='spawner',
            name='wheel_steer_position_controller',
            namespace=robot_name,
            arguments=[
                'wheel_steer_position_controller',
                '-c', 'controller_manager', '--activate', *spawner_timeout
                ],
        )
        swerve_controller = Node(
            package='sobit_home_control',
            executable='swerve_controller_node',
            name='swerve_controller',
            namespace=robot_name,
            parameters=[
                {'use_sim_time': is_sim},
                swerve_config,
            ],
            output='screen',
        )
        controllers.append(wheel_steer_position_controller)
        if enable_rm_motors:
            wheel_drive_velocity_controller = Node(
                package='controller_manager',
                executable='spawner',
                name='wheel_drive_velocity_controller',
                namespace=robot_name,
                arguments=[
                    'wheel_drive_velocity_controller',
                    '-c', 'controller_manager', '--activate', *spawner_timeout
                    ],
            )
            controllers.append(wheel_drive_velocity_controller)

    if enable_arm_left:
        arm_left_position_controller = Node(
            package='controller_manager',
            executable='spawner',
            name='arm_left_position_controller',
            namespace=robot_name,
            arguments=[
                'arm_left_position_controller',
                '-c', 'controller_manager', '--activate', *spawner_timeout
                ],
        )
        controllers.append(arm_left_position_controller)

    if enable_arm_right:
        arm_right_position_controller = Node(
            package='controller_manager',
            executable='spawner',
            name='arm_right_position_controller',
            namespace=robot_name,
            arguments=[
                'arm_right_position_controller',
                '-c', 'controller_manager', '--activate', *spawner_timeout
                ],
        )
        controllers.append(arm_right_position_controller)

    # YUBI: one driven finger per hand instead of the SOBIT hand joints of controllers.yaml.
    # Not for Isaac: its controller file is generated from the descriptor (urdf2usd_ros).
    yubi_controller_params = [] if simulator == 'isaac' else ['--param-file', os.path.join(
        get_package_share_directory('sobit_home_control'), 'config', 'controllers_yubi.yaml')]

    if enable_hand_left and hand_left_type != 'none':
        hand_left_position_controller = Node(
            package='controller_manager',
            executable='spawner',
            name='hand_left_position_controller',
            namespace=robot_name,
            arguments=[
                'hand_left_position_controller',
                '-c', 'controller_manager', '--activate', *spawner_timeout,
                *(yubi_controller_params if hand_left_type == 'yubi' else []),
                ],
        )
        controllers.append(hand_left_position_controller)

    if enable_hand_right and hand_right_type != 'none':
        hand_right_position_controller = Node(
            package='controller_manager',
            executable='spawner',
            name='hand_right_position_controller',
            namespace=robot_name,
            arguments=[
                'hand_right_position_controller',
                '-c', 'controller_manager', '--activate', *spawner_timeout,
                *(yubi_controller_params if hand_right_type == 'yubi' else []),
                ],
        )
        controllers.append(hand_right_position_controller)

    # Stop controllers of software_estop: loaded inactive, they take over during a software stop.
    # Not for Isaac: its controller file is generated from the descriptor.
    if simulator != 'isaac':
        stop_groups = {
            'head': enable_head, 'body': enable_body, 'arm_left': enable_arm_left, 'arm_right': enable_arm_right,
            'hand_left': enable_hand_left and hand_left_type == 'en02_op',
            'hand_right': enable_hand_right and hand_right_type == 'en02_op',
        }
        yubi_groups = {
            'hand_left': enable_hand_left and hand_left_type == 'yubi',
            'hand_right': enable_hand_right and hand_right_type == 'yubi',
        }
        for name, groups, params in (('stop_controllers', stop_groups, []),
                                     ('stop_controllers_yubi', yubi_groups, yubi_controller_params)):
            stop_controllers = [f'{group}_position_controller_stop' for group, on in groups.items() if on]
            if stop_controllers:
                controllers.append(Node(
                    package='controller_manager',
                    executable='spawner',
                    name=name,
                    namespace=robot_name,
                    arguments=[*stop_controllers, '-c', 'controller_manager', '--inactive', *spawner_timeout, *params],
                ))

    if enable_head:
        head_position_controller = Node(
            package='controller_manager',
            executable='spawner',
            name='head_position_controller',
            namespace=robot_name,
            arguments=[
                'head_position_controller',
                '-c', 'controller_manager', '--activate', *spawner_timeout
                ],
        )
        controllers.append(head_position_controller)

    if enable_body:
        body_position_controller = Node(
            package='controller_manager',
            executable='spawner',
            name='body_position_controller',
            namespace=robot_name,
            arguments=[
                'body_position_controller',
                '-c', 'controller_manager', '--activate', *spawner_timeout
                ],
        )
        controllers.append(body_position_controller)

    gz_spawn_entity_node = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_entity',
        namespace=robot_name,
        arguments=[
            '-file', gz_spawn_file or '',
            '-name', robot_name,
            '-x', robot_coords_x,
            '-y', robot_coords_y,
            '-z', robot_coords_z,
            '-Y', robot_coords_Y,
        ],
        output='screen',
    )

    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        name='joint_state_broadcaster',
        namespace=robot_name,
        arguments=[
            'joint_state_broadcaster',
            '-c', 'controller_manager', *spawner_timeout,
            ],
    )
    delayed_joint_state_broadcaster = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=gz_spawn_entity_node,
            on_exit=joint_state_broadcaster,
        )
    )

    delayed_controllers = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster,
            on_exit=controllers,
        )
    )

    if enable_mobile_base:
        delayed_swerve_controller = RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=controllers[-1],
                on_exit=[swerve_controller],
            )
        )
        nodes.append(delayed_swerve_controller)

    action_server_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('sobit_home_library'),
                'launch',
                'action_server.launch.py'
            ])
        ]),
        launch_arguments={
            'robot_name'             : robot_name,
            'use_sim_time'           : 'true' if is_sim else 'false',
            'simulator'              : simulator,
            'enable_teleop'          : 'true' if enable_teleop else 'false',
            'enable_moveit'          : 'true' if enable_moveit else 'false',
            'enable_moveit_rviz'     : 'true' if enable_moveit_rviz else 'false',
            'enable_tf_prefix'       : 'true' if enable_tf_prefix else 'false',
            'head_cam_type'          : head_cam_type,
            'hand_left_type'         : hand_left_type,
            'hand_right_type'        : hand_right_type,
            'yubi_model'             : yubi_model,
            # Module switches -> SRDF xacro args.
            'enable_mobile_base'     : 'true' if enable_mobile_base else 'false',
            'enable_arm_left'        : 'true' if enable_arm_left else 'false',
            'enable_arm_right'       : 'true' if enable_arm_right else 'false',
            'enable_hand_left'       : 'true' if enable_hand_left else 'false',
            'enable_hand_right'      : 'true' if enable_hand_right else 'false',
            'enable_head'            : 'true' if enable_head else 'false',
            'enable_body'            : 'true' if enable_body else 'false',
            'pose_config'            : pose_config,
            'right_hand_pose_config' : right_hand_pose_config,
            'left_hand_pose_config'  : left_hand_pose_config,
        }.items(),
    )

    # Depth on the colour pixel grid as head_camera/aligned_depth_to_color, the D415 driver's own topic, so
    # pixel-indexed consumers (image_to_position depth_image mode) work with every head camera and Gazebo.
    hc = '/' + robot_name + '/head_camera/'
    head_camera_aligned_depth_node = Node(
        package='depth_image_proc',
        executable='register_node',
        name='head_camera_depth_register',
        namespace=robot_name,
        parameters=[{
            'use_sim_time': is_sim,
            'use_rgb_timestamp': True,  # stamp of the colour image, as the detections made from it carry
            f'qos_overrides.{hc}depth/image_raw.subscription.reliability': 'best_effort',
            f'qos_overrides.{hc}depth/camera_info.subscription.reliability': 'best_effort',
            f'qos_overrides.{hc}color/camera_info.subscription.reliability': 'best_effort',
            f'qos_overrides.{hc}aligned_depth_to_color/image_raw.publisher.reliability': 'best_effort',
            f'qos_overrides.{hc}aligned_depth_to_color/image_raw.publisher.depth': 5,
            f'qos_overrides.{hc}aligned_depth_to_color/image_raw/compressedDepth.publisher.reliability': 'best_effort',
            f'qos_overrides.{hc}aligned_depth_to_color/image_raw/compressedDepth.publisher.depth': 5,
        }],
        remappings=[
            ('depth/image_rect',             hc + 'depth/image_raw'),
            ('depth/camera_info',            hc + 'depth/camera_info'),
            ('rgb/camera_info',              hc + 'color/camera_info'),
            ('depth_registered/image_rect',  hc + 'aligned_depth_to_color/image_raw'),
            ('depth_registered/camera_info', hc + 'aligned_depth_to_color/camera_info'),
        ],
        output='log',
    )

    # Orbbec and simulators: coloured cloud on the colour pixel grid as head_camera/depth/points, like the D415's (ordered_pc),
    # for image_to_position point_cloud mode. The Orbbec driver's own needs hardware D2C, which also aligns depth/image_raw.
    head_camera_point_cloud_node = Node(
        package='depth_image_proc',
        executable='point_cloud_xyzrgb_node',
        name='head_camera_point_cloud',
        namespace=robot_name,
        parameters=[{
            'use_sim_time': is_sim,
            'exact_sync': False,  # approximate pairs exact stamps too (aligned depth carries the colour one)
            f'qos_overrides.{hc}color/image_raw.subscription.reliability': 'best_effort',
            f'qos_overrides.{hc}color/camera_info.subscription.reliability': 'best_effort',
            f'qos_overrides.{hc}aligned_depth_to_color/image_raw.subscription.reliability': 'best_effort',
            f'qos_overrides.{hc}depth/points.publisher.reliability': 'best_effort',
            f'qos_overrides.{hc}depth/points.publisher.depth': 1,
        }],
        remappings=[
            ('rgb/image_rect_color',        hc + 'color/image_raw'),
            ('rgb/camera_info',             hc + 'color/camera_info'),
            ('depth_registered/image_rect', hc + 'aligned_depth_to_color/image_raw'),
            ('points',                      hc + 'depth/points'),
        ],
        output='log',
    )

    # Isaac Sim and MuJoCo render depth from the colour camera, so their depth is already on the colour pixel grid
    # (and carries the colour frame): a second sim_depth_to_mm on the float render publishes it as the aligned topic
    # (16UC1 mm, 0 outside the range, with its own compressedDepth like the register node's), and a relay gives it
    # the colour camera_info.
    aligned_range = _descriptor_depth_ranges('sobit_home')['head_camera'] if is_sim else (0.0, 0.0)
    head_camera_aligned_depth_relays = [
        Node(
            package='sobits_sim_worlds',
            executable='sim_depth_to_mm_node',
            name='head_camera_aligned_depth_to_mm',
            namespace=robot_name,
            remappings=[
                ('depth_float', hc + 'depth/image_float'),
                ('depth',       hc + 'aligned_depth_to_color/image_raw'),
            ],
            parameters=[{
                'use_sim_time': True,
                'min_m': float(aligned_range[0]),
                'max_m': float(aligned_range[1]),
            }],
            output='log',
        ),
        Node(
            package='topic_tools',
            executable='relay',
            name='head_camera_aligned_depth_info_relay',
            namespace=robot_name,
            parameters=[{
                'use_sim_time': True,
                'input_topic':  hc + 'color/camera_info',
                'output_topic': hc + 'aligned_depth_to_color/camera_info',
            }],
            output='log',
        ),
    ]

    # Real hardware head camera. Both drivers publish the same topics under /<robot_name>/head_camera
    # (color/image_raw, depth/image_raw, depth/points) with URDF frame ids, so consumers do not care.
    if simulator == 'none' and (enable_head_cam_color or enable_head_cam_depth):
        if head_cam_type == 'orbbec':
            # Orbbec Gemini 336L. A plain Node instead of gemini_330_series.launch.py, as for the D415: the
            # vendor launch passes only the arguments it declares, and it declares no frame ids (tf prefix).
            cam_tf_prefix = robot_name + '/' if enable_tf_prefix else ''
            head_cam_launch = Node(
                package='orbbec_camera',
                executable='orbbec_camera_node',
                name='head_camera',
                namespace=robot_name + '/head_camera',
                parameters=[
                    head_cam_config_file,
                    {
                        # Frame ids <tf_prefix>head_camera_<stream>[_optical]_frame, as the URDF
                        # (camera_head_orbbec.urdf.xacro) defines them; publish_tf is off.
                        'camera_name': 'head_camera',
                        **{f'{s}_optical_frame_id': f'{cam_tf_prefix}head_camera_{s}_optical_frame'
                           for s in ('color', 'depth', 'left_ir', 'right_ir')},
                        **{f'head_camera_{s}_frame_id': f'{cam_tf_prefix}head_camera_{s}_frame'
                           for s in ('color', 'depth', 'left_ir', 'right_ir')},
                        'enable_color': enable_head_cam_color,
                        'enable_depth': enable_head_cam_depth,
                        # With colour on, depth/points comes from head_camera_point_cloud on the colour grid
                        'enable_point_cloud': enable_head_cam_depth and not enable_head_cam_color,
                    },
                ],
                ros_arguments=['--log-level', 'warn'],
                # The driver needs ~6-8 s after SIGINT to close the device; launch's default 5 s SIGTERM cuts that short
                sigterm_timeout='15',
                emulate_tty=True,
                output='screen',
            )
        else:
            # Intel RealSense D415. A plain Node instead of rs_launch.py so the process can be
            # pinned like every other non-RT node and its topics remapped onto the Orbbec names.
            head_cam_launch = Node(
                package='realsense2_camera',
                executable='realsense2_camera_node',
                name='head_camera',
                namespace=robot_name,
                parameters=[
                    head_cam_config_file,
                    {
                        # Frame ids are <tf_prefix><camera_name>_<stream>_optical_frame; the
                        # URDF (camera_head_realsense.urdf.xacro) defines them, publish_tf is off.
                        'camera_name': 'head_camera',
                        'tf_prefix': robot_name + '/' if enable_tf_prefix else '',
                        'enable_color': enable_head_cam_color,
                        'enable_depth': enable_head_cam_depth,
                        # With colour on, depth/points comes from head_camera_point_cloud on the colour grid
                        # (the driver's cloud is made before alignment, on the depth grid)
                        'pointcloud.enable': enable_head_cam_depth and not enable_head_cam_color,
                    },
                ],
                remappings=[
                    ('~/depth/image_rect_raw',                 '~/depth/image_raw'),
                    ('~/depth/image_rect_raw/compressed',      '~/depth/image_raw/compressed'),
                    ('~/depth/image_rect_raw/compressedDepth', '~/depth/image_raw/compressedDepth'),
                    ('~/depth/image_rect_raw/theora',          '~/depth/image_raw/theora'),
                    ('~/depth/image_rect_raw/zstd',            '~/depth/image_raw/zstd'),
                    ('~/depth/color/points',                   '~/depth/points'),
                ],
                ros_arguments=['--log-level', 'warn'],
                emulate_tty=True,
                output='screen',
            )
        nodes.append(head_cam_launch)
        # The D415 driver aligns depth itself (align_depth.enable)
        if enable_head_cam_color and enable_head_cam_depth:
            nodes.append(head_camera_point_cloud_node)
        if head_cam_type == 'orbbec' and enable_head_cam_color and enable_head_cam_depth:
            nodes.append(head_camera_aligned_depth_node)
        if head_cam_type != 'orbbec' and enable_head_cam_color and enable_head_cam_depth:
            # D415: depth started together with color sometimes comes up with ~6% fewer valid pixels
            # for the whole session; restarting depth alone once the node is up clears it.
            cam = f'/{robot_name}/head_camera'
            restart_depth = (
                f'for i in $(seq 1 30); do ros2 param set {cam} enable_depth false >/dev/null 2>&1 && break; sleep 1; done; '
                f'sleep 1; for i in $(seq 1 10); do ros2 param set {cam} enable_depth true >/dev/null 2>&1 && break; sleep 1; done'
            )
            nodes.append(RegisterEventHandler(OnProcessStart(
                target_action=head_cam_launch,
                on_start=[TimerAction(period=8.0, actions=[
                    ExecuteProcess(cmd=['bash', '-c', restart_depth], name='head_camera_depth_restart', output='log')])],
            )))

    # Only the sensors that are on (their own enable flags; a disabled module keeps its sensors)
    ns = "/" + robot_name
    gz_cameras = [cam for cam, on in (('head_camera', enable_head_cam_color),
                                      ('hand_left_camera', enable_hand_left_cam_color),
                                      ('hand_right_camera', enable_hand_right_cam_color)) if on]
    # YUBI wrist cameras are Gazebo wide-angle cameras: they ignore gz_frame_id and publish a pinhole camera_info,
    # so only their image is bridged (color_gz) and camera_info_from_file republishes it as the real usb_cam
    # does: optical frame + yubi_description's ELP calibration.
    # TODO(deprecate): gz-sensors #708 (frame_id, merged, unreleased) and #592 / PR #702 (camera_info, draft); once
    # both are in the Jazzy gz-sensors vendor package, bridge these cameras like the others and drop the node.
    gz_fisheyes = [f'hand_{side}_camera' for side, t in (('left', hand_left_type), ('right', hand_right_type))
                   if t == 'yubi' and f'hand_{side}_camera' in gz_cameras]
    gz_cameras = [cam for cam in gz_cameras if cam not in gz_fisheyes]
    gz_lidars = ['lidar_front', 'lidar_back'] if enable_lidar else []
    gz_bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='parameter_bridge',
        namespace=robot_name,
        # NOTE: head_camera/depth/points is NOT bridged from gz. gz emits the
        # cloud in BODY convention (+X fwd), which does not match the real cam
        arguments=[a for cam in gz_cameras for a in (
                       f"{ns}/{cam}/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
                       f"{ns}/{cam}/color@sensor_msgs/msg/Image[gz.msgs.Image")]
                  + [f"{ns}/{cam}/color@sensor_msgs/msg/Image[gz.msgs.Image" for cam in gz_fisheyes]
                  + [a for lidar in gz_lidars for a in (
                       f"{ns}/{lidar}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
                       f"{ns}/{lidar}/scan/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked")],
        remappings=[r for cam in gz_cameras for r in (
                        (f"{ns}/{cam}/camera_info", f"{ns}/{cam}/color/camera_info"),
                        (f"{ns}/{cam}/color", f"{ns}/{cam}/color/image_raw"))]
                   + [(f"{ns}/{cam}/color", f"{ns}/{cam}/color_gz/image_raw") for cam in gz_fisheyes],
        parameters=[{'use_sim_time': True,
                     **{f'qos_overrides.{ns}/{cam}/color/image_raw.publisher.{k}': v
                        for cam in gz_cameras for k, v in (('reliability', 'best_effort'), ('depth', 1))},
                     **{f'qos_overrides.{ns}/{cam}/color_gz/image_raw.publisher.{k}': v
                        for cam in gz_fisheyes for k, v in (('reliability', 'best_effort'), ('depth', 1))}}],
        output='screen'
    )
    gz_fisheye_nodes = [
        Node(
            package='sobit_home_bringup',
            executable='camera_info_from_file.py',
            name=f'{cam}_info',
            namespace=robot_name,
            remappings=[('image_in', f'{ns}/{cam}/color_gz/image_raw'),
                        ('image', f'{ns}/{cam}/color/image_raw'),
                        ('camera_info', f'{ns}/{cam}/color/camera_info')],
            parameters=[{'use_sim_time': True,
                         'camera_info_url': 'package://yubi_description/config/elp_fisheye_640x480.yaml',
                         'frame_id': (robot_name + '/' if enable_tf_prefix else '') + f'{cam}_optical_frame'}],
            output='log',
        )
        for cam in gz_fisheyes
    ]

    # Bridge the depth IMAGE and stamp it with the OPTICAL frame_id. This image is the
    # single source of truth for everything 3D in sim:
    #   - MoveIt's DepthImageOctomapUpdater deprojects it via camera_info (optical
    #     convention), so its header MUST be head_camera_depth_optical_frame.
    #   - depth_image_proc regenerates the point cloud from it (below), inheriting the
    #     same optical frame -> matches the real Orbbec driver exactly.
    # The ros_gz_bridge `override_frame_id` param relabels header.frame_id for every
    # topic this node bridges (here: only the depth image). gz's own gz_frame_id is
    # left at head_camera_depth_frame in the SDF and is now irrelevant on the ROS side.
    gz_bridge_depth_image_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='parameter_bridge_depth_image',
        namespace=robot_name,
        arguments=[
            "/" + robot_name + "/head_camera/depth/image" + "@sensor_msgs/msg/Image" + "[gz.msgs.Image",
            "/" + robot_name + "/head_camera/depth/camera_info" + "@sensor_msgs/msg/CameraInfo" + "[gz.msgs.CameraInfo",
        ],
        remappings=[
            ("/" + robot_name + "/head_camera/depth/image", "/" + robot_name + "/head_camera/depth/image_float"),
            ("/" + robot_name + "/head_camera/depth/camera_info", "/" + robot_name + "/head_camera/depth/gz_camera_info"),
        ],
        parameters=[{
            'use_sim_time': True,
            'override_frame_id': 'head_camera_depth_optical_frame',
            f'qos_overrides./{robot_name}/head_camera/depth/image_float.publisher.reliability': 'best_effort',
            f'qos_overrides./{robot_name}/head_camera/depth/image_float.publisher.depth': 1,
            f'qos_overrides./{robot_name}/head_camera/depth/gz_camera_info.publisher.reliability': 'best_effort',
            f'qos_overrides./{robot_name}/head_camera/depth/gz_camera_info.publisher.depth': 1,
        }],
        output='screen'
    )

    # gz-sim treats two cameras on one (lumped) link as a stereo pair and writes the baseline into the
    # depth camera_info's P (Tx = -fx*0.024). Zero it, like the real drivers: else register cancels the TF.
    head_camera_depth_info_node = Node(
        package='topic_tools',
        executable='transform',
        name='head_camera_depth_info_tx_zero',
        namespace=robot_name,
        arguments=[
            '/' + robot_name + '/head_camera/depth/gz_camera_info',
            '/' + robot_name + '/head_camera/depth/camera_info',
            'sensor_msgs/msg/CameraInfo',
            "[setattr(m, 'p', [*m.p[:3], 0.0, *m.p[4:7], 0.0, *m.p[8:]]), m][1]",
            '--qos-profile', 'sensor_data',
        ],
        parameters=[{'use_sim_time': True}],
        output='log',
    )

    # Regenerate the depth point cloud on the ROS side from the depth image +
    # camera_info, exactly as the real cam does.
    head_camera_point_cloud_xyz_node = Node(
        package='depth_image_proc',
        executable='point_cloud_xyz_node',
        name='head_camera_point_cloud_xyz',
        namespace=robot_name,
        parameters=[{
            'use_sim_time': True,
            f'qos_overrides./{robot_name}/head_camera/depth/image_raw.subscription.reliability': 'best_effort',
            f'qos_overrides./{robot_name}/head_camera/depth/camera_info.subscription.reliability': 'best_effort',
            f'qos_overrides./{robot_name}/head_camera/depth/points.publisher.reliability': 'best_effort',
            f'qos_overrides./{robot_name}/head_camera/depth/points.publisher.depth': 1,
        }],
        remappings=[
            ("image_rect",  "/" + robot_name + "/head_camera/depth/image_raw"),
            ("camera_info", "/" + robot_name + "/head_camera/depth/camera_info"),
            ("points",      "/" + robot_name + "/head_camera/depth/points"),
        ],
        output='screen'
    )

    # Every simulator renders 32FC1 depth in metres on head_camera/depth/image_float; sobits_sim_worlds'
    # sim_depth_to_mm republishes it on depth/image_raw as the real driver publishes it, 16UC1 mm with 0 outside the
    # camera's range (the simulators cannot clip depth per camera without clipping colour too), for the point cloud
    # and compressedDepth (its own image_transport publisher; lossless PNG for 16UC1).
    head_depth_range = _descriptor_depth_ranges('sobit_home')['head_camera'] if is_sim else (0.0, 0.0)
    head_camera_depth_to_mm_node = Node(
        package='sobits_sim_worlds',
        executable='sim_depth_to_mm_node',
        name='head_camera_depth_to_mm',
        namespace=robot_name,
        remappings=[
            ('depth_float', '/' + robot_name + '/head_camera/depth/image_float'),
            ('depth',       '/' + robot_name + '/head_camera/depth/image_raw'),
        ],
        parameters=[{
            'use_sim_time': True,
            'min_m': float(head_depth_range[0]),
            'max_m': float(head_depth_range[1]),
        }],
        output='log'
    )

    # Isaac + YUBI: RTX draws the fisheye in a circle of the image width, the real ELP frame is
    # filled to its corners. The USD renders YUBI_CAM_RENDER on color_full with the principal point at its
    # centre (urdf2usd_ros config/sobit_home.yaml); this crops the calibrated frame back onto color.
    yubi_crop = _yubi_cam_crop() if 'yubi' in (hand_left_type, hand_right_type) else None
    yubi_hand_cam_crop_nodes = [
        Node(
            package='image_proc',
            executable='crop_decimate_node',
            name=f'hand_{side}_camera_crop',
            namespace=robot_name,
            remappings=[
                ('in/image_raw',    f'/{robot_name}/hand_{side}_camera/color_full/image_raw'),
                ('in/camera_info',  f'/{robot_name}/hand_{side}_camera/color_full/camera_info'),
                ('out/image_raw',   f'/{robot_name}/hand_{side}_camera/color/image_raw'),
                ('out/camera_info', f'/{robot_name}/hand_{side}_camera/color/camera_info'),
            ],
            parameters=[{
                'use_sim_time': True,
                **yubi_crop,
                'image_transport': 'raw',
            }],
            output='log',
        )
        for side, hand_type, enabled in (('left', hand_left_type, enable_hand_left_cam_color),
                                         ('right', hand_right_type, enable_hand_right_cam_color))
        if hand_type == 'yubi' and enabled
    ]

    # gz and MuJoCo publish float depth only: 16UC1 depth, points and compressedDepth come from the ROS side.
    # With colour on, depth/points is the coloured cloud from the aligned depth (head_camera_point_cloud_node).
    depth_nodes = [head_camera_depth_to_mm_node] + (
        [head_camera_point_cloud_node] if enable_head_cam_color else [head_camera_point_cloud_xyz_node])

    # MuJoCo's CameraPlugin has one camera_info (color); depth_image_proc needs depth/camera_info
    mujoco_depth_info_relay = Node(
        package='topic_tools',
        executable='relay',
        name='head_camera_depth_info_relay',
        namespace=robot_name,
        parameters=[{
            'use_sim_time': True,
            'input_topic':  '/' + robot_name + '/head_camera/color/camera_info',
            'output_topic': '/' + robot_name + '/head_camera/depth/camera_info',
        }],
        output='log',
    )

    # Republish raw sim images as compressed (JPEG) for each enabled camera
    color_compressed_nodes = []
    for cam_name, enabled in [
        ('head_camera',       enable_head_cam_color),
        ('hand_left_camera',  enable_hand_left_cam_color),
        ('hand_right_camera', enable_hand_right_cam_color),
    ]:
        if enabled:
            color_compressed_nodes.append(Node(
                package='image_transport',
                executable='republish',
                name=cam_name + '_compressed_republisher',
                namespace=robot_name,
                remappings=[
                    ('in',              '/' + robot_name + '/' + cam_name + '/color/image_raw'),
                    ('out/compressed',  '/' + robot_name + '/' + cam_name + '/color/image_raw/compressed'),
                ],
                parameters=[{
                    'use_sim_time': True,
                    'in_transport': 'raw',
                    'out_transport': 'compressed',
                    f'qos_overrides./{robot_name}/{cam_name}/color/image_raw.subscription.reliability': 'best_effort',
                    f'qos_overrides./{robot_name}/{cam_name}/color/image_raw/compressed.publisher.reliability': 'best_effort',
                }],
                output='log',
            ))

    # Real hardware: ELP wrist cameras via usb_cam
    if simulator == 'none':
        hand_left_cam_node = Node(
            package='usb_cam',
            executable='usb_cam_node_exe',
            name='hand_left_camera',
            namespace=robot_name + '/hand_left_camera',
            parameters=[
                hand_left_cam_config,
                {"video_device": cam_left_port},
                {"frame_id": (robot_name + '/' if enable_tf_prefix else '') + 'hand_left_camera_optical_frame'},
                # Best-effort, shallow queue: a slow subscriber drops frames instead of stalling capture
                {
                    f'qos_overrides./{robot_name}/hand_left_camera/color/image_raw.publisher.reliability': 'best_effort',
                    f'qos_overrides./{robot_name}/hand_left_camera/color/image_raw.publisher.depth': 5,
                    f'qos_overrides./{robot_name}/hand_left_camera/color/image_raw/compressed.publisher.reliability': 'best_effort',
                    f'qos_overrides./{robot_name}/hand_left_camera/color/image_raw/compressed.publisher.depth': 5,
                },
                ],
            remappings=[
                ('image_raw', 'color/image_raw'),
                ('image_raw/compressed', 'color/image_raw/compressed'),
                ('image_raw/compressedDepth', 'color/image_raw/compressedDepth'),
                ('image_raw/theora', 'color/image_raw/theora'),
                ('image_raw/zstd', 'color/image_raw/zstd'),
                ('camera_info', 'color/camera_info'),
            ],
            output='log',
        )

        hand_right_cam_node = Node(
            package='usb_cam',
            executable='usb_cam_node_exe',
            name='hand_right_camera',
            namespace=robot_name + '/hand_right_camera',
            parameters=[
                hand_right_cam_config,
                {"video_device": cam_right_port},
                {"frame_id": (robot_name + '/' if enable_tf_prefix else '') + 'hand_right_camera_optical_frame'},
                {
                    f'qos_overrides./{robot_name}/hand_right_camera/color/image_raw.publisher.reliability': 'best_effort',
                    f'qos_overrides./{robot_name}/hand_right_camera/color/image_raw.publisher.depth': 5,
                    f'qos_overrides./{robot_name}/hand_right_camera/color/image_raw/compressed.publisher.reliability': 'best_effort',
                    f'qos_overrides./{robot_name}/hand_right_camera/color/image_raw/compressed.publisher.depth': 5,
                },
            ],
            remappings=[
                ('image_raw', 'color/image_raw'),
                ('image_raw/compressed', 'color/image_raw/compressed'),
                ('image_raw/compressedDepth', 'color/image_raw/compressedDepth'),
                ('image_raw/theora', 'color/image_raw/theora'),
                ('image_raw/zstd', 'color/image_raw/zstd'),
                ('camera_info', 'color/camera_info'),
            ],
            output='log',
        )

    # action_server_launch is delayed until the drive stack is ready
    if enable_action_server:
        if enable_mobile_base:
            delayed_action_server = RegisterEventHandler(
                event_handler=OnProcessStart(
                    target_action=swerve_controller,
                    on_start=[action_server_launch],
                )
            )
        elif controllers:
            delayed_action_server = RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=controllers[-1],
                    on_exit=[action_server_launch],
                )
            )
        else:
            delayed_action_server = action_server_launch

    if enable_gz:
        nodes.append(gz_bridge_node)
        nodes += gz_fisheye_nodes
        nodes.append(gz_spawn_entity_node)
        nodes.append(delayed_joint_state_broadcaster)
        if controllers:
            nodes.append(delayed_controllers)
        if enable_action_server:
            nodes.append(delayed_action_server)

        if enable_head_cam_depth:
            nodes.append(gz_bridge_depth_image_node)
            nodes.append(head_camera_depth_info_node)
            nodes += depth_nodes
            if enable_head_cam_color:
                nodes.append(head_camera_aligned_depth_node)

        nodes += color_compressed_nodes
    elif simulator == 'isaac':
        # The robot USD's OmniGraphs publish cameras (H.264 included), lidars, /clock and host
        # controller_manager; spawners start directly and wait for it to appear after play.
        nodes.append(joint_state_broadcaster)
        if controllers:
            nodes.append(delayed_controllers)
        if enable_action_server:
            nodes.append(delayed_action_server)

        if enable_head_cam_depth:
            # The bringup switches the USD's cloud off (isaac_graphs_off): depth/points comes from depth_nodes
            nodes += depth_nodes
            if enable_head_cam_color:
                nodes += head_camera_aligned_depth_relays
        nodes += yubi_hand_cam_crop_nodes
    else:
        # Real hardware / MuJoCo: serialize startup so control_node doesn't race
        # robot_state_publisher for 'robot_description' and spawners don't pile up.
        delayed_control_node = RegisterEventHandler(
            event_handler=OnProcessStart(
                target_action=robot_state_publisher_node,
                on_start=[control_node],
            )
        )
        if simulator == 'mujoco':
            # the hardware connects only once the robot is spawned: spawners started earlier fail to configure
            hardware_ready = sim_launch.wait_hardware_active(robot_name)
            delayed_joint_state_broadcaster_real = GroupAction([
                RegisterEventHandler(OnProcessStart(target_action=control_node, on_start=[hardware_ready])),
                RegisterEventHandler(OnProcessExit(
                    target_action=hardware_ready,
                    on_exit=lambda event, _: [joint_state_broadcaster] if event.returncode == 0 else [])),
            ])
        else:
            delayed_joint_state_broadcaster_real = RegisterEventHandler(
                event_handler=OnProcessStart(
                    target_action=control_node,
                    on_start=[joint_state_broadcaster],
                )
            )
        delayed_controllers_real = RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=joint_state_broadcaster,
                on_exit=controllers,
            )
        )
        nodes.append(delayed_control_node)
        nodes.append(delayed_joint_state_broadcaster_real)
        # OnProcessExit with an empty action list raises in launch once the spawner exits
        if controllers:
            nodes.append(delayed_controllers_real)
        if enable_action_server:
            nodes.append(delayed_action_server)
        if simulator == 'mujoco':
            nodes.append(mujoco_spawn)
            if enable_head_cam_depth:
                nodes.append(mujoco_depth_info_relay)
                nodes += depth_nodes
                if enable_head_cam_color:
                    nodes += head_camera_aligned_depth_relays
            nodes += color_compressed_nodes
        else:
            if enable_hand_left_cam_color:
                nodes.append(hand_left_cam_node)
            if enable_hand_right_cam_color:
                nodes.append(hand_right_cam_node)
    nodes.append(robot_state_publisher_node)
    nodes.append(sobits_display_launch)

    return nodes
