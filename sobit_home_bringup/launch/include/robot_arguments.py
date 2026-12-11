"""SOBIT HOME's own launch arguments (modules, sensors, options) and Isaac Sim hooks, for sim_minimal and real_minimal.

The arguments common to all robots (robot_name, world_model, spawn pose, enable_viz, ...) come from
sobits_sim_worlds.sim_launch.common_arguments; sim is gz | isaac | mujoco | real.
"""
import os

from launch.actions import DeclareLaunchArgument

from sobits_sim_worlds import sim_launch as sl

ROBOT_NAME = 'sobit_home'
ENABLE_TF_PREFIX = 'false'
HAND_TYPES = ['en02_op', 'yubi', 'none']
YUBI_MODELS = ['lab', 'official']


def module_arguments(sim):
    real = sim == 'real'
    args = [
        DeclareLaunchArgument('enable_teleop', default_value='false', description='Start the teleop node'),
        DeclareLaunchArgument('enable_mobile_base', default_value='true', description='Module: swerve base (+ lidars)'),
        DeclareLaunchArgument('enable_body', default_value='true', description='Module: body lift'),
        DeclareLaunchArgument('enable_arm_left', default_value='true',
                              description='Module: left arm (+ left hand camera)'),
        DeclareLaunchArgument('enable_arm_right', default_value='true',
                              description='Module: right arm (+ right hand camera)'),
        DeclareLaunchArgument('enable_hand_left', default_value='true', description='Module: left hand'),
        DeclareLaunchArgument('enable_hand_right', default_value='true', description='Module: right hand'),
        DeclareLaunchArgument('hand_left_type', default_value='en02_op', choices=HAND_TYPES,
                              description='Left end effector: en02_op | yubi | none'),
        DeclareLaunchArgument('hand_right_type', default_value='en02_op', choices=HAND_TYPES,
                              description='Right end effector: en02_op | yubi | none'),
        DeclareLaunchArgument('fix_base', default_value='false', choices=['true', 'false'],
                              description='Isaac only: weld the base to the world (robot spawned at the '
                                          'origin), for manipulation tests against fixed-base references'),
        DeclareLaunchArgument('yubi_model', default_value='lab', choices=YUBI_MODELS,
                              description='YUBI build for hand_*_type:=yubi: lab (YUBI4SOBIT_HOME) | official '
                                          '(AIRoA yubi-real2sim); same link and joint names'),
        DeclareLaunchArgument('enable_head', default_value='true', description='Module: pan-tilt head (+ head camera)'),
        DeclareLaunchArgument('enable_head_cam_color', default_value='true',
                              description='Sensor: head camera color stream'),
        DeclareLaunchArgument('enable_head_cam_depth', default_value='true',
                              description='Sensor: head camera depth stream (+ points)'),
        DeclareLaunchArgument('enable_hand_left_cam_color', default_value='true', description='Sensor: left hand camera'),
        DeclareLaunchArgument('enable_hand_right_cam_color', default_value='true',
                              description='Sensor: right hand camera'),
        DeclareLaunchArgument('head_cam_type', default_value='orbbec',
                              description='Head RGB-D camera model: orbbec (Gemini 336L) | realsense (D415)'),
        DeclareLaunchArgument('enable_lidar', default_value='true',
                              description='Sensor: front + back lidars and the scan merger'),
        DeclareLaunchArgument('enable_display', default_value='true' if real else 'false',
                              description='Start sobits_display'),
        DeclareLaunchArgument('enable_moveit', default_value='true', description='Start MoveIt'),
        DeclareLaunchArgument('enable_moveit_rviz', default_value='false',
                              description="MoveIt's own planning-scene RViz"),
    ]
    if sim == 'mujoco':
        args.append(DeclareLaunchArgument(
            'mujoco_plugins_config', default_value='',
            description="mujoco_ros2_control plugins YAML ('' = sobit_home_bringup/config/mujoco_plugins.yaml)"))
    if real:
        args += [
            DeclareLaunchArgument('enable_rm_motors', default_value='true', description='Real: RoboMaster motors'),
            DeclareLaunchArgument('enable_dxl_pro', default_value='true', description='Real: Dynamixel PRO servos'),
        ]
    return args


# ---------------------------------------------------------------- Isaac Sim (sobits_sim_worlds.sim_launch)

def isaac_robot_usd(context, root):
    """End effectors are variants of one robot USD; a selection layer picks them and their controllers."""
    hands = [sl.arg(context, f'hand_{side}_type') for side in ('left', 'right')]
    # the official YUBI build is its own end-effector variant (yubi_official) of the same export
    if sl.arg(context, 'yubi_model') == 'official':
        hands = ['yubi_official' if h == 'yubi' else h for h in hands]
    usd = sl.robot_asset(context, root, 'usd')
    # fix_base: a selection layer with the base welded to the world, made per combination by
    # sobits_sim_worlds export/_staging_fixed_base/make_fixed_base_selection.py
    fixed = '_fixed' if sl.is_true(sl.arg(context, 'fix_base')) else ''
    # USD exports up to 2026-12 name the EN02-OP hand 'sobit'; drop this once re-exported
    hands = ['sobit' if h == 'en02_op' else h for h in hands]
    if hands == ['sobit', 'sobit'] and not fixed:
        return usd
    name = sl.arg(context, 'robot_name')
    return os.path.join(os.path.dirname(usd) + '_ee', name, 'select', f"{name}_{'_'.join(hands)}{fixed}.usda")


def isaac_graphs_off(context):
    """Sensor graphs of the robot USD for the disabled sensor flags (names follow the descriptor sensors).
    Sensors follow only their own flags, also on a disabled module."""
    graphs = sl.camera_graphs(context, 'head_camera', 'enable_head_cam_color', 'enable_head_cam_depth')
    for side in ('left', 'right'):
        if not sl.is_true(sl.arg(context, f'enable_hand_{side}_cam_color')):
            graphs.append(f'ROS2_Camera_hand_{side}_camera')
    if not sl.is_true(sl.arg(context, 'enable_lidar')):
        graphs += ['ROS2_Lidar_lidar_front', 'ROS2_Lidar_lidar_back']
    return graphs
