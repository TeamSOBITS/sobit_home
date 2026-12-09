"""SOBIT HOME's own launch arguments (modules, sensors, options), shared by every *_minimal launcher.

The arguments common to all robots (robot_name, world_model, spawn pose, enable_viz, ...) come from
sobits_sim_worlds.sim_launch.common_arguments; sim is gz | isaac | mujoco | real.
"""
from launch.actions import DeclareLaunchArgument

ROBOT_NAME = 'sobit_home'
ENABLE_TF_PREFIX = 'false'
HAND_TYPES = ['sobit', 'yubi', 'none']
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
        DeclareLaunchArgument('hand_left_type', default_value='sobit', choices=HAND_TYPES,
                              description='Left end effector: sobit | yubi | none'),
        DeclareLaunchArgument('hand_right_type', default_value='sobit', choices=HAND_TYPES,
                              description='Right end effector: sobit | yubi | none'),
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
        # Gazebo keeps the pose of the existing datasets; Isaac and MuJoCo use the CAD-corrected one
        DeclareLaunchArgument('hand_cam_pose', default_value='fixed' if sim in ('isaac', 'mujoco') else 'legacy',
                              choices=['legacy', 'fixed'],
                              description='Hand camera pose: legacy (pose used by existing datasets) or fixed '
                                          '(CAD-corrected)'),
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
    if sim == 'gz':
        args.append(DeclareLaunchArgument(
            'hand_cam_res', default_value='real', choices=['real', 'legacy'],
            description='Hand camera image: real (640x480) or legacy (640x400, HFOV 126 deg, existing datasets)'))
    if real:
        args += [
            DeclareLaunchArgument('enable_rm_motors', default_value='true', description='Real: RoboMaster motors'),
            DeclareLaunchArgument('enable_dxl_pro', default_value='true', description='Real: Dynamixel PRO servos'),
        ]
    return args
