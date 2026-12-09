import importlib.util
import os
import string

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, ComposableNodeContainer, LoadComposableNodes
from launch_ros.substitutions import FindPackageShare
from launch_ros.descriptions import ComposableNode
from moveit_configs_utils import MoveItConfigsBuilder


def _load_warehouse_db_launch():
    """Import warehouse_db.launch.py, which sits beside this file.

    Launch files are not importable as modules, so the backend registry is
    loaded by path instead of being duplicated here.
    """
    path = os.path.join(os.path.dirname(os.path.realpath(__file__)),
                        'warehouse_db.launch.py')
    spec = importlib.util.spec_from_file_location('sobit_home_warehouse_db', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


_warehouse_db = _load_warehouse_db_launch()
WAREHOUSE_BACKENDS = _warehouse_db.WAREHOUSE_BACKENDS
warehouse_parameters = _warehouse_db.warehouse_parameters


# Which enable_* flag owns each entry of moveit_controllers.yaml.
_CONTROLLER_OWNER = {
    'head_position_controller': 'enable_head',
    'arm_left_position_controller': 'enable_arm_left',
    'arm_right_position_controller': 'enable_arm_right',
    'hand_left_position_controller': 'enable_hand_left',
    'hand_right_position_controller': 'enable_hand_right',
    'body_position_controller': 'enable_body',
}

# Declared in moveit_controllers.yaml but no longer spawned by
# sobit_home_control/config/controllers.yaml, so never advertise them.
_CONTROLLERS_REMOVED = ('mobile_base_controller',)


HAND_TYPES = ('sobit', 'yubi', 'none')


def _apply_hand_types(trajectory_execution, hand_types, config_dir):
    """Replace hand_<side>_position_controller (sobit, from moveit_controllers.yaml) with
    config/hand/<type>_moveit_controllers.yaml, ${side} substituted; 'none' is pruned later."""
    scm = trajectory_execution.get('moveit_simple_controller_manager')
    if not scm:
        return
    for side, hand_type in hand_types.items():
        name = f'hand_{side}_position_controller'
        if hand_type == 'sobit' or name not in scm:
            continue
        path = os.path.join(config_dir, 'hand', f'{hand_type}_moveit_controllers.yaml')
        if not os.path.exists(path):
            continue
        with open(path) as f:
            scm[name] = yaml.safe_load(string.Template(f.read()).substitute(side=side))


def _prune_disabled_controllers(trajectory_execution, module_mappings):
    """Strip controllers for disabled modules from the trajectory_execution dict.

    Drops both the controller_names entry and the controller's own definition,
    so MoveIt never advertises a controller that no spawner will create.
    """
    scm = trajectory_execution.get('moveit_simple_controller_manager')
    if not scm:
        return

    def _enabled(name):
        if name in _CONTROLLERS_REMOVED:
            return False
        owner = _CONTROLLER_OWNER.get(name)
        if owner is None:
            return True
        return module_mappings.get(owner, 'true').lower() in ('true', '1', 'yes')

    kept = [n for n in scm.get('controller_names', []) if _enabled(n)]
    for name in list(scm):
        if name != 'controller_names' and name not in kept:
            del scm[name]
    scm['controller_names'] = kept


def _launch_setup(context, *args, **kwargs):

    package_name_moveit_config = 'sobit_home_moveit_config'

    pkg_share_moveit_config = FindPackageShare(package=package_name_moveit_config).find(package_name_moveit_config)
    pkg_share_control = FindPackageShare(package='sobit_home_control').find('sobit_home_control')
    bridge_config_file = os.path.join(pkg_share_control, 'config', 'moveit_whole_body_bridge.yaml')

    # Launch configuration variables (substitutions for node parameters)
    robot_name = LaunchConfiguration('robot_name')
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_sim_time_bool = use_sim_time.perform(context).lower() in ('true', '1', 'yes')
    use_rviz = LaunchConfiguration('use_rviz')
    # One xacro SRDF for every configuration; teleop is just an argument.
    srdf_model_path = os.path.join(pkg_share_moveit_config, 'config', 'sobit_home.srdf.xacro')
    # Module switches shared by the URDF and the SRDF.
    module_mappings = {
        name: LaunchConfiguration(name).perform(context)
        for name in (
            'enable_mobile_base',
            'enable_arm_left',
            'enable_arm_right',
            'enable_hand_left',
            'enable_hand_right',
            'enable_head',
            'enable_body',
        )
    }
    # End effector per arm, passed to both URDF and SRDF xacro.
    hand_types = {
        side: LaunchConfiguration(f'hand_{side}_type').perform(context).lower()
        for side in ('left', 'right')
    }
    # Forward enable_* flags so the SRDF matches the spawned URDF.
    yubi_model = LaunchConfiguration('yubi_model').perform(context).lower()
    srdf_mappings = dict(
        module_mappings,
        enable_teleop=LaunchConfiguration('enable_teleop').perform(context),
        head_cam_type=LaunchConfiguration('head_cam_type').perform(context),
        hand_left_type=hand_types['left'],
        hand_right_type=hand_types['right'],
        yubi_model=yubi_model,
    )
    # Without an explicit robot_description the builder expands the URDF with its
    # xacro defaults (every module on), so move_group would plan against a robot
    # that does not match the one actually spawned.
    urdf_model_path = os.path.join(
        FindPackageShare(package='sobit_home_description').find('sobit_home_description'),
        'robots', 'sobit_home_robot.urdf.xacro')
    # Only request groups the SRDF xacro emits for these enable_* flags.
    _on = {k: v.lower() == 'true' for k, v in module_mappings.items()}
    active_planning_groups = [
        group for group, present in (
            ('arm_left',       _on['enable_arm_left']),
            ('arm_right',      _on['enable_arm_right']),
            ('arm_left_body',  _on['enable_arm_left'] and _on['enable_body']),
            ('arm_right_body', _on['enable_arm_right'] and _on['enable_body']),
        ) if present
    ]
    # The URDF evaluates its flags as bare Python (${$(arg enable_head)}), so they
    # must be capitalized literals; the SRDF lowercases and compares as strings.
    def _py_bool(value):
        return 'True' if value.lower() in ('true', '1', 'yes') else 'False'

    # enable_gz picks the ros2_control hardware plugin; it tracks use_sim_time,
    # which robot.launch.py already derives from enable_gz.
    urdf_mappings = {k: _py_bool(v) for k, v in module_mappings.items()}
    urdf_mappings.update(
        robot_name=LaunchConfiguration('robot_name').perform(context),
        enable_gz=_py_bool(LaunchConfiguration('use_sim_time').perform(context)),
        enable_tf_prefix=_py_bool(LaunchConfiguration('enable_tf_prefix').perform(context)),
        head_cam_type=LaunchConfiguration('head_cam_type').perform(context),
        hand_cam_pose=LaunchConfiguration('hand_cam_pose').perform(context),
        hand_left_type=hand_types['left'],
        hand_right_type=hand_types['right'],
        yubi_model=yubi_model,
    )
    # Planning params for MoveitServer. Defaults to this package's generic yaml;
    # override with the rc_doinglaundry path at launch for competition tuning.
    moveit_server_params_file_path = LaunchConfiguration('moveit_server_config').perform(context)
    if not moveit_server_params_file_path:
        moveit_server_params_file_path = os.path.join(
            pkg_share_moveit_config, 'config', 'moveit_server.yaml')
    moveit_controllers_file_path = os.path.join(pkg_share_moveit_config, 'config', 'moveit_controllers.yaml')
    joint_limits_file_path = os.path.join(pkg_share_moveit_config, 'config', 'joint_limits.yaml')
    kinematics_file_path = os.path.join(pkg_share_moveit_config, 'config', 'kinematics.yaml')
    pilz_cartesian_limits_file_path = os.path.join(pkg_share_moveit_config, 'config', 'pilz_cartesian_limits.yaml')
    rviz_config_file = os.path.join(pkg_share_moveit_config, 'rviz', 'moveit.rviz')
    sensors_file_path = os.path.join(pkg_share_moveit_config, 'config', 'sensors_3d.yaml')

    # Build MoveIt configuration
    moveit_config = (
        MoveItConfigsBuilder("sobit_home", package_name=package_name_moveit_config)
        .robot_description(file_path=urdf_model_path, mappings=urdf_mappings)
        .robot_description_semantic(file_path=srdf_model_path, mappings=srdf_mappings)
        .robot_description_kinematics(file_path=kinematics_file_path)
        .joint_limits(file_path=joint_limits_file_path)
        # .moveit_cpp(file_path=moveit_cpp_file_path)
        .trajectory_execution(file_path=moveit_controllers_file_path)
        .planning_scene_monitor(
            publish_planning_scene=True,
            publish_geometry_updates=True,
            publish_state_updates=True,
            publish_transforms_updates=True,
            publish_robot_description=False,
            publish_robot_description_semantic=True,
        )
        .sensors_3d(file_path=sensors_file_path)
        .planning_pipelines(
            default_planning_pipeline="ompl",
            pipelines=["ompl", "pilz_industrial_motion_planner", "chomp", "stomp"],
            load_all=True
        )
        .pilz_cartesian_limits(file_path=pilz_cartesian_limits_file_path)
        .to_moveit_configs()
    )

    # Drop controllers whose module is disabled: MoveIt otherwise keeps trying to
    # connect to a FollowJointTrajectory action that no spawner ever created.
    _apply_hand_types(moveit_config.trajectory_execution, hand_types,
                      os.path.join(pkg_share_moveit_config, 'config'))
    # A side without end effector has no hand controller either.
    controller_flags = dict(module_mappings, **{
        f'enable_hand_{side}': 'false' for side, t in hand_types.items() if t == 'none'})
    _prune_disabled_controllers(moveit_config.trajectory_execution, controller_flags)

    # Add frame_prefix so MoveIt maps URDF frames to TF frames
    config_dict = moveit_config.to_dict()
    # config_dict['robot_description_planning.frame_prefix'] = robot_name + '/'

    octomap_config = {
        'octomap_frame': 'base_footprint',  # if mobile robot, should be a fixed frame in the world
        'octomap_resolution': 0.05,
        'max_range': 5.0
    }

    # Warehouse backend, shared with warehouse_db.launch.py so move_group and the
    # database server can never be pointed at different stores.
    warehouse_config = warehouse_parameters(
        LaunchConfiguration('warehouse_backend').perform(context).lower(),
        LaunchConfiguration('warehouse_database_path').perform(context),
        LaunchConfiguration('warehouse_host').perform(context),
        LaunchConfiguration('warehouse_port').perform(context),
    )

    # move_group node
    start_move_group_node_cmd = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        namespace=robot_name,
        prefix=None if use_sim_time_bool else 'taskset -c 8-15',
        output="screen",
        parameters=[
            config_dict,
            octomap_config,
            {'use_sim_time': use_sim_time},
            {'trajectory_execution.control_multi_dof_joint_variables': True},
            {'planning_scene_monitor.transform_buffer_duration': 20.0},
            # Warehouse: lets RViz store and reload planning scenes, robot states
            # and constraints. SQLite is a plain file, so no server is needed.
            warehouse_config,
            # {'robot_description_planning.frame_prefix': robot_name + '/'},
        ],
        remappings=[
            ('/attached_collision_object', 'attached_collision_object'),
            ('/trajectory_execution_event', 'trajectory_execution_event'),
            ('/transform_listener', 'transform_listener'),
            ('/planning_scene', 'planning_scene'),
            ('/planning_scene_world', 'planning_scene_world'),
            ('/recognize_objects', 'recognize_objects'),
            ('/recognized_object_array', 'recognized_object_array'),
            ('/collision_object', 'collision_object'),
            ('/joint_states', 'joint_states'),
            ('tf', '/tf'),
            ('tf_static', '/tf_static')
        ]
    )

    # RViz
    start_rviz_node_cmd = Node(
        condition=IfCondition(use_rviz),
        package="rviz2",
        executable="rviz2",
        # name="rviz2_moveit",
        arguments=["-d", rviz_config_file],
        # 8-15 = unused E-cores - keeps this off the isolated RT cores (2-7)
        # and the OS housekeeping cores (0-1), same as the other rviz2 instance.
        prefix='taskset -c 8-15',
        output="screen",
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.planning_pipelines,
            moveit_config.robot_description_kinematics,
            moveit_config.joint_limits,
            moveit_config.sensors_3d,
            {
                'use_sim_time': use_sim_time,
                # 'robot_description_planning.frame_prefix': robot_name + '/',
            },
        ],
        remappings=[
            ('/attached_collision_object', '/sobit_home/attached_collision_object'),
            ('/trajectory_execution_event', '/sobit_home/trajectory_execution_event'),
            ('/transform_listener', '/sobit_home/transform_listener'),
            ('/planning_scene', '/sobit_home/planning_scene'),
            ('/planning_scene_world', '/sobit_home/planning_scene_world'),
            ('/recognize_objects', '/sobit_home/recognize_objects'),
            ('/recognized_object_array', '/sobit_home/recognized_object_array'),
            ('/collision_object', '/sobit_home/collision_object'),
            ('/joint_states', '/sobit_home/joint_states'),
            ('tf', '/tf'),
            ('tf_static', '/tf_static')
        ]
    )

    bridge_container = ComposableNodeContainer(
        name='sobit_home_controllers_container',
        namespace=robot_name,
        package='rclcpp_components',
        executable='component_container_mt',
        prefix=None if use_sim_time_bool else 'taskset -c 8-15',
        parameters=[{'use_sim_time': use_sim_time}],
        composable_node_descriptions=[
            ComposableNode(
                package='sobit_home_control',
                plugin='sobit_home::MoveitWholeBodyBridge',
                name='moveit_whole_body_bridge',
                namespace=robot_name,
                parameters=[{'use_sim_time': use_sim_time}, bridge_config_file],
                extra_arguments=[{'use_intra_process_comms': True}]
            ),
            # MoveIt plan/execute server
            ComposableNode(
                package='sobit_home_library',
                plugin='sobit_home::MoveitServer',
                name='moveit_server',
                namespace=robot_name,
                parameters=[
                    moveit_server_params_file_path,
                    {'use_sim_time': use_sim_time},
                    # Single-arm groups plus their whole-body counterparts, filtered
                    # by enable_*. Any other group declared in the SRDF can be added.
                    {'active_planning_groups': active_planning_groups},
                ],
                extra_arguments=[{'use_intra_process_comms': False}]
            ),
        ],
        output='screen',
    )

    return [
        start_move_group_node_cmd,
        start_rviz_node_cmd,
        bridge_container,
    ]


def generate_launch_description():

    declare_robot_name_cmd = DeclareLaunchArgument(
        name='robot_name',
        default_value='sobit_home',
        description='Robot name used as namespace')

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        name='use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true')

    declare_use_rviz_cmd = DeclareLaunchArgument(
        name='use_rviz',
        default_value='true',
        description='Whether to start RViz')

    declare_enable_teleop_cmd = DeclareLaunchArgument(
        name='enable_teleop',
        default_value='false',
        description='Whether to load the MoveitArmTeleop composable node')

    declare_moveit_server_config_cmd = DeclareLaunchArgument(
        name='moveit_server_config',
        default_value='',
        description='Path to MoveitServer planning-params YAML. Empty = package default. '
                    'Override with the rc_doinglaundry path for competition.')

    # Warehouse: lets RViz store and reload planning scenes, robot states and
    # constraints. Must match whatever warehouse_db.launch.py was started with.
    declare_warehouse_backend_cmd = DeclareLaunchArgument(
        name='warehouse_backend',
        default_value='sqlite',
        choices=sorted(WAREHOUSE_BACKENDS),
        description='Warehouse storage backend')

    declare_warehouse_database_path_cmd = DeclareLaunchArgument(
        name='warehouse_database_path',
        default_value=os.path.join(
            os.path.expanduser('~'), '.ros', 'sobit_home_warehouse.sqlite'),
        description='SQLite: database file. MongoDB: data directory')

    declare_warehouse_host_cmd = DeclareLaunchArgument(
        name='warehouse_host',
        default_value='localhost',
        description='MongoDB host (ignored by the sqlite backend)')

    declare_warehouse_port_cmd = DeclareLaunchArgument(
        name='warehouse_port',
        default_value='33829',
        description='MongoDB port (ignored by the sqlite backend)')

    declare_enable_tf_prefix_cmd = DeclareLaunchArgument(
        name='enable_tf_prefix',
        default_value='false',
        description='Prefix TF frames with the robot name; must match robot.launch.py')

    declare_head_cam_type_cmd = DeclareLaunchArgument(
        name='head_cam_type',
        default_value='orbbec',
        description='Head camera model (orbbec | realsense); selects its URDF/SRDF links, must match robot.launch.py')

    declare_hand_cam_pose_cmd = DeclareLaunchArgument(
        name='hand_cam_pose',
        default_value='legacy',
        choices=['legacy', 'fixed'],
        description='Hand camera pose: legacy (pose used by existing datasets) or fixed (CAD-corrected)')

    # End effector per arm; selects URDF links, SRDF hand blocks and the hand controller.
    declare_hand_type_cmds = [
        DeclareLaunchArgument(
            name=f'hand_{side}_type',
            default_value='sobit',
            choices=list(HAND_TYPES),
            description=f'End effector on the {side} arm: sobit (three-finger hand) | yubi | none; '
                        'must match robot.launch.py')
        for side in ('left', 'right')
    ]
    declare_yubi_model_cmd = DeclareLaunchArgument(
        name='yubi_model',
        default_value='lab',
        choices=['lab', 'official'],
        description='YUBI build for hand_*_type:=yubi (lab | official); must match robot.launch.py')

    # Module switches for the SRDF xacro; names match robot.launch.py.
    declare_module_cmds = [
        DeclareLaunchArgument(
            name=name,
            default_value='true',
            description=f'Whether {label} is present; disables its SRDF planning groups when false')
        for name, label in (
            ('enable_mobile_base', 'the mobile base'),
            ('enable_arm_left', 'the left arm'),
            ('enable_arm_right', 'the right arm'),
            ('enable_hand_left', 'the left hand'),
            ('enable_hand_right', 'the right hand'),
            ('enable_head', 'the head'),
            ('enable_body', 'the body lift'),
        )
    ]

    return LaunchDescription([
        declare_robot_name_cmd,
        declare_use_sim_time_cmd,
        declare_use_rviz_cmd,
        declare_enable_teleop_cmd,
        declare_moveit_server_config_cmd,
        declare_enable_tf_prefix_cmd,
        declare_head_cam_type_cmd,
        declare_hand_cam_pose_cmd,
        *declare_hand_type_cmds,
        declare_yubi_model_cmd,
        declare_warehouse_backend_cmd,
        declare_warehouse_database_path_cmd,
        declare_warehouse_host_cmd,
        declare_warehouse_port_cmd,
        *declare_module_cmds,
        OpaqueFunction(function=_launch_setup),
    ])
