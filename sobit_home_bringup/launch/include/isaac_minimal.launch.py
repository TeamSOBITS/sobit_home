"""SOBIT HOME in Isaac Sim (running on the host with simulation_interfaces): load the world, spawn the robot
USD, play, then robot.launch.py."""
import os

from launch import LaunchDescription
from launch.actions import OpaqueFunction

from sobits_sim_worlds import sim_launch as sl

robot = sl.sibling(__file__, 'robot_arguments.py')


def generate_launch_description():
    return LaunchDescription([
        *sl.common_arguments('isaac', robot.ROBOT_NAME, robot.ENABLE_TF_PREFIX, robot.ROBOT_COORDS_Z),
        *robot.module_arguments('isaac'),
        OpaqueFunction(function=launch_setup),
    ])


def _robot_usd(context, root, robot_name):
    """End effectors are variants of one robot USD; a selection layer picks them and their controllers."""
    if sl.arg(context, 'robot_usd'):
        return sl.arg(context, 'robot_usd')
    robot_dir = os.path.join(root, 'usd', 'robots', robot_name)
    hands = [sl.arg(context, f'hand_{side}_type') for side in ('left', 'right')]
    if hands == ['sobit', 'sobit']:
        return os.path.join(robot_dir, f'{robot_name}.usd')
    return os.path.join(robot_dir + '_ee', robot_name, 'select', f"{robot_name}_{'_'.join(hands)}.usda")


def _graphs_off(context):
    """Sensor graphs of the robot USD for the disabled enable_* flags (names follow the descriptor sensors)."""
    graphs = sl.camera_graphs(context, 'head_camera', 'enable_head_cam_color', 'enable_head_cam_depth')
    for side in ('left', 'right'):
        if not sl.is_true(sl.arg(context, f'enable_hand_{side}_cam_color')):
            graphs.append(f'ROS2_Camera_hand_{side}_camera')
    if not sl.is_true(sl.arg(context, 'enable_lidar')):
        graphs += ['ROS2_Lidar_lidar_front', 'ROS2_Lidar_lidar_back']
    return graphs


def launch_setup(context, *args, **kwargs):
    root = sl.asset_root(context, 'usd')
    ros_side = [sl.robot_launch(context, robot.PACKAGE, 'isaac', robot.module_names('isaac')),
                *sl.viewer(context, robot.ROBOT_NAME, use_sim_time=True)]
    return sl.isaac_actions(context, sl.world_asset(context, root, 'usd'),
                            _robot_usd(context, root, sl.arg(context, 'robot_name')),
                            _graphs_off(context), ros_side)
