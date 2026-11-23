"""SOBIT HOME in Isaac Sim (running on the host with simulation_interfaces): load the world, spawn the robot
USD, play, then robot.launch.py (sobits_sim_worlds.sim_launch.isaac_minimal)."""
import os

from sobits_sim_worlds import sim_launch as sl


def _robot_usd(context, root):
    """End effectors are variants of one robot USD; a selection layer picks them and their controllers."""
    hands = [sl.arg(context, f'hand_{side}_type') for side in ('left', 'right')]
    usd = sl.robot_asset(context, root, 'usd')
    if hands == ['sobit', 'sobit']:
        return usd
    name = sl.arg(context, 'robot_name')
    return os.path.join(os.path.dirname(usd) + '_ee', name, 'select', f"{name}_{'_'.join(hands)}.usda")


def _graphs_off(context):
    """Sensor graphs of the robot USD for the disabled enable_* flags (names follow the descriptor sensors).
    A disabled module keeps its body in the world but has no sensors, like Gazebo."""
    def on(*flags):
        return all(sl.is_true(sl.arg(context, f)) for f in flags)
    if on('enable_head'):
        graphs = sl.camera_graphs(context, 'head_camera', 'enable_head_cam_color', 'enable_head_cam_depth')
    else:
        graphs = ['ROS2_Camera_head_camera']
    for side in ('left', 'right'):
        if not on(f'enable_arm_{side}', f'enable_hand_{side}_cam_color'):  # the wrist camera is on the arm
            graphs.append(f'ROS2_Camera_hand_{side}_camera')
    if not on('enable_mobile_base', 'enable_lidar'):
        graphs += ['ROS2_Lidar_lidar_front', 'ROS2_Lidar_lidar_back']
    return graphs


def generate_launch_description():
    return sl.isaac_minimal(sl.sibling(__file__, 'robot_arguments.py'), _graphs_off, _robot_usd)
