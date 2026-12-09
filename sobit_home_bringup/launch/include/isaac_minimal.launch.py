"""SOBIT HOME in Isaac Sim (running on the host with simulation_interfaces): load the world, spawn the robot
USD, play, then robot.launch.py (sobits_sim_worlds.sim_launch.isaac_minimal)."""
import os

from sobits_sim_worlds import sim_launch as sl


def _robot_usd(context, root):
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


def _graphs_off(context):
    """Sensor graphs of the robot USD for the disabled sensor flags (names follow the descriptor sensors).
    Sensors follow only their own flags, also on a disabled module."""
    graphs = sl.camera_graphs(context, 'head_camera', 'enable_head_cam_color', 'enable_head_cam_depth')
    for side in ('left', 'right'):
        if not sl.is_true(sl.arg(context, f'enable_hand_{side}_cam_color')):
            graphs.append(f'ROS2_Camera_hand_{side}_camera')
    if not sl.is_true(sl.arg(context, 'enable_lidar')):
        graphs += ['ROS2_Lidar_lidar_front', 'ROS2_Lidar_lidar_back']
    return graphs


def generate_launch_description():
    return sl.isaac_minimal(sl.sibling(__file__, 'robot_arguments.py'), _graphs_off, _robot_usd)
