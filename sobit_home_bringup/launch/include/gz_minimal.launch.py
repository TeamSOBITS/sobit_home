"""SOBIT HOME in Gazebo: the world through sobits_sim_worlds world.launch.py, then robot.launch.py."""
from launch import LaunchDescription
from launch.actions import OpaqueFunction

from sobits_sim_worlds import sim_launch as sl

robot = sl.sibling(__file__, 'robot_arguments.py')


def generate_launch_description():
    return LaunchDescription([
        *sl.common_arguments('gz', robot.ROBOT_NAME, robot.ENABLE_TF_PREFIX, robot.ROBOT_COORDS_Z),
        *robot.module_arguments('gz'),
        OpaqueFunction(function=launch_setup),
    ])


def launch_setup(context, *args, **kwargs):
    return [
        sl.gz_world(context),
        sl.gz_clock_tf_bridge(),
        sl.robot_launch(context, robot.PACKAGE, 'gz', robot.module_names('gz')),
        *sl.viewer(context, robot.ROBOT_NAME, use_sim_time=True),
    ]
