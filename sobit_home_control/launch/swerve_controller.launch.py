import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node
from launch.substitutions.launch_configuration import LaunchConfiguration


def _isolated_cpus():
    # Isolated RT cores from the kernel (isolcpus), e.g. '2-7'; empty when the host has none
    try:
        with open('/sys/devices/system/cpu/isolated') as f:
            return f.read().strip()
    except OSError:
        return ''


def generate_launch_description():
    arg_namespace    = DeclareLaunchArgument('namespace', default_value='')
    arg_use_sim_time = DeclareLaunchArgument('use_sim_time', default_value='false')
    arg_config_file  = DeclareLaunchArgument('config_file',
        default_value=os.path.join(get_package_share_directory('sobit_home_bringup'), 'config', "swerve_config.yaml"
    ))

    return LaunchDescription([
        arg_namespace,
        arg_use_sim_time,
        arg_config_file,
        OpaqueFunction(function=launch_setup),
    ])


def launch_setup(context, *args, **kwargs):
    namespace = LaunchConfiguration('namespace')
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() in ('true', '1', 'yes')
    config_file = LaunchConfiguration('config_file')
    isolated = _isolated_cpus()

    swerve_ctr_node = Node(
        package="sobit_home_control",
        executable="swerve_controller_node",
        name="swerve_controller",
        namespace=namespace,
        parameters=[
            {'use_sim_time': use_sim_time},
            config_file
        ],
        prefix=f'taskset -c {isolated}' if isolated and not use_sim_time else None,
        output="screen",
    )
    return [swerve_ctr_node]
