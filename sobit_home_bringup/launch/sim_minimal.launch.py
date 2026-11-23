"""SOBIT HOME in any simulator: simulator:=gz | isaac | mujoco picks launch/include/<sim>_minimal.launch.py;
the other arguments are theirs (ros2 launch sobit_home_bringup sim_minimal.launch.py --show-args)."""
from sobits_sim_worlds import sim_launch as sl


def _hand_cam_pose(simulator, value):
    return ('legacy' if simulator == 'gz' else 'fixed') if value == 'auto' else value


def generate_launch_description():
    return sl.sim_minimal('sobit_home_bringup', extra={
        'hand_cam_pose': ('auto', 'Hand camera pose: legacy (pose used by existing datasets) or fixed '
                                  '(CAD-corrected); auto = legacy for gz, fixed for isaac / mujoco', _hand_cam_pose),
    })
