#!/usr/bin/env python3
"""Republish a simulated camera image with the real camera's frame and calibration.

Each image on `image_in` goes out on `image` with frame_id, together with the camera_info of `camera_info_url`
(a ROS camera_info YAML: package://<pkg>/<file>, file:// or a path) with the same header.

Workaround for two gz-sensors problems of Gazebo's wide-angle camera (Harmonic, gz-sensors 8.3.0 and older):
  1. The image header carries the sensor's scoped name, not gz_frame_id (WideAngleCameraSensor.cc stamps
     this->Name()). Fixed by gz-sensors #708 (backport of #703, merged on gz-sensors8 2026-11-16).
  2. camera_info always says plumb_bob with pinhole intrinsics from the SDF (CameraSensor::PopulateInfo), whatever
     the lens: issue #592, fixed by PR #702 (main, 2026-12-01) and its gz-sensors8 backport #722.
Neither fix is in a Harmonic release yet. Once ros-jazzy-gz-sensors-vendor ships a gz-sensors 8 release with both,
bridge the wide-angle cameras like the others (image + camera_info) and delete this node.

  ros2 run sobit_home_bringup camera_info_from_file.py --ros-args -r image_in:=... -r image:=... \\
      -r camera_info:=... -p camera_info_url:=package://yubi_description/config/elp_fisheye_640x480.yaml \\
      -p frame_id:=hand_left_camera_optical_frame
"""
import os

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image


def resolve_url(url):
    if url.startswith('package://'):
        pkg, _, rel = url[len('package://'):].partition('/')
        return os.path.join(get_package_share_directory(pkg), rel)
    return url[len('file://'):] if url.startswith('file://') else url


def load_camera_info(url):
    with open(resolve_url(url)) as f:
        d = yaml.safe_load(f)
    info = CameraInfo()
    info.width, info.height = int(d['image_width']), int(d['image_height'])
    info.distortion_model = d['distortion_model']
    info.d = [float(v) for v in d['distortion_coefficients']['data']]
    info.k = [float(v) for v in d['camera_matrix']['data']]
    info.r = [float(v) for v in d.get('rectification_matrix', {}).get('data', [1, 0, 0, 0, 1, 0, 0, 0, 1])]
    info.p = [float(v) for v in d['projection_matrix']['data']]
    return info


class CameraInfoFromFile(Node):
    def __init__(self):
        super().__init__('camera_info_from_file')
        url = self.declare_parameter('camera_info_url', '').value
        self.frame_id = self.declare_parameter('frame_id', '').value
        if not url:
            raise SystemExit('camera_info_url is required')
        self.info = load_camera_info(url)
        self.image_pub = self.create_publisher(Image, 'image', qos_profile_sensor_data)
        self.info_pub = self.create_publisher(CameraInfo, 'camera_info', qos_profile_sensor_data)
        self.create_subscription(Image, 'image_in', self.on_image, qos_profile_sensor_data)
        self.warned = False
        self.get_logger().info(f'{url}: {self.info.width}x{self.info.height} {self.info.distortion_model}, '
                               f'frame_id {self.frame_id or "(kept)"}')

    def on_image(self, msg):
        if (msg.width, msg.height) != (self.info.width, self.info.height) and not self.warned:
            self.warned = True
            self.get_logger().warn(f'image {msg.width}x{msg.height} != calibration '
                                   f'{self.info.width}x{self.info.height}')
        if self.frame_id:
            msg.header.frame_id = self.frame_id
        self.info.header = msg.header
        self.image_pub.publish(msg)
        self.info_pub.publish(self.info)


def main():
    rclpy.init()
    node = CameraInfoFromFile()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
