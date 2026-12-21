#!/usr/bin/env python3
"""
Save the images of the chase camera of curb_sim as JPEG files.

  ros2 run curb_sim record_frames.py <directory> --ros-args -p use_sim_time:=true

(curb_following.launch.py camera:=true starts it.) Every image of
/chase_camera/image_raw is written to <directory>/<stamp in ns>.jpg, the stamp
being the simulation time of the image. <directory>/camera.yaml gets the
geometry that scripts/render_demo.py needs to draw on the images: the image
size, the pinhole intrinsics of /chase_camera/camera_info and the pose of the
camera in base_link (from TF).

Needs OpenCV (python3-opencv) and PyYAML.
"""

import os
import sys

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener
import yaml

CHANNELS = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4}


class FrameRecorder(Node):

    def __init__(self, directory):
        super().__init__('record_frames')
        self.directory = directory
        os.makedirs(directory, exist_ok=True)
        self.quality = self.declare_parameter('jpeg_quality', 92).value
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        self.count = 0
        self.info = None
        self.geometry_written = False
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        # Reliable with a deep queue: no image is dropped while one is being written.
        qos = QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Image, '/chase_camera/image_raw', self.on_image, qos)
        self.create_subscription(CameraInfo, '/chase_camera/camera_info', self.on_info, qos)
        self.create_timer(1.0, self.write_geometry)

    def on_info(self, msg):
        self.info = msg

    def on_image(self, msg):
        channels = CHANNELS.get(msg.encoding)
        if channels is None:
            self.get_logger().error(f'unsupported image encoding {msg.encoding}', once=True)
            return
        rows = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
        image = rows[:, :msg.width * channels].reshape(msg.height, msg.width, channels)
        if msg.encoding.startswith('rgb'):
            image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR if channels == 3 else cv2.COLOR_RGBA2BGR)
        elif channels == 4:
            image = cv2.cvtColor(image, cv2.COLOR_BGRA2BGR)
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        cv2.imwrite(os.path.join(self.directory, f'{stamp:015d}.jpg'), image,
                    [cv2.IMWRITE_JPEG_QUALITY, int(self.quality)])
        self.count += 1
        if self.count % 200 == 0:
            self.get_logger().info(f'{self.count} images')

    def write_geometry(self):
        if self.geometry_written or self.info is None:
            return
        frame = self.info.header.frame_id
        try:
            tf = self.tf_buffer.lookup_transform(self.base_frame, frame, rclpy.time.Time())
        except Exception:  # not available yet
            return
        t, q = tf.transform.translation, tf.transform.rotation
        k = self.info.k
        geometry = {
            'width': int(self.info.width), 'height': int(self.info.height),
            'fx': float(k[0]), 'fy': float(k[4]), 'cx': float(k[2]), 'cy': float(k[5]),
            # Pose of the camera body (x forward, y left, z up) in base_frame.
            'base_frame': self.base_frame, 'camera_frame': frame,
            'position': [float(t.x), float(t.y), float(t.z)],
            'quaternion_xyzw': [float(q.x), float(q.y), float(q.z), float(q.w)],
        }
        with open(os.path.join(self.directory, 'camera.yaml'), 'w', encoding='utf-8') as out:
            yaml.safe_dump(geometry, out, sort_keys=False)
        self.geometry_written = True
        self.get_logger().info(f'camera geometry written ({frame} in {self.base_frame})')


def main():
    args = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    if len(args) != 1:
        sys.exit(__doc__)
    rclpy.init()
    node = FrameRecorder(args[0])
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        print(f'record_frames: {node.count} images in {node.directory}')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
