"""Publish frames from a Daheng Galaxy camera as Image + CameraInfo.

multisensor_calibration blocks waiting for a camera_info message with valid
intrinsics, so the calibration YAML is loaded up front and published alongside
every frame with a matching stamp.
"""

import os
import threading

import rclpy
import yaml
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image

from .dhcam import DahengCamera


def load_camera_info(path, node):
    """Build a CameraInfo from a ROS camera_info YAML file."""
    with open(path, 'r') as f:
        d = yaml.safe_load(f)

    info = CameraInfo()
    info.width = int(d['image_width'])
    info.height = int(d['image_height'])
    info.distortion_model = d.get('distortion_model', 'plumb_bob')
    info.k = [float(x) for x in d['camera_matrix']['data']]
    info.d = [float(x) for x in d['distortion_coefficients']['data']]
    info.r = [float(x) for x in d['rectification_matrix']['data']]
    info.p = [float(x) for x in d['projection_matrix']['data']]

    if info.k[0] <= 0.0:
        node.get_logger().error(
            "%s has a zero focal length -- extrinsic calibration needs real "
            "intrinsics and will time out waiting for them." % path)
    return info


class DahengCameraNode(Node):

    def __init__(self):
        super().__init__('daheng_camera')

        self.declare_parameter('serial', '')
        self.declare_parameter('calibration_file', '')
        self.declare_parameter('frame_id', 'camera')
        self.declare_parameter('exposure_us', 0.0)   # 0 => auto
        self.declare_parameter('gain_db', -1.0)      # <0 => auto
        self.declare_parameter('auto_exposure_max_us', 20000.0)
        self.declare_parameter('publish_rate', 0.0)  # 0 => as fast as frames arrive

        serial = self.get_parameter('serial').value or None
        calib_file = self.get_parameter('calibration_file').value
        self.frame_id = self.get_parameter('frame_id').value
        exposure = self.get_parameter('exposure_us').value
        gain = self.get_parameter('gain_db').value

        if not calib_file:
            raise RuntimeError(
                "'calibration_file' is required: multisensor_calibration waits for "
                "camera_info and times out without valid intrinsics.")
        if not os.path.isfile(calib_file):
            raise RuntimeError('calibration_file not found: %s' % calib_file)

        self.camera_info = load_camera_info(calib_file, self)
        self.bridge = CvBridge()

        self.image_pub = self.create_publisher(Image, 'image_raw', 10)
        self.info_pub = self.create_publisher(CameraInfo, 'camera_info', 10)

        self.cam = DahengCamera(
            sn=serial,
            exposure_us=(exposure if exposure > 0.0 else None),
            gain_db=(gain if gain >= 0.0 else None),
            auto=True,
            auto_exposure_max_us=self.get_parameter('auto_exposure_max_us').value,
        )
        self.cam.__enter__()
        self.get_logger().info(
            'opened %s (sn %s) at %dx%d' % (
                self.cam.info['model_name'], self.cam.info['sn'],
                self.cam.width, self.cam.height))

        if (self.cam.width, self.cam.height) != (self.camera_info.width,
                                                 self.camera_info.height):
            self.get_logger().error(
                'camera streams %dx%d but %s is calibrated for %dx%d -- the '
                'intrinsics do not apply to these frames.' % (
                    self.cam.width, self.cam.height, os.path.basename(calib_file),
                    self.camera_info.width, self.camera_info.height))

        self.frames = 0
        self.running = True
        self.thread = threading.Thread(target=self.grab_loop, daemon=True)
        self.thread.start()

    def grab_loop(self):
        while self.running and rclpy.ok():
            try:
                frame = self.cam.read()
            except Exception as ex:
                self.get_logger().warn('frame grab failed: %s' % ex)
                continue
            if frame is None:
                self.get_logger().warn('frame grab timed out', throttle_duration_sec=5.0)
                continue

            stamp = self.get_clock().now().to_msg()
            encoding = 'bgr8' if frame.ndim == 3 else 'mono8'
            msg = self.bridge.cv2_to_imgmsg(frame, encoding=encoding)
            msg.header.stamp = stamp
            msg.header.frame_id = self.frame_id

            # Same stamp and frame on both: the calibration node pairs them by header.
            self.camera_info.header.stamp = stamp
            self.camera_info.header.frame_id = self.frame_id

            self.image_pub.publish(msg)
            self.info_pub.publish(self.camera_info)

            self.frames += 1
            if self.frames % 100 == 0:
                self.get_logger().info('published %d frames' % self.frames)

    def destroy_node(self):
        self.running = False
        if self.thread.is_alive():
            self.thread.join(timeout=2.0)
        try:
            self.cam.__exit__(None, None, None)
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = DahengCameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
