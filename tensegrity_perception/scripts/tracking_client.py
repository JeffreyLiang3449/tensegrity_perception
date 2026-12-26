#!/home/willjohnson/miniconda3/envs/tensegrity/bin/python

import os
import json

import numpy as np
import cv2
from scipy.spatial.transform import Rotation

import rclpy
from rclpy.node import Node
from rclpy.task import Future
import cv_bridge
from std_msgs.msg import Float64MultiArray
from tensegrity_perception.srv import InitTracker
from tensegrity_perception.srv import GetPose

class TrackingClient(Node):
    def __init__(self):
        super.__init__('tracking_client')

    def init_tracker(self, rgb_im: np.ndarray, depth_im: np.ndarray, cable_lengths: np.ndarray):
        bridge = cv_bridge.CvBridge()
        rgb_msg = bridge.cv2_to_imgmsg(rgb_im, encoding="rgb8")
        depth_msg = bridge.cv2_to_imgmsg(depth_im, encoding="mono16")
        cable_length_msg = Float64MultiArray()
        cable_length_msg.data = cable_lengths.tolist()

        request = InitTracker.Request()
        request.rgb_im = rgb_msg
        request.depth_im = depth_msg
        request.cable_lengths = cable_length_msg

        service_name = "init_tracker"
        while not self.init_tracker_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info(f"Waiting for {service_name} service...")
        self.get_logger().info(f"Found {service_name} service.")
        try:
            self.get_logger().info("Request sent. Waiting for response...")
            response = self.init_tracker_cli.call(request, timeout_sec=5.0)
            self.get_logger().info(f"Got response. Request success: {response.success}")

            return response.success
        except TimeoutError:
            self.get_logger().error('Service call timed out')
            return False

        except Exception as e:
            self.get_logger().error(f'Service call failed: {e}')
            return False

    def get_pose(self):
        service_name = "get_pose"
        while not self.init_tracker_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info(f"Waiting for {service_name} service...")
        self.get_logger().info(f"Found {service_name} service.")
        poses = []
        try:
            request = GetPose.Request()
            self.get_logger().info("Request sent. Waiting for response...")
            response = self.init_tracker_cli.call(request)
            self.get_logger().info(f"Got response. Request success: {response.success}")
            if response.success:
                for pose in response.poses:
                    T = np.eye(4)
                    T[:3, 3] = [pose.position.x, pose.position.y, pose.position.z]
                    T[:3, :3] = Rotation.from_quat([pose.orientation.x, pose.orientation.y, pose.orientation.z,
                                                    pose.orientation.w]).as_matrix()
                    poses.append(T)
        except TimeoutError:
            self.get_logger().error('Service call timed out')
        except Exception as e:
            self.get_logger().error(f"Service call failed: {e}")
        finally:
            return poses


def main():
    rclpy.init()
    tc = TrackingClient()

    dataset ="/home/willjohnson/catkin_ws/src/tensegrity/src/tensegrity_perception/dataset"
    video = 'pebbles9'
    video_path = os.path.join(dataset, video)

    color_path = os.path.join(video_path, 'color', '0000.png')
    depth_path = os.path.join(video_path, 'depth', '0000.png')
    info_path = os.path.join(video_path, 'data', '0000.json')

    rgb_im = cv2.cvtColor(cv2.imread(color_path), cv2.COLOR_BGR2RGB)
    depth_im = cv2.imread(depth_path, cv2.IMREAD_UNCHANGED)
    with open(info_path, 'r') as f:
        info = json.load(f)
    cable_lengths = np.zeros(len(info['sensors']))
    for key, sensor_data in info['sensors'].items():
        cable_lengths[int(key)] = sensor_data['length']

    tc.init_tracker(rgb_im, depth_im, cable_lengths)
    poses = tc.get_pose()
    print(poses)


if __name__ == "__main__":
    main()
