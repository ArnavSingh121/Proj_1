#!/usr/bin/env python3
# Shows the camera's color image with its depth image below, in one tall resizable window that fits
# beside RTAB-Map's viewer (which shows only the frames it keeps), at the rate the images arrive, live
# or from a recording being replayed: depth colored red (near) to blue (far), black where there is
# none; the frame rate in the corner. q or Esc in the window, closing it, or Ctrl+C stops it.
# Usage: ./tools/view_camera.sh [zed|sim]   (make view-camera CAMERA=sim)
#        python3 tools/camera_view.py --ros-args -p camera:=zed -p near:=0.3 -p far:=10.0 -p height:=1100
# If a NumPy 2 in ~/.local breaks the system OpenCV, run with PYTHONNOUSERSITE=1 (view_camera.sh does).
import collections
import os
import sys
import time

import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import camera_tools  # noqa: E402

WINDOW = 'Camera: color / depth'
# After this long without images, say what is probably missing.
WAIT_HINT_S = 3.0
# The frame rate shown is over this last stretch of time.
FPS_WINDOW_S = 1.0


class CameraView(Node):
    def __init__(self):
        super().__init__('camera_view')
        self.declare_parameter('camera', 'zed')
        self.declare_parameter('near', 0.3)
        self.declare_parameter('far', 10.0)
        self.declare_parameter('height', 1100)  # window height in pixels; the width follows the images
        camera = self.get_parameter('camera').value
        if camera not in camera_tools.CAMERAS:
            raise SystemExit(f"camera:={camera}: use one of {', '.join(camera_tools.CAMERAS)}")
        color_topic, depth_topic = camera_tools.CAMERAS[camera]
        self.near = self.get_parameter('near').value
        self.far = self.get_parameter('far').value
        self.height = self.get_parameter('height').value
        self.color = None
        self.depth = None
        self.fresh = False
        self.arrivals = collections.deque()  # color frame arrival times over the last FPS_WINDOW_S
        self.create_subscription(Image, color_topic, self.on_color, 5)
        self.create_subscription(Image, depth_topic, self.on_depth, 5)
        print(f'Waiting for {color_topic} and {depth_topic} '
              f'(ROS_DOMAIN_ID={os.environ.get("ROS_DOMAIN_ID", "0")})...', flush=True)

    def on_color(self, msg):
        self.color = camera_tools.image_array(msg.encoding, msg.height, msg.width, msg.step, msg.data)
        self.fresh = True
        now = time.monotonic()
        self.arrivals.append(now)
        while self.arrivals[0] < now - FPS_WINDOW_S:
            self.arrivals.popleft()

    def fps(self):
        return len(self.arrivals) / FPS_WINDOW_S

    def on_depth(self, msg):
        self.depth = camera_tools.image_array(msg.encoding, msg.height, msg.width, msg.step, msg.data)
        self.fresh = True


def main():
    rclpy.init()
    node = CameraView()
    started = time.monotonic()
    hinted = window = seen = False
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
            if node.color is None or node.depth is None:
                if not hinted and time.monotonic() - started > WAIT_HINT_S:
                    hinted = True
                    print('No images yet: is the camera, sim bridge or `ros2 bag play` running, on the same '
                          'ROS_DOMAIN_ID and ROS_LOCALHOST_ONLY as this terminal?', flush=True)
                continue
            if node.fresh:
                node.fresh = False
                frame = camera_tools.color_over_depth(node.color, node.depth, node.near, node.far, node.fps())
                if not window:
                    window = True
                    print('Showing the images. q or Esc to quit.', flush=True)
                    cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
                    cv2.resizeWindow(WINDOW, node.height * frame.shape[1] // frame.shape[0], node.height)
                cv2.imshow(WINDOW, frame)
            key = cv2.waitKey(1) & 0xFF
            # A new window reports itself invisible until it is mapped: closed means seen, then gone.
            visible = cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) >= 1
            seen = seen or visible
            if key in (ord('q'), 27) or (seen and not visible):
                break
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
