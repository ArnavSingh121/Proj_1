# What tools/camera_view.py needs, kept free of ROS so it can be tested on its own: which topics each
# camera setup publishes, decoding sensor_msgs/Image pixels, and coloring depth.
import cv2
import numpy as np

# Per camera setup: (color image, depth image) topics, the ones RTAB-Map maps from.
# zed: the ZED wrapper on the Jetson, zed_usb on a laptop, or a recording of either being replayed.
# sim: the simulated camera, bridged from Gazebo.
CAMERAS = {
    'zed': ('/zed/zed_node/rgb/color/rect/image', '/zed/zed_node/depth/depth_registered'),
    'sim': ('/uav/rgb/image', '/uav/depth/image'),
}

_COLOR = {'bgr8': (3, [0, 1, 2]), 'rgb8': (3, [2, 1, 0]), 'bgra8': (4, [0, 1, 2]), 'rgba8': (4, [2, 1, 0])}


def image_array(encoding, height, width, step, data):
    """The pixels of a sensor_msgs/Image: BGR uint8 (height, width, 3) for color, float32 meters for depth.

    Depth in 16-bit millimeters (16UC1) is converted to meters. NaN, inf and 0 mean no depth.
    """
    rows = np.frombuffer(bytes(data), np.uint8)[:height * step].reshape(height, step)
    if encoding in _COLOR:
        channels, bgr = _COLOR[encoding]
        return np.ascontiguousarray(rows[:, :width * channels].reshape(height, width, channels)[:, :, bgr])
    if encoding == 'mono8':
        return cv2.cvtColor(np.ascontiguousarray(rows[:, :width]), cv2.COLOR_GRAY2BGR)
    if encoding == '32FC1':
        return rows[:, :width * 4].copy().view('<f4')
    if encoding in ('16UC1', 'mono16'):
        return rows[:, :width * 2].copy().view('<u2').astype(np.float32) / 1000.0
    raise ValueError(f'unsupported image encoding {encoding!r}')


def colorize_depth(depth, near, far):
    """Depth in meters as a BGR picture: red at `near` and closer, through green, to blue at `far` and
    beyond; black where there is no depth."""
    valid = np.isfinite(depth) & (depth > 0)
    scaled = np.clip((np.nan_to_num(depth) - near) / (far - near), 0.0, 1.0)
    img = cv2.applyColorMap((255 * (1.0 - scaled)).astype(np.uint8), cv2.COLORMAP_TURBO)
    img[~valid] = 0
    return img


def color_over_depth(color, depth, near, far, fps=None):
    """Color on top and colored depth below it, depth scaled to the color image's size: a tall picture
    that fits beside RTAB-Map's viewer. With `fps`, the rate the images arrive at is written in the
    color image's corner."""
    h, w = color.shape[:2]
    top = color.copy()
    bottom = cv2.resize(colorize_depth(depth, near, far), (w, h), interpolation=cv2.INTER_NEAREST)
    if fps is not None:
        _label(top, f'{fps:.0f} fps')
    _label(bottom, f'{near:g} m red - {far:g} m blue, black: no depth')
    return np.vstack([top, bottom])


def _label(img, text):
    cv2.putText(img, text, (10, img.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
