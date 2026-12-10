# tools/camera_tools.py, behind the camera viewer (make view-camera): the topics it reads are the ones
# RTAB-Map maps from, image pixels are decoded right, and depth is colored near-to-far next to the color.
import numpy as np
import pytest

import camera_tools
from conftest import REPO, launch_arguments

RTABMAP_LAUNCH = {'zed': ['zed_usb/zed_usb_rtabmap.launch.py', 'jetson/zed_rtabmap.launch.py'],
                  'sim': ['sim/rtabmap.launch.py']}


@pytest.mark.parametrize('camera', sorted(camera_tools.CAMERAS))
def test_viewers_read_the_topics_rtabmap_maps_from(camera):
    for launch in RTABMAP_LAUNCH[camera]:
        args = launch_arguments(REPO / launch, 'rgb_topic')
        assert (args['rgb_topic'], args['depth_topic']) == camera_tools.CAMERAS[camera]


def image(pixels, encoding, pad=0):
    """(encoding, height, width, step, data) of a sensor_msgs/Image holding `pixels`, rows padded by `pad`."""
    h, w = pixels.shape[:2]
    rows = pixels.reshape(h, -1).view(np.uint8)
    rows = np.hstack([rows, np.zeros((h, pad), np.uint8)])
    return encoding, h, w, rows.shape[1], rows.tobytes()


BGR = np.array([[[1, 2, 3], [4, 5, 6]], [[7, 8, 9], [10, 11, 12]]], np.uint8)


@pytest.mark.parametrize('encoding, pixels', [
    ('bgr8', BGR),
    ('rgb8', BGR[:, :, ::-1]),
    ('bgra8', np.dstack([BGR, np.full((2, 2), 255, np.uint8)])),
    ('rgba8', np.dstack([BGR[:, :, ::-1], np.full((2, 2), 255, np.uint8)])),
])
@pytest.mark.parametrize('pad', [0, 5])  # rows may be longer than the pixels (step > width * size)
def test_color_images_decode_to_bgr(encoding, pixels, pad):
    assert np.array_equal(camera_tools.image_array(*image(np.ascontiguousarray(pixels), encoding, pad)), BGR)


def test_depth_images_decode_to_meters():
    meters = np.array([[0.5, np.nan], [2.0, 0.0]], np.float32)
    assert np.array_equal(camera_tools.image_array(*image(meters, '32FC1', pad=3)), meters, equal_nan=True)
    millimeters = np.array([[500, 0], [2000, 1234]], np.uint16)
    assert np.allclose(camera_tools.image_array(*image(millimeters, '16UC1')), [[0.5, 0], [2.0, 1.234]])


def test_unknown_encodings_are_refused():
    with pytest.raises(ValueError, match='yuv422'):
        camera_tools.image_array('yuv422', 1, 1, 2, b'\0\0')


def test_depth_is_red_near_blue_far_and_black_without_depth():
    depth = np.array([[0.1, 50.0, np.nan, 0.0, np.inf]], np.float32)
    b, g, r = camera_tools.colorize_depth(depth, near=0.3, far=10.0)[0].T.astype(int)
    assert r[0] > 100 and r[0] > b[0]  # nearer than near: red end
    assert b[1] > 40 and b[1] > r[1]  # farther than far: blue end
    assert not np.any([b[2:], g[2:], r[2:]])  # NaN, 0 and inf: no depth, black


def test_side_by_side_puts_depth_right_of_color_at_its_size():
    color = np.full((4, 6, 3), 200, np.uint8)
    frame = camera_tools.side_by_side(color, np.ones((2, 3), np.float32), 0.3, 10.0)
    assert frame.shape == (4, 12, 3)
    assert np.array_equal(frame[:, :6], color)
    assert np.array_equal(color, np.full((4, 6, 3), 200, np.uint8))  # the frame rate is drawn on a copy


def test_the_frame_rate_is_written_on_the_color_image_only_when_given():
    color = np.zeros((60, 200, 3), np.uint8)
    depth = np.ones((60, 200), np.float32)
    plain = camera_tools.side_by_side(color, depth, 0.3, 10.0)
    with_fps = camera_tools.side_by_side(color, depth, 0.3, 10.0, fps=30)
    assert not plain[:, :200].any() and with_fps[:, :200].any()
    assert np.array_equal(plain[:, 200:], with_fps[:, 200:])
