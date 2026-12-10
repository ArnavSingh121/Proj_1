# On the drone's Jetson: ZED camera -> RTAB-Map RGB-D SLAM, plus MAVROS to the PX4 flight controller.
# Start it with jetson/run.sh (`make jetson`). The simulation counterpart is sim/rtabmap.launch.py.
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import (
    AnyLaunchDescriptionSource, PythonLaunchDescriptionSource)
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.substitutions import FindPackageShare

HERE = os.path.dirname(os.path.abspath(__file__))
ZED = '/zed/zed_node/'  # topic root of zed_wrapper v5 (camera_name 'zed', node_name 'zed_node')
# Ignore anything within 0.3 m of the camera, for the map and for odometry features, so the drone's
# own props and legs never count as obstacles (same values as sim/rtabmap.launch.py).
ODOM_SELF_FILTER = '--Vis/MinDepth 0.3'
SELF_FILTER = '--Grid/RangeMin 0.3 ' + ODOM_SELF_FILTER
# What tools/flight_recorder.py records from arm to disarm: the ZED (enough to replay a flight through
# RTAB-Map on a laptop: tools/replay_flight.sh) and our outputs. The ZED publishes pose/status, when it lost
# track (tools/evaluate_flight.py), only while something subscribes: recording it turns it on.
RECORD_TOPICS = [ZED + 'rgb/color/rect/image', ZED + 'rgb/color/rect/camera_info', ZED + 'depth/depth_registered',
                 ZED + 'depth/camera_info', ZED + 'imu/data', ZED + 'odom', ZED + 'pose/status', '/tf', '/tf_static',
                 '/rtabmap/odom', '/rtabmap/mapPath', '/mavros/local_position/pose']


def generate_launch_description():
    camera_model = LaunchConfiguration('camera_model')
    use_zed_odometry = LaunchConfiguration('use_zed_odometry')
    svo_path = LaunchConfiguration('svo_path')
    # A recording instead of the camera: its clock drives everything, and there is no drone to talk to.
    replaying = PythonExpression(["'false' if '", svo_path, "' == 'live' else 'true'"])

    def live_and(name):
        return IfCondition(PythonExpression(
            ["'", LaunchConfiguration(name), "' == 'true' and '", svo_path, "' == 'live'"]))
    new_map = LaunchConfiguration('new_map')

    args = [
        DeclareLaunchArgument(
            'camera_model',
            description="[REQUIRED] ZED model: 'zed', 'zedm', 'zed2', 'zed2i', 'zedx', 'zedxm', ..."),
        DeclareLaunchArgument(
            'use_zed_odometry', default_value='true',
            description="'true': ZED visual-inertial odometry (lighter on the Jetson); "
                        "'false': RTAB-Map's own visual odometry, as in the simulation"),
        DeclareLaunchArgument(
            'new_map', default_value='true',
            description="'true' starts a fresh map; 'false' continues the map in database_path"),
        DeclareLaunchArgument(
            'database_path', default_value='~/.ros/rtabmap.db',
            description='RTAB-Map map database'),
        DeclareLaunchArgument(
            'rtabmap_viz', default_value='false',
            description='RTAB-Map viewer; off by default because the Jetson usually runs headless'),
        DeclareLaunchArgument(
            'mavros', default_value='true', description='Start MAVROS to talk to PX4'),
        DeclareLaunchArgument(
            'fcu_url', default_value='/dev/ttyTHS1:921600',
            description='PX4 link: Jetson UART on TELEM2 by default; /dev/ttyACM0:57600 for USB'),
        DeclareLaunchArgument(
            'flight_recorder', default_value='true',
            description="'true' records every flight, with its map, to ~/flight_recordings "
                        "(tools/flight_recorder.py)"),
        DeclareLaunchArgument(
            'svo_path', default_value='live',
            description="'live' for the camera, or the absolute path of a ZED recording (.svo/.svo2) to play "
                        "instead, on the SVO's clock (MAVROS and the flight recorder stay off)"),
    ]

    zed = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('zed_wrapper'), 'launch', 'zed_camera.launch.py'])),
        launch_arguments={
            'camera_model': camera_model,
            'ros_params_override_path': os.path.join(HERE, 'zed_params.yaml'),
            # odom -> zed_camera_link comes from ZED tracking only when RTAB-Map isn't computing odometry.
            'publish_tf': use_zed_odometry,
            'publish_map_tf': 'false',  # RTAB-Map publishes map -> odom
            'publish_imu_tf': 'true',
            'svo_path': svo_path,
            'publish_svo_clock': replaying,
        }.items(),
    )

    rtabmap = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('rtabmap_launch'), 'launch', 'rtabmap.launch.py'])),
        launch_arguments={
            'rtabmap_args': [PythonExpression(
                ["'--delete_db_on_start' if '", new_map, "' == 'true' else ''"]), ' ' + SELF_FILTER],
            'odom_args': ODOM_SELF_FILTER,
            'database_path': LaunchConfiguration('database_path'),
            # Depth is registered to the rectified RGB image by the ZED SDK.
            'rgb_topic': ZED + 'rgb/color/rect/image',
            'depth_topic': ZED + 'depth/depth_registered',
            'camera_info_topic': ZED + 'rgb/color/rect/camera_info',
            'imu_topic': ZED + 'imu/data',
            'wait_imu_to_init': 'true',
            'frame_id': 'zed_camera_link',
            'approx_sync': 'false',  # RGB and depth come from the same ZED grab
            # Reliable: best-effort drops ~1 MB images whole once they exceed the socket buffer (212 KB).
            'qos': '1',
            'visual_odometry': PythonExpression(
                ["'false' if '", use_zed_odometry, "' == 'true' else 'true'"]),
            'odom_topic': PythonExpression(
                ["'", ZED, "odom' if '", use_zed_odometry, "' == 'true' else 'odom'"]),
            'use_sim_time': replaying,
            'rtabmap_viz': LaunchConfiguration('rtabmap_viz'),
        }.items(),
    )

    mavros = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('mavros'), 'launch', 'px4.launch'])),
        launch_arguments={'fcu_url': LaunchConfiguration('fcu_url')}.items(),
        condition=live_and('mavros'),
    )

    flight_recorder = ExecuteProcess(
        cmd=['python3', os.path.join(HERE, '..', 'tools', 'flight_recorder.py'), '--ros-args',
             '-p', ['database:=', LaunchConfiguration('database_path')], '-p', 'topics:=' + ' '.join(RECORD_TOPICS)],
        output='screen',
        respawn=True, respawn_delay=1.0,
        condition=live_and('flight_recorder'),
    )

    return LaunchDescription(args + [zed, rtabmap, mavros, flight_recorder])
