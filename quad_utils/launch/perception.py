"""Onboard terrain perception: LiDAR -> elevation_mapping_cupy -> terrain_map_raw.

Run this ON THE ROBOT (it needs the Jetson GPU and the LiDAR's network link).
Normally started through `robot_driver.py perception:=true`.

Two LiDAR sources, selected with `lidar`:
  unitree (default) - the Go2's built-in L1 under the chin. Its cloud lives on
                      the Unitree DDS domain; quad_perception's bridge
                      republishes it as <ns>/perception/utlidar/cloud, stamped
                      with the URDF's `radar` frame (body -> radar comes from
                      robot_state_publisher).
  livox             - an add-on Livox Mid-360, driven by livox_ros_driver2 on
                      <ns>/perception/livox/lidar, with a static body ->
                      livox_frame transform published here.

    LiDAR -------------------------------> <ns>/perception/... (PointCloud2)
                                        |
    state/estimate --terrain_map_bridge--> /tf  map -> body
                                        |
                        elevation_mapping_cupy (GPU)
                                        |  /elevation_mapping_node/elevation_map_raw  [elevation]
                              terrain_map_bridge
                                        |  /mapping/terrain_map_raw  [z], latched
              grid_map filter chain (mapping.py, started by remote_driver.py
              with terrain_source:=perception) -> /mapping/terrain_map -> planners

The mapper's Python dependencies (CuPy etc.) live in their own directory
(`pydeps_dir`, filled by scripts/install_perception_deps.sh) and are put on
PYTHONPATH for the mapper process only, so nothing else on the robot sees them.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import PythonExpression
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def launch_mapper(context, *args, **kwargs):
    """Start elevation_mapping_cupy through quad_utils' wrapper script."""
    namespace = LaunchConfiguration('namespace').perform(context)
    pydeps_dir = LaunchConfiguration('pydeps_dir').perform(context)
    cloud_topic = LaunchConfiguration('cloud_topic').perform(context)
    if not cloud_topic:
        lidar = LaunchConfiguration('lidar').perform(context)
        cloud_topic = (f'/{namespace}/perception/livox/lidar' if lidar == 'livox'
                       else f'/{namespace}/perception/utlidar/cloud')

    # Resolved here rather than at import time so that this file still loads
    # (e.g. `ros2 launch --show-args`) when the mapper is not built yet.
    mapper_share = get_package_share_directory('elevation_mapping_cupy')
    core_param_path = os.path.join(mapper_share, 'config', 'core', 'core_param.yaml')

    python_path = os.environ.get('PYTHONPATH', '')
    if pydeps_dir:
        python_path = pydeps_dir + (os.pathsep + python_path if python_path else '')

    return [
        Node(
            package='quad_utils',
            executable='elevation_mapping_cupy_node.py',
            # Upstream's core_param.yaml is keyed on this exact, un-namespaced
            # node name, and the node publishes under /<node name>/.
            name='elevation_mapping_node',
            output='screen',
            parameters=[
                core_param_path,
                LaunchConfiguration('mapper_config'),
                {
                    'map_frame': LaunchConfiguration('map_frame'),
                    'corrected_map_frame': LaunchConfiguration('map_frame'),
                    'base_frame': LaunchConfiguration('body_frame'),
                    'subscribers.lidar.topic_name': cloud_topic,
                    'subscribers.lidar.data_type': 'pointcloud',
                    'use_sim_time': ParameterValue(
                        LaunchConfiguration('use_sim_time'), value_type=bool),
                },
            ],
            additional_env={'PYTHONPATH': python_path},
        )
    ]


def generate_launch_description():
    quad_utils_share = FindPackageShare('quad_utils')

    declared_args = [
        DeclareLaunchArgument('namespace', default_value='robot_1',
            description='Robot namespace (state estimate and LiDAR topics live under it).'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('map_frame', default_value='map',
            description='Fixed frame the elevation map is built in.'),
        DeclareLaunchArgument('body_frame', default_value='body',
            description='Robot body frame broadcast by terrain_map_bridge_node.'),

        # --- LiDAR ------------------------------------------------------------
        DeclareLaunchArgument('lidar', default_value='unitree',
            choices=['unitree', 'livox', 'none'],
            description='LiDAR source: unitree (Go2 built-in L1), livox (add-on '
                        'Mid-360), or none if a cloud is already being published '
                        '(bag replay, another sensor; set cloud_topic).'),
        DeclareLaunchArgument('cloud_topic', default_value='',
            description='PointCloud2 topic the mapper reads. Empty = the topic '
                        'of the source selected with `lidar`.'),

        # --- Go2 built-in L1 ---------------------------------------------------
        DeclareLaunchArgument('unitree_dds_topic', default_value='rt/utlidar/cloud',
            description='Unitree DDS topic of the L1 cloud (raw, in the sensor frame).'),
        DeclareLaunchArgument('unitree_frame_id', default_value='radar',
            description='Frame stamped on the L1 cloud. `radar` is the L1 link in '
                        'the Go2 URDF, so robot_state_publisher provides body -> radar.'),
        DeclareLaunchArgument('network_interface', default_value='',
            description='Interface on the Unitree internal network. Empty = the '
                        'ROBOT_MCU_IFACE env var set by init_robot.sh.'),

        # --- Livox Mid-360 -----------------------------------------------------
        DeclareLaunchArgument('livox_config',
            default_value=PathJoinSubstitution(
                [quad_utils_share, 'config', 'mid360_config.json']),
            description='Livox user config. host_net_info must be this machine\'s '
                        'address on the LiDAR network, lidar_configs the sensor\'s.'),
        DeclareLaunchArgument('livox_frame_id', default_value='livox_frame'),
        DeclareLaunchArgument('livox_publish_freq', default_value='10.0',
            description='Cloud rate in Hz (5.0, 10.0, 20.0, 50.0).'),

        # --- Mid-360 mounting: body -> livox_frame (lidar:=livox only) ---------
        # Defaults are the standard Go2 EDU bracket (LiDAR upright, facing
        # forward, centred). Measure your own mount: an error here lands
        # directly in the terrain heights the footstep planner reads.
        DeclareLaunchArgument('publish_lidar_tf', default_value='true'),
        DeclareLaunchArgument('lidar_x', default_value='0.17'),
        DeclareLaunchArgument('lidar_y', default_value='0.0'),
        DeclareLaunchArgument('lidar_z', default_value='0.12'),
        DeclareLaunchArgument('lidar_roll', default_value='0.0'),
        DeclareLaunchArgument('lidar_pitch', default_value='0.0'),
        DeclareLaunchArgument('lidar_yaw', default_value='0.0'),

        # --- Mapper -----------------------------------------------------------
        DeclareLaunchArgument('mapper_config',
            default_value=PathJoinSubstitution(
                [quad_utils_share, 'config', 'elevation_mapping_go2.yaml']),
            description='Parameter overrides applied on top of the mapper\'s core_param.yaml.'),
        DeclareLaunchArgument('pydeps_dir', default_value='/opt/emc_pydeps',
            description='Directory holding the mapper\'s Python dependencies '
                        '(scripts/install_perception_deps.sh). Empty = use the '
                        'interpreter\'s own site-packages.'),

        # --- Output -----------------------------------------------------------
        DeclareLaunchArgument('terrain_map_raw_topic', default_value='/mapping/terrain_map_raw',
            description='Where the height map is handed to the grid_map filter chain.'),
        DeclareLaunchArgument('publish_body_tf', default_value='true',
            description='Broadcast map -> body from state/estimate. Set false if '
                        'something else on this machine already publishes it.'),
        DeclareLaunchArgument('unknown_fill_enabled', default_value='false',
            description='Treat never-observed cells as flat ground at '
                        'unknown_fill_height. Lets the planner step in the '
                        'LiDAR\'s blind zone around the robot; only safe on a '
                        'floor that really is flat there.'),
        DeclareLaunchArgument('unknown_fill_height', default_value='0.0',
            description='Ground height (m, map frame) used by unknown_fill_enabled.'),
    ]

    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)

    livox_driver = Node(
        package='livox_ros_driver2',
        executable='livox_ros_driver2_node',
        name='livox_lidar_publisher',
        namespace=[LaunchConfiguration('namespace'), '/perception'],
        output='screen',
        parameters=[{
            'xfer_format': 0,        # 0 -> sensor_msgs/PointCloud2 (x, y, z as float32)
            'multi_topic': 0,        # one topic for all lidars
            'data_src': 0,           # live sensor
            'output_data_type': 0,
            'publish_freq': ParameterValue(
                LaunchConfiguration('livox_publish_freq'), value_type=float),
            'frame_id': LaunchConfiguration('livox_frame_id'),
            'user_config_path': LaunchConfiguration('livox_config'),
            'cmdline_input_bd_code': 'livox0000000001',
            'lvx_file_path': '',
            'use_sim_time': use_sim_time,
        }],
        condition=IfCondition(PythonExpression(
            ["'", LaunchConfiguration('lidar'), "' == 'livox'"])),
    )

    unitree_bridge = Node(
        package='quad_perception',
        executable='unitree_pointcloud_bridge_node',
        name='unitree_pointcloud_bridge',
        namespace=[LaunchConfiguration('namespace'), '/perception'],
        output='screen',
        parameters=[{
            'network_interface': LaunchConfiguration('network_interface'),
            'input_dds_topic': LaunchConfiguration('unitree_dds_topic'),
            'output_topic': 'utlidar/cloud',
            'frame_id': LaunchConfiguration('unitree_frame_id'),
            'use_sim_time': use_sim_time,
        }],
        condition=IfCondition(PythonExpression(
            ["'", LaunchConfiguration('lidar'), "' == 'unitree'"])),
    )

    lidar_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='livox_static_tf',
        arguments=[
            '--x', LaunchConfiguration('lidar_x'),
            '--y', LaunchConfiguration('lidar_y'),
            '--z', LaunchConfiguration('lidar_z'),
            '--roll', LaunchConfiguration('lidar_roll'),
            '--pitch', LaunchConfiguration('lidar_pitch'),
            '--yaw', LaunchConfiguration('lidar_yaw'),
            '--frame-id', LaunchConfiguration('body_frame'),
            '--child-frame-id', LaunchConfiguration('livox_frame_id'),
        ],
        condition=IfCondition(PythonExpression(
            ["'", LaunchConfiguration('lidar'), "' == 'livox' and '",
             LaunchConfiguration('publish_lidar_tf'), "' == 'true'"])),
    )

    terrain_map_bridge = Node(
        package='quad_utils',
        executable='terrain_map_bridge_node',
        name='terrain_map_bridge',
        namespace=LaunchConfiguration('namespace'),
        output='screen',
        parameters=[{
            'state_topic': 'state/estimate',
            'input_map_topic': '/elevation_mapping_node/elevation_map_raw',
            'output_map_topic': LaunchConfiguration('terrain_map_raw_topic'),
            'map_frame': LaunchConfiguration('map_frame'),
            'body_frame': LaunchConfiguration('body_frame'),
            'input_layer': 'elevation',
            'output_layer': 'z',
            'publish_tf': ParameterValue(
                LaunchConfiguration('publish_body_tf'), value_type=bool),
            'unknown_fill_enabled': ParameterValue(
                LaunchConfiguration('unknown_fill_enabled'), value_type=bool),
            'unknown_fill_height': ParameterValue(
                LaunchConfiguration('unknown_fill_height'), value_type=float),
            'use_sim_time': use_sim_time,
        }],
    )

    return LaunchDescription(declared_args + [
        livox_driver,
        unitree_bridge,
        lidar_tf,
        terrain_map_bridge,
        OpaqueFunction(function=launch_mapper),
    ])
