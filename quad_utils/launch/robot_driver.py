from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, GroupAction,
    OpaqueFunction, SetLaunchConfiguration
)
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, TextSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue
import os
import xacro

def load_robot_params(context, *args, **kwargs):
    """Parse URDF from robot_type if robot_description was not provided."""
    robot_description = LaunchConfiguration('robot_description').perform(context)

    # If already provided (e.g. from robot_bringup), skip parsing
    if robot_description:
        return []

    robot_type = LaunchConfiguration('robot_type').perform(context)

    desc_pkg_map = {
        'spirit': 'spirit_description',
        'a1': 'a1_description',
        'go1': 'go1_description',
        'go2': 'go2_description',
        'go2w': 'go2w_description',
        'b2': 'b2_description',
        'spot': 'spot_description',
        'vision60'  : 'vision60_description'
    }
    if robot_type not in desc_pkg_map:
        raise RuntimeError(f"[robot_driver] Unsupported robot type: {robot_type}")

    desc_pkg = desc_pkg_map[robot_type]
    urdf_file = f'{robot_type}.urdf.xacro'

    desc_path = FindPackageShare(desc_pkg).perform(context)
    urdf_path = os.path.join(desc_path, 'models', robot_type, 'urdf', urdf_file)
    urdf = xacro.process_file(urdf_path).toxml()

    return [SetLaunchConfiguration('robot_description', urdf)]


def generate_launch_description():

    robot_type = DeclareLaunchArgument('robot_type', default_value='go2')
    mocap = DeclareLaunchArgument('mocap', default_value='true')
    logging = DeclareLaunchArgument('logging', default_value='false')
    controller = DeclareLaunchArgument('controller', default_value='conga_driver')
    model_path = DeclareLaunchArgument('model_path', default_value='',
                                       description='ONNX policy path; empty keeps robot_driver.model_path from YAML')
    provider = DeclareLaunchArgument('provider', default_value = "tensorrt")
    estimator = DeclareLaunchArgument('estimator', default_value="comp_filter")
    is_hardware = DeclareLaunchArgument('is_hardware', default_value='true')
    namespace = DeclareLaunchArgument('namespace', default_value='robot_1')
    robot_description = DeclareLaunchArgument('robot_description', default_value='')
    use_sim_time = DeclareLaunchArgument('use_sim_time', default_value = 'false')


    # Paths to included launch files
    quad_utils_pkg = FindPackageShare('quad_utils')
    robot_driver_pkg = FindPackageShare('robot_driver')
    logging_launch_path = PythonLaunchDescriptionSource(
        [quad_utils_pkg, '/launch/logging.py']
    )
    robot_driver_param_file = PathJoinSubstitution([robot_driver_pkg, 'config', 'robot_driver.yaml'])
    robot_driver_topics_file = PathJoinSubstitution([robot_driver_pkg, 'config', 'robot_driver_topics.yaml'])
    robot_specific_param_file = PathJoinSubstitution([quad_utils_pkg, 'config', LaunchConfiguration('robot_type')])
    robot_specific_param_file = [robot_specific_param_file, TextSubstitution(text='.yaml')]

    def _make_rsp_node():
        return Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{
                'robot_description': ParameterValue(
                    LaunchConfiguration('robot_description'), value_type=str),
                'use_sim_time': LaunchConfiguration('use_sim_time')
            }],
            remappings=[('joint_states', 'state/joints')]
        )

    def _make_robot_driver_node(context):
        policy_path = LaunchConfiguration('model_path').perform(context)
        policy_override = {'robot_driver.model_path': policy_path} if policy_path else {}
        extra_file=LaunchConfiguration('extra_params').perform(context)
        return [Node(
            package='robot_driver',
            executable='robot_driver_node',
            name='robot_driver',
            # output='screen', 
            parameters=[
                robot_driver_param_file,
                robot_driver_topics_file,
                robot_specific_param_file,
                *([extra_file] if extra_file else []),
                {
                    'controller': LaunchConfiguration('controller'),
                    'cpg.sim_unlatched_timing': ParameterValue(LaunchConfiguration('sim_unlatched_timing'), value_type=bool),
                    'cpg.hardware_enabled': ParameterValue(LaunchConfiguration('conga_hardware_enabled'), value_type=bool),
                    'is_hardware': LaunchConfiguration('is_hardware'),
                    'mocap': LaunchConfiguration('mocap'),
                    'namespace': LaunchConfiguration('namespace'),
                    'robot_type': LaunchConfiguration('robot_type'),
                    'estimator_id': LaunchConfiguration('estimator'),
                    **policy_override,
                    'provider': LaunchConfiguration('provider'),
                    'robot_description': ParameterValue(
                        LaunchConfiguration('robot_description'),
                        value_type=str),
                    'use_sim_time': LaunchConfiguration('use_sim_time')
                }
            ]
        )]

    # Hardware mode: this launch is invoked directly (no parent
    # PushRosNamespace) so we push the namespace ourselves. Also brings up
    # robot_state_publisher, since hardware bringup does not have a
    # gazebo-side TF chain.
    hardware_group = GroupAction([
        PushRosNamespace(LaunchConfiguration('namespace')),
        _make_rsp_node(),
        OpaqueFunction(function=_make_robot_driver_node),
    ], condition=IfCondition(LaunchConfiguration('is_hardware')))

    # Sim mode: robot_bringup.py is included from quad_gazebo.py inside a
    # PushRosNamespace(robot_ns), and robot_bringup.py in turn includes
    # this launch. The namespace is therefore already on the stack — DO
    # NOT push it again. robot_state_publisher is owned by robot_bringup
    # in this path.
    sim_group = GroupAction([
        OpaqueFunction(function=_make_robot_driver_node),
    ], condition=UnlessCondition(LaunchConfiguration('is_hardware')))

    def launch_selected_driver(context):
        # The public hardware entry point owns the Conga worker as well as the
        # driver. conga_driver.py includes us with the enable flag already set.
        value = lambda name: LaunchConfiguration(name).perform(context)
        if (value('is_hardware').lower() == 'true'
                and value('controller') in ('cpg', 'conga_driver')
                and value('conga_hardware_enabled').lower() != 'true'):
            return [IncludeLaunchDescription(
                PythonLaunchDescriptionSource([quad_utils_pkg, '/launch/conga_driver.py']),
                launch_arguments={
                    'activate_hardware': 'true',
                    'namespace': value('namespace'),
                }.items())]
        return [OpaqueFunction(function=load_robot_params), hardware_group, sim_group]

    return LaunchDescription([
        DeclareLaunchArgument('sim_unlatched_timing', default_value='false'),
        DeclareLaunchArgument('conga_hardware_enabled',default_value='false'),
        DeclareLaunchArgument('extra_params',default_value='',description='Optional final parameter YAML override'),
        robot_type,
        mocap,
        logging,
        controller,
        model_path,
        provider,
        estimator,
        is_hardware,
        namespace,
        robot_description,
        use_sim_time,

        OpaqueFunction(function=launch_selected_driver),

        # Optional: logging
        GroupAction([
            IncludeLaunchDescription(logging_launch_path)
        ], condition=IfCondition(LaunchConfiguration('logging')))
    ])
