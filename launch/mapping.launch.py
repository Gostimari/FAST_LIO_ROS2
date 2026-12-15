import os.path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import IfCondition

from launch_ros.actions import Node


def generate_launch_description():
    package_path = get_package_share_directory('fast_lio')
    default_config_path = os.path.join(package_path, 'config')
    default_rviz_config_path = os.path.join(
        package_path, 'rviz', 'fastlio.rviz')

    use_sim_time = LaunchConfiguration('use_sim_time')
    config_path = LaunchConfiguration('config_path')
    config_file = LaunchConfiguration('config_file')
    rviz_use = LaunchConfiguration('rviz')
    rviz_cfg = LaunchConfiguration('rviz_cfg')
    base_frame = LaunchConfiguration('base_frame')
    body_frame = LaunchConfiguration('body_frame')

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
        description='Use simulation (Gazebo) clock if true'
    )
    declare_config_path_cmd = DeclareLaunchArgument(
        'config_path', default_value=default_config_path,
        description='Yaml config file path'
    )
    declare_config_file_cmd = DeclareLaunchArgument(
        'config_file', default_value='ouster128.yaml',
        description='Config file'
    )
    declare_rviz_cmd = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='Use RViz to monitor results'
    )
    declare_rviz_config_path_cmd = DeclareLaunchArgument(
        'rviz_cfg', default_value=default_rviz_config_path,
        description='RViz config file path'
    )

    # FAST-LIO estimates the pose of the IMU, published as `body`. Robot trees
    # instead root at base_link, so pass base_frame:=base_link to also publish
    # the static body -> base_link transform that joins the two.
    declare_base_frame_cmd = DeclareLaunchArgument(
        'base_frame', default_value='',
        description='Robot root frame (e.g. base_link). When set, a static '
                    'body_frame -> base_frame transform is published'
    )
    declare_body_frame_cmd = DeclareLaunchArgument(
        'body_frame', default_value='body',
        description='Frame FAST-LIO publishes its pose in (its IMU frame); '
                    'keep it as the config publish.body_frame value'
    )
    declare_base_xyz_cmd = DeclareLaunchArgument(
        'body_to_base_xyz', default_value='0.68 0.01 -0.10',
        description='body_frame -> base_frame translation: the inverse of the '
                    'IMU pose in the robot root frame (vl400 sentry default, '
                    'where base_link -> imu_link = -0.68 -0.01 0.10)'
    )
    declare_base_rpy_cmd = DeclareLaunchArgument(
        'body_to_base_rpy', default_value='0 0 0',
        description='body_frame -> base_frame rotation (roll pitch yaw, rad)'
    )

    def static_base_tf(context):
        frame = base_frame.perform(context).strip()
        if not frame:
            return []
        xyz = [v for v in LaunchConfiguration('body_to_base_xyz')
               .perform(context).split()]
        rpy = [v for v in LaunchConfiguration('body_to_base_rpy')
               .perform(context).split()]
        if len(xyz) != 3 or len(rpy) != 3:
            raise RuntimeError(
                'body_to_base_xyz and body_to_base_rpy must each have 3 values, '
                f'got: {xyz} / {rpy}')
        return [Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='fastlio_body_to_base',
            arguments=['--x', xyz[0], '--y', xyz[1], '--z', xyz[2],
                       '--roll', rpy[0], '--pitch', rpy[1], '--yaw', rpy[2],
                       '--frame-id', body_frame.perform(context),
                       '--child-frame-id', frame],
        )]

    fast_lio_node = Node(
        package='fast_lio',
        executable='fastlio_mapping',
        parameters=[PathJoinSubstitution([config_path, config_file]),
                    {'use_sim_time': use_sim_time}],
        output='screen'
    )
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_cfg],
        condition=IfCondition(rviz_use)
    )

    ld = LaunchDescription()
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_config_path_cmd)
    ld.add_action(declare_config_file_cmd)
    ld.add_action(declare_rviz_cmd)
    ld.add_action(declare_rviz_config_path_cmd)
    ld.add_action(declare_base_frame_cmd)
    ld.add_action(declare_body_frame_cmd)
    ld.add_action(declare_base_xyz_cmd)
    ld.add_action(declare_base_rpy_cmd)

    ld.add_action(fast_lio_node)
    ld.add_action(OpaqueFunction(function=static_base_tf))
    ld.add_action(rviz_node)

    return ld
