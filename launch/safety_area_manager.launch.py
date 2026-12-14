#!/usr/bin/env python3

import launch
import os
import sys

from launch_ros.actions import ComposableNodeContainer, LoadComposableNodes
from launch_ros.descriptions import ComposableNode
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import (
    LaunchConfiguration,
    IfElseSubstitution,
    PythonExpression,
    PathJoinSubstitution,
    EnvironmentVariable,
)

from ament_index_python.packages import get_package_share_directory
from mrs_lib import component_container

container_executable, container_arguments = component_container('events-cbg')

def generate_launch_description():

    ld = launch.LaunchDescription()

    pkg_name = "mrs_uav_managers"

    this_pkg_path = get_package_share_directory(pkg_name)
    namespace = 'safety_area_manager'

    # #{ uav_name

    uav_name = LaunchConfiguration('uav_name')

    ld.add_action(DeclareLaunchArgument(
        'uav_name',
        default_value=os.getenv('UAV_NAME', "uav1"),
        description="The uav name used for namespacing.",
    ))

    # #} end of custom_config

    # #{ standalone

    standalone = LaunchConfiguration('standalone')

    declare_standalone = DeclareLaunchArgument(
        'standalone',
        default_value='true',
        description='Whether to start a as a standalone or load into an existing container.'
    )

    ld.add_action(declare_standalone)

    # the TF buffer is shared only between the managers in the shared container, the transform manager owns it there
    use_shared_tf_buffer = IfElseSubstitution(condition=standalone, if_value='false', else_value='true')

    # #} end of standalone

    # #{ container_name

    container_name = LaunchConfiguration('container_name')

    declare_container_name = DeclareLaunchArgument(
        'container_name',
        default_value='',
        description='Name of an existing container to load into (if standalone is false)'
    )

    ld.add_action(declare_container_name)

    # #} end of container_name

    # #{ custom_config

    custom_config = LaunchConfiguration('custom_config')

    # this adds the args to the list of args available for this launch files
    # these args can be listed at runtime using -s flag
    # default_value is required to if the arg is supposed to be optional at launch time
    ld.add_action(DeclareLaunchArgument(
        'custom_config',
        default_value="",
        description="Path to the custom configuration file. The path can be absolute, starting with '/' or relative to the current working directory",
    ))

    # behaviour:
    #     custom_config == "" => custom_config: ""
    #     custom_config == "/<path>" => custom_config: "/<path>"
    #     custom_config == "<path>" => custom_config: "$(pwd)/<path>"
    custom_config = IfElseSubstitution(
        condition=PythonExpression(['"', custom_config, '" != "" and ',
                                   'not "', custom_config, '".startswith("/")']),
        if_value=PathJoinSubstitution([EnvironmentVariable('PWD'), custom_config]),
        else_value=custom_config
    )

    # #} end of custom_config

    # #{ platform_config

    platform_config = LaunchConfiguration('platform_config')

    # this adds the args to the list of args available for this launch files
    # these args can be listed at runtime using -s flag
    # default_value is required to if the arg is supposed to be optional at launch time
    ld.add_action(DeclareLaunchArgument(
        'platform_config',
        default_value="",
        description="Path to the platform configuration file. The path can be absolute, starting with '/' or relative to the current working directory",
    ))

    # behaviour:
    #     platform_config == "" => platform_config: ""
    #     platform_config == "/<path>" => platform_config: "/<path>"
    #     platform_config == "<path>" => platform_config: "$(pwd)/<path>"
    platform_config = IfElseSubstitution(
        condition=PythonExpression(['"', platform_config, '" != "" and ',
                                   'not "', platform_config, '".startswith("/")']),
        if_value=PathJoinSubstitution([EnvironmentVariable('PWD'), platform_config]),
        else_value=platform_config
    )

    # #} end of platform_config

    # #{ world_config

    world_config = LaunchConfiguration('world_config')

    # this adds the args to the list of args available for this launch files
    # these args can be listed at runtime using -s flag
    # default_value is required to if the arg is supposed to be optional at launch time
    ld.add_action(DeclareLaunchArgument(
        'world_config',
        default_value="",
        description="Path to the world configuration file. The path can be absolute, starting with '/' or relative to the current working directory",
    ))

    # behaviour:
    #     world_config == "" => world_config: ""
    #     world_config == "/<path>" => world_config: "/<path>"
    #     world_config == "<path>" => world_config: "$(pwd)/<path>"
    world_config = IfElseSubstitution(
        condition=PythonExpression(['"', world_config, '" != "" and ',
                                   'not "', world_config, '".startswith("/")']),
        if_value=PathJoinSubstitution([EnvironmentVariable('PWD'), world_config]),
        else_value=world_config
    )

    # #} end of world_config

    # #{ network_config

    network_config = LaunchConfiguration('network_config')

    # this adds the args to the list of args available for this launch files
    # these args can be listed at runtime using -s flag
    # default_value is required to if the arg is supposed to be optional at launch time
    ld.add_action(DeclareLaunchArgument(
        'network_config',
        default_value="",
        description="Path to the network configuration file. The path can be absolute, starting with '/' or relative to the current working directory",
    ))

    # behaviour:
    #     network_config == "" => network_config: ""
    #     network_config == "/<path>" => network_config: "/<path>"
    #     network_config == "<path>" => network_config: "$(pwd)/<path>"
    network_config = IfElseSubstitution(
        condition=PythonExpression(['"', network_config, '" != "" and ',
                                   'not "', network_config, '".startswith("/")']),
        if_value=PathJoinSubstitution([EnvironmentVariable('PWD'), network_config]),
        else_value=network_config
    )

    # #} end of network_config

    # #{ use_sim_time

    use_sim_time = LaunchConfiguration('use_sim_time')

    ld.add_action(DeclareLaunchArgument(
        'use_sim_time',
        default_value=os.getenv('USE_SIM_TIME', "false"),
        description="Should the node subscribe to sim time?",
    ))

    # #} end of custom_config

    # #{ uav_mass

    uav_mass = LaunchConfiguration('uav_mass')

    ld.add_action(DeclareLaunchArgument(
        'uav_mass',
        default_value=os.getenv('UAV_MASS', "-1.0"),
        description="Nominal UAV MASS.",
    ))

    # #} end of custom_config

    # #{ log_level

    ld.add_action(DeclareLaunchArgument(name='log_level', default_value='info'))

    # #} end of log_level

    # #{ safety area manager node

    safety_area_manager_node = ComposableNode(

        package=pkg_name,
        plugin='mrs_uav_managers::safety_area_manager::SafetyAreaManager',
        namespace=uav_name,
        name='safety_area_manager',

        parameters=[
            {"uav_name": uav_name},
            {"use_shared_tf_buffer": use_shared_tf_buffer},
            {"use_sim_time": use_sim_time},
            {"enable_profiler": False},
            {'private_config': this_pkg_path + '/config/private/safety_area_manager.yaml'},
            {'platform_config': platform_config},
            {'custom_config': custom_config},
            {'world_config': world_config},
        ],

        remappings=[
            # subscribers
            ("~/hw_api_capabilities_in", "hw_api/capabilities"),
            ("~/odometry_in", "estimation_manager/odom_main"),
            ("~/gnss_in", "hw_api/gnss"),
            ("~/control_manager_diagnostics_in", "control_manager/diagnostics"),
            ("~/estimation_diagnostics_in", "estimation_manager/diagnostics"),
            ("~/max_z_in", "estimation_manager/max_flight_z_agl"),
            # publishers
            ("~/diagnostics_out", "~/diagnostics"),
            ("~/errors", "errors"),
            # services
            ("~/point_in_safety_area_3d_in", "~/point_in_safety_area_3d"),
            ("~/point_in_safety_area_2d_in", "~/point_in_safety_area_2d"),
            ("~/path_in_safety_area_3d_in", "~/path_in_safety_area_3d"),
            ("~/path_in_safety_area_2d_in", "~/path_in_safety_area_2d"),
            ("~/toggle_safety_area_in", "~/toggle_safety_area"),
            ("~/set_safety_border_in", "~/set_safety_border"),
            ("~/add_obstacle_in", "~/add_obstacle"),
            ("~/set_obstacle_in", "~/set_obstacle"),
            ("~/get_max_z_in", "~/get_max_z"),
            ("~/get_min_z_in", "~/get_min_z"),
            ("~/is_safety_zone_enabled_in", "~/is_safety_zone_enabled"),
            ("~/update_world_origin_in", "~/update_world_origin"),
            ("~/set_world_origin_out", "estimation_manager/set_world_origin"),
            # markers
            ("~/static_markers_out", "~/static_markers"),
            ("~/static_markers_coordinates_out", "~/static_markers_coordinates"),
        ],

        extra_arguments=[
            {'use_intra_process_comms': True}
        ],
    )

    load_into_existing = LoadComposableNodes(
        target_container=container_name,
        composable_node_descriptions=[safety_area_manager_node],
        condition=UnlessCondition(standalone)
    )

    ld.add_action(load_into_existing)

    # #} end of safety area manager node

    # #{ standalone container

    standalone_container = ComposableNodeContainer(
        namespace=uav_name,
        name=namespace + '_container',
        package='rclcpp_components',
        executable=container_executable,
        output="screen",
        arguments=container_arguments + ['--ros-args', '--log-level', LaunchConfiguration('log_level')],
        # prefix=['debug_roslaunch ' + os.ttyname(sys.stdout.fileno())],
        composable_node_descriptions=[safety_area_manager_node],
        parameters=[
            {'thread_num': os.cpu_count()},
            {'use_sim_time': use_sim_time},
        ],
        condition=IfCondition(standalone)
    )

    ld.add_action(standalone_container)

    # #} end of own container

    return ld
