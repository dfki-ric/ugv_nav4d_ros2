from launch import LaunchDescription
from launch_ros.actions import Node, SetParameter
from launch.substitutions import LaunchConfiguration, PythonExpression
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable

import os

# respawn:=true restarts a crashed node after this delay [s]. The planner
# reloads its map (mls_file_path) and loses the current preview, waypoints and
# keep-out zones; a route the follower is executing continues. A restarted
# follow_path_client cancels FollowPath goals it no longer tracks and reports
# READY (the mission tree replans).
RESPAWN_DELAY = 2.0


def generate_launch_description():

    respawn = dict(respawn=PythonExpression(["'", LaunchConfiguration("respawn"), "' == 'true'"]),
                   respawn_delay=RESPAWN_DELAY)

    default_param_file = os.path.join(
        get_package_share_directory('ugv_nav4d_ros2'),
        'config',
        'params.yaml'
        )

    declared_arguments = []

    declared_arguments.append(
	DeclareLaunchArgument(
            'use_sim_time',
            # Pass use_sim_time:=true when launching against the Gazebo sim;
            # forgetting it produces wall-clock path stamps that the (sim-time)
            # TF tree rejects as "Transform data too old".
            default_value='false',
        )
    )

    declared_arguments.append(
        SetParameter(
            name="use_sim_time",
            value=LaunchConfiguration("use_sim_time"),
        )
    )
    
    declared_arguments.append(
	DeclareLaunchArgument(
            'main_param_file',
            default_value=default_param_file,
            description='Full path to main parameter file to load')	
    )
    
    declared_arguments.append(
        DeclareLaunchArgument(
            'pointcloud_topic',
            default_value='/map',
            description='Topic name of the pointcloud used to generate MLS map'
        )
    )
    
    declared_arguments.append(
        DeclareLaunchArgument(
            'goal_topic',
            default_value='/ugv_nav4d_ros2/goal_pose',
            description='Topic name of the goal pose'
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            'pose_samples_topic',
            default_value='/ugv_nav4d_ros2/start_pose',
            description='Topic name of the goal pose'
        )
    )    

    declared_arguments.append(
        DeclareLaunchArgument(
            'respawn',
            default_value='false',
            choices=['true', 'false'],
            description='restart crashed nodes (after 2 s)'
        )
    )

    # 1. Headless planner node
    declared_arguments.append(
        Node(
        package="ugv_nav4d_ros2",
        executable="ugv_nav4d_ros2_node",
        name="ugv_nav4d_ros2",
        output="screen",
        **respawn,
        remappings=[
                ("/ugv_nav4d_ros2/pointcloud", LaunchConfiguration("pointcloud_topic")),
                ("/ugv_nav4d_ros2/goal_pose", LaunchConfiguration("goal_topic")),
                ("/ugv_nav4d_ros2/start_pose", LaunchConfiguration("pose_samples_topic")),
            ],
        parameters=[LaunchConfiguration("main_param_file")],
        )
    )

    declared_arguments.append(
        Node(
            package="ugv_nav4d_ros2",
            executable="bag_recorder.py",
            name="nav_bag_recorder",
            output="screen",
        **respawn,
            # extra_topics (robot cmd_vel/odometry) from the nav_bag_recorder section
            parameters=[LaunchConfiguration("main_param_file")],
        )
    )

    declared_arguments.append(
        Node(
        package="ugv_nav4d_ros2",
        executable="visualize_path.py",
        name="ugv_nav4d_path_visualization",
        output="screen",
        **respawn,
        remappings=[],
        parameters=[],
        )
    )

    declared_arguments.append(
        Node(
        package="ugv_nav4d_ros2",
        executable="follow_path_client.py",
        name="ugv_nav4d_follow_path_client",
        output="screen",
        **respawn,
        parameters=[LaunchConfiguration("main_param_file")],
        )
    )

    declared_arguments.append(
        Node(
        package="ugv_nav4d_ros2",
        executable="field_operations.py",
        name="ugv_nav4d_field_operations",
        output="screen",
        **respawn,
        parameters=[LaunchConfiguration("main_param_file")],
        )
    )

    return LaunchDescription(declared_arguments)
