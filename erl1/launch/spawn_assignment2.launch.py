import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource, AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, Command
from launch_ros.actions import Node, SetParameter
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_erl1 = get_package_share_directory('erl1')
    treasure_pkg = get_package_share_directory('treasure_hunt')
    ros2_nav = get_package_share_directory('ros2_navigation')
    aruco_pkg = get_package_share_directory('aruco_opencv')
    bringup_dir = get_package_share_directory('plansys2_bringup')

    aruco_launch = os.path.join(aruco_pkg, 'launch', 'aruco_tracker.launch.xml')
    oracle_launch = os.path.join(treasure_pkg, 'launch', 'oracle.launch.py')
    pddl_params = os.path.join(pkg_erl1, 'config', 'action_node.yaml')

    model_file = LaunchConfiguration('model_file')
    problem_file = LaunchConfiguration('problem_file')
    namespace = LaunchConfiguration('namespace')
    params_file = LaunchConfiguration('params_file')
    action_bt_file = LaunchConfiguration('action_bt_file')
    start_action_bt_file = LaunchConfiguration('start_action_bt_file')
    end_action_bt_file = LaunchConfiguration('end_action_bt_file')
    bt_builder_plugin = LaunchConfiguration('bt_builder_plugin')

    gazebo_models_path, _ = os.path.split(pkg_erl1)
    gz_path = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    os.environ['GZ_SIM_RESOURCE_PATH'] = gz_path + os.pathsep + gazebo_models_path

    rviz_launch_arg = DeclareLaunchArgument('rviz', default_value='true')
    world_arg = DeclareLaunchArgument('world', default_value='treasure_world.sdf')
    x_arg = DeclareLaunchArgument('x', default_value='0.0')
    y_arg = DeclareLaunchArgument('y', default_value='-2.0')
    yaw_arg = DeclareLaunchArgument('yaw', default_value='0.0')
    model_arg = DeclareLaunchArgument('model', default_value='my_robot.urdf')

    urdf_file_path = PathJoinSubstitution([
        pkg_erl1, 'urdf', LaunchConfiguration('model')
    ])

    world_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_erl1, 'launch', 'world.launch.py')),
        launch_arguments={'world': LaunchConfiguration('world')}.items(),
    )

    localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros2_nav, 'launch', 'localization.launch.py')
        )
    )

    nav_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros2_nav, 'launch', 'navigation.launch.py')
        )
    )

    aruco_tracker_launch = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(aruco_launch)
    )

    oracle_node_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(oracle_launch)
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(pkg_erl1, 'rviz', 'urdf.rviz')],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    spawn_urdf_node = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'my_robot',
            '-topic', 'robot_description',
            '-x', LaunchConfiguration('x'),
            '-y', LaunchConfiguration('y'),
            '-z', '0.5',
            '-Y', LaunchConfiguration('yaw'),
        ],
        output='screen',
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': Command(['xacro', ' ', urdf_file_path])}],
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
    )

    gz_image_bridge_node = Node(
        package='ros_gz_image',
        executable='image_bridge',
        arguments=['/camera/image'],
        output='screen',
        parameters=[{'camera.image.compressed.jpeg_quality': 75}],
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[os.path.join(pkg_erl1, 'config', 'ekf.yaml')],
    )

    gz_bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/camera_joint/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double',
            '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
        ],
        output='screen',
    )

    declare_model_file_cmd = DeclareLaunchArgument(
        'model_file',
        default_value=os.path.join(treasure_pkg, 'pddl', 'treasure_domain.pddl'),
    )
    declare_problem_file_cmd = DeclareLaunchArgument(
        'problem_file',
        default_value=os.path.join(treasure_pkg, 'pddl', 'treasure_problem.pddl'),
    )
    declare_namespace_cmd = DeclareLaunchArgument('namespace', default_value='')
    declare_params_file_cmd = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(bringup_dir, 'params', 'plansys2_params.yaml'),
    )
    declare_action_bt_file_cmd = DeclareLaunchArgument(
        'action_bt_file',
        default_value=os.path.join(
            get_package_share_directory('plansys2_executor'),
            'behavior_trees', 'plansys2_action_bt.xml',
        ),
    )
    declare_start_action_bt_file_cmd = DeclareLaunchArgument(
        'start_action_bt_file',
        default_value=os.path.join(
            get_package_share_directory('plansys2_executor'),
            'behavior_trees', 'plansys2_start_action_bt.xml',
        ),
    )
    declare_end_action_bt_file_cmd = DeclareLaunchArgument(
        'end_action_bt_file',
        default_value=os.path.join(
            get_package_share_directory('plansys2_executor'),
            'behavior_trees', 'plansys2_end_action_bt.xml',
        ),
    )
    declare_bt_builder_plugin_cmd = DeclareLaunchArgument(
        'bt_builder_plugin', default_value='SimpleBTBuilder'
    )

    domain_expert_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('plansys2_domain_expert'),
            'launch', 'domain_expert_launch.py',
        )),
        launch_arguments={
            'model_file': model_file,
            'namespace': namespace,
            'params_file': params_file,
        }.items(),
    )

    problem_expert_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('plansys2_problem_expert'),
            'launch', 'problem_expert_launch.py',
        )),
        launch_arguments={
            'model_file': model_file,
            'problem_file': problem_file,
            'namespace': namespace,
            'params_file': params_file,
        }.items(),
    )

    executor_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('plansys2_executor'),
            'launch', 'executor_launch.py',
        )),
        launch_arguments={
            'namespace': namespace,
            'params_file': params_file,
            'default_action_bt_xml_filename': action_bt_file,
            'default_start_action_bt_xml_filename': start_action_bt_file,
            'default_end_action_bt_xml_filename': end_action_bt_file,
            'bt_builder_plugin': bt_builder_plugin,
        }.items(),
    )

    planner_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('plansys2_planner'),
            'launch', 'planner_launch.py',
        )),
        launch_arguments={
            'namespace': namespace,
            'params_file': params_file,
        }.items(),
    )

    lifecycle_manager_cmd = Node(
        package='plansys2_lifecycle_manager',
        executable='lifecycle_manager_node',
        name='lifecycle_manager_node',
        namespace=namespace,
        output='screen',
    )

    move_cmd = Node(
        package='erl1',
        executable='MoveTo',
        name='move_to_node',
        namespace=namespace,
        output='screen',
        parameters=[pddl_params],
    )

    search_marker = Node(
        package='erl1',
        executable='SearchMarker',
        name='search_marker_node',
        namespace=namespace,
        output='screen',
        parameters=[pddl_params],
    )

    read_clue = Node(
        package='erl1',
        executable='ReadClue',
        name='read_clue_node',
        namespace=namespace,
        output='screen',
        parameters=[pddl_params],
    )

    pick_key = Node(
        package='erl1',
        executable='PickKey',
        name='pick_key_node',
        namespace=namespace,
        output='screen',
        parameters=[pddl_params],
    )

    claim_treasure = Node(
        package='erl1',
        executable='ClaimTreasure',
        name='claim_treasure_node',
        namespace=namespace,
        output='screen',
        parameters=[pddl_params],
    )

    plan_and_execute = Node(
        package='erl1',
        executable='get_plan_and_execute',
        name='plan_node',
        namespace=namespace,
        output='screen',
    )

    return LaunchDescription([
        SetParameter(name='use_sim_time', value=True),

        declare_model_file_cmd,
        declare_problem_file_cmd,
        declare_namespace_cmd,
        declare_params_file_cmd,
        declare_action_bt_file_cmd,
        declare_start_action_bt_file_cmd,
        declare_end_action_bt_file_cmd,
        declare_bt_builder_plugin_cmd,

        rviz_launch_arg,
        world_arg,
        model_arg,
        x_arg,
        y_arg,
        yaw_arg,

        world_launch,
        spawn_urdf_node,
        robot_state_publisher_node,
        gz_bridge_node,
        gz_image_bridge_node,
        ekf_node,
        rviz_node,

        localization_launch,
        nav_launch,
        aruco_tracker_launch,
        oracle_node_launch,

        domain_expert_cmd,
        problem_expert_cmd,
        planner_cmd,
        executor_cmd,
        lifecycle_manager_cmd,

        move_cmd,
        search_marker,
        read_clue,
        pick_key,
        claim_treasure,

        TimerAction(period=10.0, actions=[plan_and_execute]),
    ])