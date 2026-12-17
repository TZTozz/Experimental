import os
from launch import LaunchDescription
# OLD:
# from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
# NEW: added TimerAction to stage startup order
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, Command
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():


    # Packages
    pkg_erl1 = get_package_share_directory('erl1')
    treasure_pkg = get_package_share_directory('treasure_hunt')
    ros2_nav = get_package_share_directory('ros2_navigation')
    aruco_pkg = get_package_share_directory('aruco_opencv')

    aruco_launch = os.path.join(aruco_pkg,'config', 'aruco_tracker.yaml')
    oracle_launch = os.path.join(treasure_pkg,'launch', 'oracle.launch.py')


    # For Plansys2
    bringup_dir = get_package_share_directory('plansys2_bringup')
    print ("bringup_dir:", bringup_dir)
    model_file = LaunchConfiguration('model_file')
    problem_file = LaunchConfiguration('problem_file')
    namespace = LaunchConfiguration('namespace')
    params_file = LaunchConfiguration('params_file')
    action_bt_file = LaunchConfiguration('action_bt_file')
    start_action_bt_file = LaunchConfiguration('start_action_bt_file')
    end_action_bt_file = LaunchConfiguration('end_action_bt_file')
    bt_builder_plugin = LaunchConfiguration('bt_builder_plugin')


    # Config files
    controller_params = os.path.join(pkg_erl1, 'config', 'robot_controller.yaml')
    # UNUSED in this launch file (commented out instead of deleted):
    # velocity_params = os.path.join(pkg_erl1, 'config', 'velocity_node.yaml')
    # treasure_params = os.path.join(pkg_erl1, 'config', 'treasure_finder.yaml')
    pddl_params = os.path.join(pkg_erl1, 'config', 'action_node.yaml')



    gazebo_models_path, ignore_last_dir = os.path.split(pkg_erl1)
    # lets Gazebo find package://erl1/... (e.g. the meshes)
    gz_path = os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    os.environ["GZ_SIM_RESOURCE_PATH"] = gz_path + os.pathsep + gazebo_models_path

    rviz_launch_arg = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='Open RViz.'
    )

    world_arg = DeclareLaunchArgument(
        'world', default_value='treasure_world.sdf',
        description='Name of the Gazebo world file to load'
    )

    x_arg = DeclareLaunchArgument('x', default_value='0.0', description='Spawn x')
    y_arg = DeclareLaunchArgument('y', default_value='-2.0', description='Spawn y')
    yaw_arg = DeclareLaunchArgument('yaw', default_value='0.0', description='Spawn yaw')

    model_arg = DeclareLaunchArgument(
        'model', default_value='my_robot.urdf',
        description='Name of the URDF description to load'
    )

    # Define the path to your URDF or Xacro file
    urdf_file_path = PathJoinSubstitution([
        pkg_erl1,  # Replace with your package name
        "urdf",
        LaunchConfiguration('model')  # Replace with your URDF or Xacro file
    ])

    world_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_erl1, 'launch', 'world.launch.py'),
        ),
        launch_arguments={
        'world': LaunchConfiguration('world'),
        }.items()
    )

    # OLD (did not pass use_sim_time):
    # nav_launch = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(
    #         os.path.join(ros2_nav, 'launch', 'navigation.launch.py'),
    #     )
    # )
    # NEW: explicitly pass use_sim_time (used if navigation.launch.py declares it)
    nav_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros2_nav, 'launch', 'navigation.launch.py'),
        ),
        launch_arguments={
            'use_sim_time': 'true',
        }.items()
    )

    # OLD (did not pass use_sim_time):
    # map_launch = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(
    #         os.path.join(ros2_nav, 'launch', 'mapping.launch.py'),
    #     )
    # )
    # NEW: explicitly pass use_sim_time (used if mapping.launch.py declares it)
    map_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros2_nav, 'launch', 'mapping.launch.py'),
        ),
        launch_arguments={
            'use_sim_time': 'true',
        }.items()
    )

    # Launch rviz
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(pkg_erl1, 'rviz', 'urdf.rviz')],
        condition=IfCondition(LaunchConfiguration('rviz')),
        parameters=[
            {'use_sim_time': True},
        ]
    )

    # Spawn the URDF model using the `/world/<world_name>/create` service
    spawn_urdf_node = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-name", "my_robot",
            "-topic", "robot_description",
            "-x", LaunchConfiguration('x'), "-y", LaunchConfiguration('y'),
            "-z", "0.5", "-Y", LaunchConfiguration('yaw')  # Initial spawn position
        ],
        output="screen",
        parameters=[
            {'use_sim_time': True},
        ]
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            {'robot_description': Command(['xacro', ' ', urdf_file_path]),
             'use_sim_time': True},
        ],
        remappings=[
            ('/tf', 'tf'),
            ('/tf_static', 'tf_static')
        ]
    )

    # UNUSED in this launch file (already commented out in add_action below):
    # joint_state_publisher_gui_node = Node(
    #     package='joint_state_publisher_gui',
    #     executable='joint_state_publisher_gui',
    #     parameters=[{'use_sim_time': True}],
    # )

    gz_image_bridge_node = Node(
        package="ros_gz_image",
        executable="image_bridge",
        arguments=[
            "/camera/image",
        ],
        output="screen",
        parameters=[
            {'use_sim_time': True,
             'camera.image.compressed.jpeg_quality': 75},
        ],
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            os.path.join(pkg_erl1, 'config', 'ekf.yaml'),
            {'use_sim_time': True},
             ]
    )



    gz_bridge_node = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
            "/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
            "/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model",
            #"/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
            #"/camera/image@sensor_msgs/msg/Image[gz.msgs.Image",
            "/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
            "/camera_joint/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double",
            "/imu@sensor_msgs/msg/Imu[gz.msgs.IMU",
            "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
           # "/scan/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked",
           # "/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image",
           # "/camera/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked",

        ],
        output="screen",
        parameters=[
            {'use_sim_time': True},
        ]
    )

    declare_model_file_cmd = DeclareLaunchArgument(
        'model_file',
        default_value=os.path.join(treasure_pkg, "pddl", "treasure_domain.pddl"),
        description='PDDL Model file'
    )

    declare_problem_file_cmd = DeclareLaunchArgument(
        'problem_file',
        default_value=os.path.join(treasure_pkg, "pddl", "treasure_problem.pddl"),
        description='PDDL Problem file')

    declare_namespace_cmd = DeclareLaunchArgument(
        'namespace',
        default_value='',
        description='Namespace')

    declare_params_file_cmd = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(
            bringup_dir, 'params', 'plansys2_params.yaml'),
        description='Full path to the ROS2 parameters file to use for all launched nodes')

    declare_action_bt_file_cmd = DeclareLaunchArgument(
        'action_bt_file',
        default_value=os.path.join(
            get_package_share_directory('plansys2_executor'),
            'behavior_trees', 'plansys2_action_bt.xml'),
        description='BT representing a PDDL action')

    declare_start_action_bt_file_cmd = DeclareLaunchArgument(
        'start_action_bt_file',
        default_value=os.path.join(
            get_package_share_directory('plansys2_executor'),
            'behavior_trees', 'plansys2_start_action_bt.xml'),
        description='BT representing a PDDL start action')

    declare_end_action_bt_file_cmd = DeclareLaunchArgument(
        'end_action_bt_file',
        default_value=os.path.join(
            get_package_share_directory('plansys2_executor'),
            'behavior_trees', 'plansys2_end_action_bt.xml'),
        description='BT representing a PDDL end action')

    declare_bt_builder_plugin_cmd = DeclareLaunchArgument(
        'bt_builder_plugin',
        default_value='SimpleBTBuilder',
        description='Behavior tree builder plugin.',
    )

    domain_expert_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('plansys2_domain_expert'),
            'launch',
            'domain_expert_launch.py')),
        launch_arguments={
            'model_file': model_file,
            'namespace': namespace,
            'params_file': params_file
        }.items())


    problem_expert_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('plansys2_problem_expert'),
            'launch',
            'problem_expert_launch.py')),
        launch_arguments={
            'model_file': model_file,
            'problem_file': problem_file,
            'namespace': namespace,
            'params_file': params_file
        }.items())
    executor_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('plansys2_executor'),
            'launch',
            'executor_launch.py')),
        launch_arguments={
            'namespace': namespace,
            'params_file': params_file,
            'default_action_bt_xml_filename': action_bt_file,
            'default_start_action_bt_xml_filename': start_action_bt_file,
            'default_end_action_bt_xml_filename': end_action_bt_file,
            'bt_builder_plugin': bt_builder_plugin,
        }.items())

    planner_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('plansys2_planner'),
            'launch',
            'planner_launch.py')),
        launch_arguments={
            'namespace': namespace,
            'params_file': params_file
        }.items())


    lifecycle_manager_cmd = Node(
        package='plansys2_lifecycle_manager',
        executable='lifecycle_manager_node',
        name='lifecycle_manager_node',
        namespace=namespace,
        output='screen',
        parameters=[])

    robot_controller_node = Node(
        package='erl1',
        executable='RobotController',
        name='robot_controller',
        output='screen',
        parameters=[
            controller_params,
            {'use_sim_time': True},
        ],
    )

    move_cmd = Node(
        package='erl1',
        executable='MoveTo',
        namespace=namespace,
        output='screen',
        parameters=[pddl_params, {'use_sim_time': True}],
    )

    pick_key = Node(
        package='erl1',
        executable='PickKey',
        name='pick_key_node',
        namespace=namespace,
        output='screen',
        parameters=[pddl_params, {'use_sim_time': True}],
    )

    claim_treasure = Node(
        package='erl1',
        executable='ClaimTreasure',
        name='claim_treasure_node',
        namespace=namespace,
        output='screen',
        parameters=[pddl_params, {'use_sim_time': True}],
    )

    read_clue = Node(
        package='erl1',
        executable='ReadClue',
        name='read_clue_node',
        namespace=namespace,
        output='screen',
        parameters=[pddl_params, {'use_sim_time': True}],
    )

    search_marker = Node(
        package='erl1',
        executable='SearchMarker',
        name='search_marker_node',
        namespace=namespace,
        output='screen',
        parameters=[pddl_params, {'use_sim_time': True}],
    )

    plan_and_execute = Node(
        package='erl1',
        executable='get_plan_and_execute',
        name='plan_node',
        namespace=namespace,
        output='screen',
        parameters=[pddl_params, {'use_sim_time': True}],
    )

    oracle_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(oracle_launch)
    )

    aruco_tracker_node = Node(
        package='aruco_opencv',
        executable='aruco_tracker_autostart',
        name='aruco_tracker',
        output='screen',
        parameters=[aruco_launch, {'use_sim_time': True}],
        remappings=[
            ('image', '/camera/image'),
            ('camera_info', '/camera/camera_info'),
        ]
    )

    # ------------------------------------------------------------------
    # NEW: Staged startup using TimerAction so dependencies come up first
    # ------------------------------------------------------------------
    # Stage 1 (t=3s): spawn robot AFTER world_launch & robot_state_publisher
    delayed_spawn = TimerAction(
        period=3.0,
        actions=[
            spawn_urdf_node,
            robot_controller_node,
            ekf_node,
        ],
    )

    # Stage 2 (t=6s): start mapping AFTER spawn & ekf_node so /scan and odom->link_chassis exist
    delayed_mapping = TimerAction(
        period=6.0,
        actions=[
            map_launch,
        ],
    )

    # Stage 3 (t=12s): start Nav2 & PlanSys2 action nodes AFTER mapping creates the map frame
    delayed_nav = TimerAction(
        period=12.0,
        actions=[
            nav_launch,
            move_cmd,
            pick_key,
            claim_treasure,
            read_clue,
            search_marker,
        ],
    )

    # Stage 4 (t=18s): start planning/execution AFTER Nav2 & action nodes are up
    delayed_plan = TimerAction(
        period=18.0,
        actions=[
            plan_and_execute,
        ],
    )

    launchDescriptionObject = LaunchDescription()

    # Stage 0 (t=0s): launch arguments & PlanSys2 core
    launchDescriptionObject.add_action(declare_model_file_cmd)
    launchDescriptionObject.add_action(declare_problem_file_cmd)
    launchDescriptionObject.add_action(declare_namespace_cmd)
    launchDescriptionObject.add_action(declare_params_file_cmd)
    launchDescriptionObject.add_action(declare_action_bt_file_cmd)
    launchDescriptionObject.add_action(declare_start_action_bt_file_cmd)
    launchDescriptionObject.add_action(declare_end_action_bt_file_cmd)
    launchDescriptionObject.add_action(declare_bt_builder_plugin_cmd)

    launchDescriptionObject.add_action(domain_expert_cmd)
    launchDescriptionObject.add_action(problem_expert_cmd)
    launchDescriptionObject.add_action(planner_cmd)
    launchDescriptionObject.add_action(executor_cmd)
    launchDescriptionObject.add_action(lifecycle_manager_cmd)

    launchDescriptionObject.add_action(rviz_launch_arg)
    launchDescriptionObject.add_action(world_arg)
    launchDescriptionObject.add_action(model_arg)
    launchDescriptionObject.add_action(x_arg)
    launchDescriptionObject.add_action(y_arg)
    launchDescriptionObject.add_action(yaw_arg)

    # Stage 0 (t=0s): Gazebo world, robot_state_publisher (BEFORE spawn), bridges, RViz
    launchDescriptionObject.add_action(world_launch)
    launchDescriptionObject.add_action(rviz_node)
    launchDescriptionObject.add_action(robot_state_publisher_node)
    # MOVED to delayed_spawn (t=3.0s) so it runs after world_launch and robot_state_publisher_node:
    # launchDescriptionObject.add_action(spawn_urdf_node)
    # launchDescriptionObject.add_action(robot_controller_node)
    # launchDescriptionObject.add_action(joint_state_publisher_gui_node)
    launchDescriptionObject.add_action(gz_bridge_node)
    launchDescriptionObject.add_action(gz_image_bridge_node)
    # MOVED to delayed_spawn (t=3.0s):
    # launchDescriptionObject.add_action(ekf_node)

    # MOVED to delayed_nav (t=12.0s):
    # launchDescriptionObject.add_action(pick_key)
    # launchDescriptionObject.add_action(claim_treasure)
    # launchDescriptionObject.add_action(read_clue)
    # launchDescriptionObject.add_action(search_marker)
    # MOVED to delayed_plan (t=18.0s):
    # launchDescriptionObject.add_action(plan_and_execute)
    # MOVED to delayed_nav (t=12.0s):
    # launchDescriptionObject.add_action(move_cmd)

    # MOVED to delayed_nav (t=12.0s) so it starts AFTER map_launch:
    # launchDescriptionObject.add_action(nav_launch)
    # MOVED to delayed_mapping (t=6.0s) so it starts BEFORE nav_launch:
    # launchDescriptionObject.add_action(map_launch)

    launchDescriptionObject.add_action(oracle_cmd)
    launchDescriptionObject.add_action(aruco_tracker_node)

    # NEW: add staged TimerActions
    launchDescriptionObject.add_action(delayed_spawn)
    launchDescriptionObject.add_action(delayed_mapping)
    launchDescriptionObject.add_action(delayed_nav)
    launchDescriptionObject.add_action(delayed_plan)

    return launchDescriptionObject
