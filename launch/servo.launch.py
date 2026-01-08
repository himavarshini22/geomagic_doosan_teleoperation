# from launch import LaunchDescription
# from launch.actions import IncludeLaunchDescription, ExecuteProcess
# from launch.launch_description_sources import PythonLaunchDescriptionSource
# from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
# from ament_index_python.packages import get_package_share_directory
# from moveit_configs_utils import MoveItConfigsBuilder
# import os

# def generate_launch_description():
#     # --- Paths ---
#     doosan_bringup_pkg = FindPackageShare('dsr_bringup2')
#     teleop_pkg = FindPackageShare('geomagic_doosan_teleop')
    
#     # 1. Configuration Files
#     servo_config_path = os.path.join(
#         get_package_share_directory('geomagic_doosan_teleop'), 
#         'config', 
#         'doosan_servo_config.yaml'
#     )
    
#     velocity_controller_config = os.path.join(
#         get_package_share_directory('geomagic_doosan_teleop'),
#         'config',
#         'doosan_velocity_controller.yaml'
#     )

#     # 2. CRITICAL FIX: Load the SRDF File (Robot Semantic Description)
#     # We read the file content into a string to pass it as a parameter
#     # This prevents the "Could not find parameter robot_description_semantic" crash
#     srdf_path = os.path.join(
#         get_package_share_directory('dsr_moveit_config_a0509'),
#         'config',
#         'dsr.srdf'
#     )
    
#     # Read the file
#     with open(srdf_path, 'r') as f:
#         robot_description_semantic_content = f.read()

#     # --- Nodes ---

#     # 3. Launch Doosan Robot (Virtual)
#     launch_doosan = IncludeLaunchDescription(
#         PythonLaunchDescriptionSource([doosan_bringup_pkg, '/launch/dsr_bringup2_moveit.launch.py']),
#         launch_arguments={'model': 'a0509', 'mode': 'virtual', 'host': '127.0.0.1'}.items(),
#     )

#     # 4. Force Set Controller Type (Bypasses YAML bugs)
#     set_controller_type = ExecuteProcess(
#         cmd=['ros2', 'param', 'set', '/controller_manager', 
#              'joint_group_velocity_controller.type', 
#              'velocity_controllers/JointGroupVelocityController'],
#         output='screen'
#     )

#     # 5. Spawn Velocity Controller
#     spawn_velocity_controller = Node(
#         package="controller_manager",
#         executable="spawner",
#         arguments=[
#             "joint_group_velocity_controller",
#             "--controller-manager", "/controller_manager",
#             "--param-file", velocity_controller_config
#         ],
#         output="screen",
#     )

#     # 6. Switch Controllers
#     switch_controllers = ExecuteProcess(
#         cmd=[
#             'sleep', '8', '&&', 
#             'ros2', 'control', 'switch_controllers', 
#             '--stop', 'dsr_moveit_controller', 
#             '--start', 'joint_group_velocity_controller'
#         ],
#         shell=True,
#         output='screen',
#     )

#     moveit_config = (
#         MoveItConfigsBuilder(robot_name='a0509',
#                              package_name='dsr_moveit_config_a0509').to_moveit_configs()
#     )

#     # 7. MoveIt Servo Node (WITH THE FIX)
#     servo_yaml = os.path.join(
#         get_package_share_directory('geomagic_doosan_teleop'),
#         'config',
#         'doosan_servo_config.yaml'
#     )
#     # servo_yaml = load_yaml("ur10_config", "config/simulated_config.yaml")

#     # robot_description_config = xacro.process_file(
#     #     os.path.join(
#     #         get_package_share_directory("ur10_config"),
#     #          "config", 
#     #          "ur10.urdf.xacro",
#     #     )
#     # )

#     # robot_description = {"robot_description": robot_description_config.toxml()}

#     # robot_description_semantic_config = load_file(
#     #     "ur10_config", "config/ur10.srdf"
#     # )
#     robot_description_semantic = {
#         "robot_description_semantic": robot_description_semantic_content
#     }


#     servo_params = {"moveit_servo": servo_yaml}

#     servo_node = Node(
#         package="moveit_servo",
#         # plugin="moveit_servo::ServoServer",
#         executable="servo_node_main", 
#         name="servo_server",
#         parameters=[
#             servo_params,
#             robot_description_semantic,
#             moveit_config.to_dict(),
#         ],
#         output="screen",
#         # extra_arguments=[{"use_intra_process_comms": True}],
#     )

#     # 8. Bridge Node
#     launch_bridge = IncludeLaunchDescription(
#         PythonLaunchDescriptionSource([teleop_pkg, '/launch/teleop.launch.py'])
#     )

#     return LaunchDescription([
#         launch_doosan,
#         set_controller_type,
#         spawn_velocity_controller,
#         switch_controllers,
#         servo_node,
#         launch_bridge
#     ])


import os
import yaml

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from ament_index_python.packages import get_package_share_directory
# from moveit_configs_utils import MoveItConfigsBuilder


def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    with open(absolute_file_path, "r") as f:
        return yaml.safe_load(f)


def generate_launch_description():

    doosan_bringup_pkg = FindPackageShare('dsr_bringup2')
    
  
    velocity_controller_config = os.path.join(
        get_package_share_directory('geomagic_doosan_teleop'),
        'config',
        'doosan_velocity_controller.yaml'
    )

    srdf_path = os.path.join(
        get_package_share_directory('dsr_moveit_config_a0509'),
        'config', 'dsr.srdf')
    with open(srdf_path, 'r') as f:
        robot_description_semantic_content = f.read()

    urdf_path = os.path.join(
        get_package_share_directory('dsr_description2'),
        'urdf', 'a0509.urdf')
    with open(urdf_path, 'r') as f:
        robot_description_content = f.read()

    # --- Nodes ---

    # 3. Launch Doosan Robot (Virtual)
    launch_doosan = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([doosan_bringup_pkg, '/launch/dsr_bringup2_moveit.launch.py']),
        launch_arguments={'model': 'a0509', 'mode': 'virtual', 'host': '127.0.0.1'}.items(),
    )

    # 4. Force Set Controller Type (Bypasses YAML bugs)
    set_controller_type = ExecuteProcess(
        cmd=['ros2', 'param', 'set', '/controller_manager', 
             'joint_group_velocity_controller.type', 
             'velocity_controllers/JointGroupVelocityController'],
        output='screen'
    )

    # 5. Spawn Velocity Controller
    spawn_velocity_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_group_velocity_controller",
            "--controller-manager", "/controller_manager",
            "--param-file", velocity_controller_config
        ],
        output="screen",
    )

    # 6. Switch Controllers
    switch_controllers = ExecuteProcess(
        cmd=[
            'sleep', '8', '&&', 
            'ros2', 'control', 'switch_controllers', 
            '--stop', 'dsr_moveit_controller', 
            '--start', 'joint_group_velocity_controller'
        ],
        shell=True,
        output='screen',
    )

    # ---------------------------------------------------
    # MoveIt config (Doosan)
    # ---------------------------------------------------
    # moveit_config = (
    #     MoveItConfigsBuilder(robot_name='a0509',
    #                          package_name='dsr_moveit_config_a0509').to_moveit_configs()
    # )

    # ---------------------------------------------------
    # Servo parameters
    # ---------------------------------------------------
    servo_yaml = load_yaml(
        "geomagic_doosan_teleop",
        "config/doosan_servo_config.yaml",
    )
    servo_params = {"moveit_servo": servo_yaml}

    kinematics_yaml = load_yaml(
        "dsr_moveit_config_a0509", 
        "config/kinematics.yaml"
    )

    
    # ---------------------------------------------------
    # Servo node (standalone)
    # ---------------------------------------------------
    servo_node = Node(
        package="moveit_servo",
        executable="servo_node_main",
        output="screen",
        parameters=[
            servo_params,
            {"robot_description": robot_description_content},
            # {"robot_description_semantic": ""},
            {"robot_description_kinematics": kinematics_yaml},
            # moveit_config.robot_description,
            # moveit_config.robot_description_semantic,
            # moveit_config.robot_description_kinematics,
            {'robot_description_semantic': robot_description_semantic_content},
        ],
    )

    # ---------------------------------------------------
    # Component container
    # ---------------------------------------------------
    container = ComposableNodeContainer(
        name="doosan_servo_container",
        namespace="/",
        package="rclcpp_components",
        executable="component_container_mt",
        output="screen",
        composable_node_descriptions=[
            # ComposableNode(
            #     package="robot_state_publisher",
            #     plugin="robot_state_publisher::RobotStatePublisher",
            #     name="robot_state_publisher",
            #     parameters=[moveit_config.robot_description],
            # ),
            ComposableNode(
                package="tf2_ros",
                plugin="tf2_ros::StaticTransformBroadcasterNode",
                name="static_tf",
                parameters=[{
                    "frame_id": "world",
                    "child_frame_id": "base_link",
                }],
            ),
            # ComposableNode(
            #     package="moveit_servo",
            #     plugin="moveit_servo::JoyToServoPub",
            #     name="joy_to_servo",geo   
            # ),
            # ComposableNode(
            #     package="joy",
            #     plugin="joy::Joy",
            #     name="joy_node",
            # ),
        ],
    )

    return LaunchDescription([
        # launch_doosan,
        # set_controller_type,
        # spawn_velocity_controller,
        # switch_controllers,
        servo_node,
        container,
    ])
