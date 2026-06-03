
from moveit_configs_utils import MoveItConfigsBuilder
from ament_index_python.packages import get_package_share_directory
from launch_ros. actions import Node
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
import os
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from pathlib import Path
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    packagepath = get_package_share_directory('panda_moveit_config')
    print(packagepath)

    # 找到robot_description功能包
    robot_description_path = os.path.join(
        get_package_share_directory('robot_description'))
    
    # 找到panda_moveit_config功能包
    arm_robot_sim_path = os.path.join(
        get_package_share_directory('panda_moveit_config'))
    
    arguments = LaunchDescription([
                DeclareLaunchArgument('world', default_value='arm_on_the_table',
                          description='Gz sim World'),
           ]
    )
    

    # Skip online model database (servers are EOL)
    gazebo_model_database = SetEnvironmentVariable(
        name='GAZEBO_MODEL_DATABASE_URI',
        value='')

    # Set gazebo resource path
    gazebo_resource_path = SetEnvironmentVariable(
        name='GAZEBO_MODEL_PATH',
        value=[
            os.path.join(arm_robot_sim_path, 'worlds'), ':' +
            str(Path(robot_description_path).parent.resolve())
            ]
        )
    # Load the robot configuration
    moveit_config =(MoveItConfigsBuilder("panda_arm", package_name="panda_moveit_config")
                .robot_description('config/panda.urdf.xacro')
                .moveit_cpp(arm_robot_sim_path + "/config/controller_setting.yaml") # moveit settings
                .robot_description_semantic('config/panda.srdf').to_moveit_configs()
    )

    #启动Gazebo Classic
    world_dir = os.path.join(arm_robot_sim_path, 'worlds')
    gazebo_node = ExecuteProcess(
        cmd=['gazebo', '--verbose',
             '-s', 'libgazebo_ros_init.so',
             '-s', 'libgazebo_ros_factory.so',
             [world_dir, '/', LaunchConfiguration('world'), '.sdf']],
        output='screen'
    )

    # YOLOv8 OBB inference node
    yolo_publisher_node = Node(
        name="yolov8_obb_publisher",
        package="yolov8_obb",
        executable="yolov8_obb_publisher.py",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    # 2D detections → 3D world coordinates
    detection_to_3d_node = Node(
        name="detection_to_3d",
        package="yolov8_obb",
        executable="detection_to_3d.py",
        output="screen",
        parameters=[
            {"use_sim_time": True},
            {"table_height": 1.05},
        ],
    )

    moveit_py_node = Node(
        name="moveit_py",
        package="panda_moveit_config",
        executable="arm_control_from_UI.py",
        output="both",
        parameters=[moveit_config.to_dict(),
                    {"use_sim_time": True},
                    ],
    )

    #将机械臂添加到Gazebo Classic
    robot_to_gazebo_node = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        output='screen',
        arguments=['-entity', 'panda_arm',
                   '-topic', 'robot_description',
                   '-x', '0.0',
                   '-y', '0.0',
                   '-z', '0.0',
                   '-R', '0.0',
                   '-P', '0.0',
                   '-Y', '0.0'],
    )

    #发布机械臂状态
    robot_desc_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="both",
        parameters=[moveit_config.robot_description,
                    {'use_sim_time': True},  # 必须使用仿真时间
                    { "publish_frequency":30.0,},
                    ],
    )

    # Launch RViz
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        output="log",
        arguments=["-d", packagepath + '/config/moveit.rviz'],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
            {'use_sim_time': True},
        ],
    )

    #启动关节状态发布器，arm组控制器，夹抓控制器
    load_controllers = []
    for controller in [
        "joint_state_broadcaster",
        "panda_arm_controller",
        "panda_hand_controller",
    ]:
        load_controllers += [
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[controller],
                output="screen",
                parameters=[{'use_sim_time': True}],
            )
        ]

    #启动move_ group node/action server
    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[moveit_config.to_dict(),
                    {'use_sim_time': True}],
    )

    # world→panda_link0 transform is provided by the URDF fixed joint (connect_root_and_world)

    return LaunchDescription([
        gazebo_model_database,
        gazebo_resource_path,
        arguments,
        gazebo_node,
        robot_to_gazebo_node,
        robot_desc_node,
        rviz_node,
        move_group_node,
        moveit_py_node,
        yolo_publisher_node,
        detection_to_3d_node,
        ] + load_controllers
    )







