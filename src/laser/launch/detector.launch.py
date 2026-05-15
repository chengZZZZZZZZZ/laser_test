from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # 获取包路径
    laser_pkg_path = get_package_share_directory('laser')
    hik_camera_pkg_path = get_package_share_directory('hik_camera')
    
    # 声明参数
    config_path_arg = DeclareLaunchArgument(
        'config_path',
        default_value=os.path.join(laser_pkg_path, 'config', 'detector_params.yaml'),
        description='Path to detector config file'
    )
    
    publish_debug_arg = DeclareLaunchArgument(
        'publish_debug_image',
        default_value='true',
        description='Publish debug image'
    )
    
    # 启动hik_camera节点
    hik_camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                hik_camera_pkg_path,
                'launch',
                'hik_camera.launch.py'
            ])
        ]),
        # 可以在这里覆盖hik_camera的参数
        # launch_arguments={
        #     'camera_name': 'my_camera',
        # }.items()
    )
    
    # 启动检测节点
    detector_node = Node(
        package='laser',
        executable='detector_node',  # 确保可执行文件名称正确
        name='module_detector',
        output='screen',
        parameters=[
            {
                'config_path': LaunchConfiguration('config_path'),
                'publish_debug_image': LaunchConfiguration('publish_debug_image')
            }
        ],
        # 将检测节点订阅的话题重映射到hik相机发布的话题
        remappings=[
            ('/camera/image_raw', '/image_raw'),
        ],
        arguments=['--ros-args', '--log-level', 'info']
    )
    
    return LaunchDescription([
        config_path_arg,
        publish_debug_arg,
        hik_camera_launch,  # 包含hik相机启动
        detector_node,      # 启动检测节点
    ])