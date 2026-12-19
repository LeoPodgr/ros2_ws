import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    pkg = Path(get_package_share_directory('basic_robot'))
    env = dict(os.environ)
    env['GZ_SIM_RESOURCE_PATH'] = os.pathsep.join(filter(None, [
        str(pkg / 'models'), str(pkg.parent), env.get('GZ_SIM_RESOURCE_PATH')]))
    desc = (pkg / 'models/heavy/display.urdf').read_text()
    clock = {'use_sim_time': True}
    topics = ['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
              '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model']
    topics.extend('/arm/j%d/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double' % i
                  for i in range(1, 7))
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        ExecuteProcess(cmd=['gz', 'sim', '-r', '-v', '3', str(pkg / 'worlds/heavy.sdf')],
                       env=env, output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=topics, output='screen'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[clock, {'robot_description': desc}], output='screen'),
        Node(package='rviz2', executable='rviz2', parameters=[clock],
             arguments=['-d', str(pkg / 'rviz/wildthumper_config.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz')), output='screen')
    ])
