"""Sobe o ROS-TCP-Endpoint (branch main-ros2, v0.7.0) para a Unity.

Uso:
  ros2 launch go2_bridge endpoint.launch.py                 # 127.0.0.1:10000
  ros2 launch go2_bridge endpoint.launch.py ros_ip:=0.0.0.0 ros_tcp_port:=10000

Parametros do nó (ver ros_tcp_endpoint/server.py): ROS_IP (string) e ROS_TCP_PORT (int).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    ros_ip = LaunchConfiguration("ros_ip")
    ros_tcp_port = LaunchConfiguration("ros_tcp_port")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "ros_ip",
                default_value="127.0.0.1",
                description="IP em que o endpoint escuta (127.0.0.1 = só a máquina local).",
            ),
            DeclareLaunchArgument(
                "ros_tcp_port",
                default_value="10000",
                description="Porta TCP usada pelo ROS-TCP-Connector da Unity.",
            ),
            Node(
                package="ros_tcp_endpoint",
                executable="default_server_endpoint",
                name="UnityEndpoint",
                emulate_tty=True,
                output="screen",
                parameters=[
                    {
                        "ROS_IP": ParameterValue(ros_ip, value_type=str),
                        "ROS_TCP_PORT": ParameterValue(ros_tcp_port, value_type=int),
                    }
                ],
            ),
        ]
    )
