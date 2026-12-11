"""Tracción (Curtis 1234) standalone: controller_manager propio en /traction.

El controlador se carga INACTIVO: al activarlo envía un reset al Curtis y
bloquea 5 s. Activar con:
  ros2 control switch_controllers -c /traction/controller_manager \
      --activate traction_driver_controller
Consigna (m/s, hay que refrescarla; sin mensajes en 0,5 s → 0):
  ros2 topic pub -r 10 /traction/traction_driver_controller/reference \
      std_msgs/msg/Float64 "{data: 0.2}"
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

_PKG = "caddy_ai2_ros2_control_system_traction_driver"


def generate_launch_description():
    share = get_package_share_directory(_PKG)
    with open(os.path.join(share, "description", "traction_cm.urdf")) as f:
        robot_description = f.read()
    config = os.path.join(share, "bringup", "config", "traction.yaml")

    activate = LaunchConfiguration("activate")

    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        namespace="traction",
        parameters=[{"robot_description": robot_description}, config],
        output="both",
    )
    # En Jazzy el controller_manager lee la descripción del topic
    # ~/robot_description (latched), no del parámetro: hace falta un
    # robot_state_publisher en el mismo namespace que la publique.
    robot_state_pub = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        namespace="traction",
        parameters=[{"robot_description": robot_description}],
        output="both",
    )
    spawner_inactive = Node(
        package="controller_manager",
        executable="spawner",
        namespace="traction",
        arguments=["traction_driver_controller", "--inactive"],
        condition=UnlessCondition(activate),
    )
    spawner_active = Node(
        package="controller_manager",
        executable="spawner",
        namespace="traction",
        arguments=["traction_driver_controller"],
        condition=IfCondition(activate),
    )
    return LaunchDescription([
        DeclareLaunchArgument("activate", default_value="false",
                              description="Activar el controlador al arrancar"),
        control_node,
        robot_state_pub,
        spawner_inactive,
        spawner_active,
    ])
