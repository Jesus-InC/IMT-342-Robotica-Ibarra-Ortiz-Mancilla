
from pathlib import Path
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    carpeta = Path(__file__).resolve().parent
    descripcion = (carpeta / "irb120_sim.urdf").read_text()
    namespace = "prueba_control"
    return LaunchDescription([
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            namespace=namespace,
            parameters=[{"robot_description": descripcion}],
            remappings=[
                ("/tf", "/prueba_control/tf"),
                ("/tf_static", "/prueba_control/tf_static"),
            ],
        ),
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            namespace=namespace,
            parameters=[str(carpeta / "controllers.yaml")],
            remappings=[("robot_description", "/prueba_control/robot_description")],
            output="screen",
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "joint_state_broadcaster", "irb120_arm_controller",
                "-c", "/prueba_control/controller_manager",
            ],
            output="screen",
        ),
    ])
