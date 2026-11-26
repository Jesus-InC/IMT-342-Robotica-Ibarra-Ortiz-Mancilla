from pathlib import Path
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    carpeta = Path(__file__).resolve().parent
    descripcion = (carpeta / "irb120_real.urdf").read_text()

    return LaunchDescription([
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            namespace="egm_real",
            parameters=[{"robot_description": descripcion}],
            remappings=[
                ("/tf", "/egm_real/tf"),
                ("/tf_static", "/egm_real/tf_static"),
            ],
            output="screen",
        ),
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            namespace="egm_real",
            parameters=[
                str(carpeta / "lectura.yaml"),
                str(carpeta / "trayectoria.yaml"),
                {
                    "update_rate": 250,
                    "hardware_components_initial_state.unconfigured": [
                        "IRB120Real"
                    ],
                    "joint_state_broadcaster.type":
                        "joint_state_broadcaster/JointStateBroadcaster",
                    "irb120_arm_controller.type":
                        "joint_trajectory_controller/JointTrajectoryController",
                },
            ],
            remappings=[
                ("robot_description", "/egm_real/robot_description"),
            ],
            output="screen",
        ),
    ])
