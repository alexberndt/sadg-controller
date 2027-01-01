"""Late controller start, for large fleets on few CPUs: upstream agent and controller nodes, without the drawing node.

Differences from scenario.launch.xml: agents publish at 5 Hz instead of 25 Hz (their own time_step parameter; the
step length scales with it, so the speed is the same) and the controller starts 40 s after the agents, so that
starting 40 processes does not compete with it. Lost start poses
are sent again by start_poses.py (used by ros_monitor.py). With 25 Hz on 2 CPUs the controller could not process the poses.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def nodes(context):
    count = int(context.launch_configurations["agent_count"])
    agents = [Node(package="sadg_controller", executable="agent", name=f"agent{n}", output="screen",
                   parameters=[{"agent_ns": f"agent{n}", "time_step": float(context.launch_configurations["agent_step"])}]) for n in range(count)]
    path = [FindPackageShare("sadg_controller"), "/data/roadmaps/", LaunchConfiguration("roadmap"), "/"]
    controller = Node(package="sadg_controller", executable="controller", name="controller", output="screen",
                      parameters=[{"agent_count": count, "roadmap_path": path, "ecbs_sub_factor": 1.8}])
    return agents + [TimerAction(period=float(context.launch_configurations["controller_delay"]), actions=[controller])]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument("agent_count", default_value="40"),
                              DeclareLaunchArgument("roadmap", default_value="half_maze"),
                              DeclareLaunchArgument("agent_step", default_value="0.2"),
                              DeclareLaunchArgument("controller_delay", default_value="40.0"),
                              OpaqueFunction(function=nodes)])
