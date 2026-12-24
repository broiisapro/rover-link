"""Nav2 and the mode manager, on the rover, next to its own nodes.

Needs the image with Nav2 (`make image-nav`); docker/compose.nav.yaml starts it
there. Nav2's velocity goes to /cmd_vel_nav, which the simulator obeys only
while the mode manager says that the rover is driving itself back.
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from rover_link_bringup.nodes import describe
from rover_link_common.paths import config_dir

#: Package and node name, which is also the name of the executable.
NAV2 = {
    "nav2_controller": "controller_server",
    "nav2_planner": "planner_server",
    "nav2_behaviors": "behavior_server",
    "nav2_bt_navigator": "bt_navigator",
}
NODES = ({"package": "rover_autonomy", "executable": "mode_manager_node"},)


def generate_launch_description() -> LaunchDescription:
    settings = str(config_dir() / "nav2" / "nav2.yaml")
    nav2 = [
        Node(
            package=package,
            executable=name,
            name=name,
            output="screen",
            parameters=[settings],
            remappings=[("cmd_vel", "/cmd_vel_nav")],
        )
        for package, name in NAV2.items()
    ]
    lifecycle = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager",
        output="screen",
        parameters=[{"autostart": True, "node_names": list(NAV2.values())}],
    )
    return LaunchDescription([*nav2, lifecycle, *describe(NODES).entities])
