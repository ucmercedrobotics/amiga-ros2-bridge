import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


def _include(package, launch_file, **launch_args):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory(package), "launch", launch_file)
        ),
        launch_arguments={k: v for k, v in launch_args.items()}.items(),
    )


def qualify_ros(ns, topic):
    """Absolute topic name, namespaced under `ns` (ns="" leaves it unchanged)."""
    topic = topic.lstrip("/")
    return f"/{ns}/{topic}" if ns else f"/{topic}"


# tf2_ros hardcodes /tf, /tf_static as absolute regardless of node namespace
# — every node here that might touch TF gets this remap, same as everywhere
# else in this repo's sim launch files.
def tf_remaps(ns):
    return [
        ("/tf", qualify_ros(ns, "tf")),
        ("/tf_static", qualify_ros(ns, "tf_static")),
    ]


def launch_setup(context, *args, **kwargs):
    world = LaunchConfiguration("world")
    headless = LaunchConfiguration("headless")
    robot_count = int(LaunchConfiguration("robot_count").perform(context))
    name_prefix = LaunchConfiguration("robot_name_prefix").perform(context)
    use_lidar = LaunchConfiguration("use_lidar")
    use_gps = LaunchConfiguration("use_gps")
    launch_rviz = LaunchConfiguration("launch_rviz")
    yaw_offset = LaunchConfiguration("yaw_offset")
    mission_port_base = int(LaunchConfiguration("mission_port_base").perform(context))

    launch_nav = LaunchConfiguration("launch_nav").perform(context).lower() == "true"
    launch_arm = LaunchConfiguration("launch_arm").perform(context).lower() == "true"
    launch_helpers = (
        LaunchConfiguration("launch_helpers").perform(context).lower() == "true"
    )
    launch_bt = LaunchConfiguration("launch_bt").perform(context).lower() == "true"
    # 0 (default) means nobody: an ordinary sim run has no broken arm. Set it
    # to a robot index to give exactly that robot a camera fault, which is the
    # kind of failure a peer can take over -- unlike a missing tree, which no
    # robot could reach and which triage therefore drops instead of auctioning.
    broken_sampler_robot = int(
        LaunchConfiguration("broken_sampler_robot").perform(context)
    )
    # 0 (default) means an empty orchard. A tree index puts a standing person
    # on that tree's row waypoint -- the pose Nav2 aims at before handing over
    # to the lidar approach, and the only spot in the aisle where one body is
    # enough to abort a goal rather than be driven around.
    spawn_person = int(LaunchConfiguration("spawn_person").perform(context))
    spawn_truck = int(LaunchConfiguration("spawn_truck").perform(context))
    remove_tree = int(LaunchConfiguration("remove_tree").perform(context))
    planner_host = LaunchConfiguration("planner_host").perform(context)
    broken_sampler_mode = LaunchConfiguration("broken_sampler_mode").perform(context)
    # 0 (default): this robot's coordinator/LoRa identity is its position in
    # THIS launch's own loop (1..robot_count), exactly as before. Non-zero
    # overrides it -- the one thing a single-robot launch (robot_count:=1)
    # cannot express on its own, since its loop index is always 1 regardless
    # of which robot it actually is. Needed when each robot in the fleet is
    # its own Gazebo instance on its own machine, talking over real LoRa
    # hardware: every machine runs robot_count:=1, so without this override
    # they would all claim node_id 1 -- and two robots sharing a node_id have
    # each other's real transmissions silently discarded as self-echoes by
    # the reliability layer (see reliability/session.py's rx_self handling),
    # which looks exactly like the radios not working when they actually are.
    node_id_override = int(LaunchConfiguration("node_id").perform(context))

    actions = [
        # Force sim clock on every node started below (includes too).
        SetParameter(name="use_sim_time", value=True),
        # ── Hardware layer replacement for all robot_count robots — see
        # gazebo.launch.py.
        _include(
            "amiga_ros2_gazebo",
            "gazebo.launch.py",
            world=world,
            headless=headless,
            robot_count=str(robot_count),
            robot_name_prefix=name_prefix,
        ),
        _include(
            "amiga_ros2_gazebo",
            "sim_hardware_shims.launch.py",
            robot_count=str(robot_count),
            robot_name_prefix=name_prefix,
        ),
    ]

    for i in range(1, robot_count + 1):
        # This robot's identity for anything that must agree with its peers
        # (LoRa node_id, which robot broken_sampler_robot names) rather than
        # with this launch's own internal loop -- see node_id_override above.
        robot_id = node_id_override if node_id_override else i
        # robot1 is unnamespaced only when it's the sole robot — see module
        # docstring. Namespace only, not spawn name (that's gazebo.launch.py's
        # own robot1_name arg, not threaded through here, same as before this
        # file generalized to N robots). Deliberately keyed on i, not
        # robot_id: this is purely a local ROS-graph concern, and a
        # node_id_override run is still, locally, the sole robot in its own
        # Gazebo instance.
        ns = "" if (i == 1 and robot_count == 1) else f"{name_prefix}{i}"
        # Matches the frame_prefix given to robot_state_publisher in
        # urdf.launch.py — needed anywhere a node's frame-name parameter
        # would otherwise default to a bare "base_link"/"lidar_link" that no
        # longer exists once this robot's own TF is prefixed.
        frame_prefix = f"{ns}/" if ns else ""

        # ── Base description/TF (identical-to-hardware stack) ─────────────
        # publish_joints:=false because the joint_state_broadcaster is the
        # source, filtered to base joints.
        actions += [
            Node(
                package="amiga_ros2_gazebo",
                executable="sim_joint_state_filter.py",
                name="amiga_base_joint_state_filter",
                namespace=ns,
                output="screen",
                parameters=[
                    {
                        "use_sim_time": True,
                        "input_topic": qualify_ros(ns, "joint_states"),
                        "mode": "amiga",
                    }
                ],
                # /amiga/joint_states is hardcoded absolute in
                # sim_joint_state_filter.py's own output (not a param);
                # no-op remap when ns="" (qualify_ros returns the same string).
                remappings=[
                    ("/amiga/joint_states", qualify_ros(ns, "amiga/joint_states")),
                ],
            ),
            _include(
                "amiga_ros2_description",
                "urdf.launch.py",
                publish_joints="false",
                namespace=ns,
                joint_states_topic=qualify_ros(ns, "amiga/joint_states"),
                use_lidar=use_lidar,
                gps_link_name="gps_antenna",
                use_vectornav="false",
            ),
        ]

        # ── Localization + Nav2 ────────────────────────────────────────────
        if launch_nav:
            actions.append(
                _include(
                    "amiga_localization",
                    "bringup.launch.py",
                    use_vectornav="false",
                    use_gps=use_gps,
                    gps_topic=qualify_ros(ns, "gps/pvt"),
                    # Explicit, not omitted: LaunchConfiguration("namespace")
                    # is global across the whole launch tree, not scoped per
                    # include — an omitted arg picks up whatever an earlier
                    # include last set it to, rather than this file's own
                    # default. Always pass it explicitly at every call site
                    # that reaches a file declaring a "namespace" arg.
                    namespace=ns,
                )
            )
            actions.append(
                _include(
                    "amiga_navigation",
                    "navigation.launch.py",
                    use_sim_time="True",
                    namespace=ns,
                    # The Gazebo model is slightly larger than the real Amiga,
                    # so the real robot's footprint/collision polygons are too
                    # tight here and Nav2 racks up phantom-looking collisions
                    # that don't happen on hardware. This sim-only copy (see
                    # amiga_navigation/config/nav2_params_sim.yaml) enlarges
                    # just those bounding boxes; the real bringup path
                    # (amiga_navigation/navigation.launch.py's own default)
                    # is untouched.
                    params_file=os.path.join(
                        get_package_share_directory("amiga_navigation"),
                        "config",
                        "nav2_params_sim.yaml",
                    ),
                )
            )

        if launch_arm:
            actions.append(
                _include(
                    "amiga_ros2_gazebo",
                    "sim_arm.launch.py",
                    launch_rviz=launch_rviz,
                    robot_name=ns,
                    # Empty for every robot except broken_sampler_robot, so at
                    # most one robot's arm is faulty and the rest of the fleet
                    # can still take the work it sheds. robot_id, not i: which
                    # robot this names is a fleet-wide fact, not a position in
                    # this launch's own loop -- see node_id_override above.
                    sampler_fail_goals=(
                        "[0]" if robot_id == broken_sampler_robot else "[]"
                    ),
                    sampler_failure_mode=broken_sampler_mode,
                )
            )

        # ── Helper nodes mirroring the production tmux session ────────────
        if launch_helpers:
            actions += [
                Node(
                    package="amiga_navigation",
                    executable="waypoint_follower.py",
                    name="amiga_waypoint_follower",
                    namespace=ns,
                    output="screen",
                    parameters=[
                        {
                            "yaw_offset": yaw_offset,
                            "orchard_tree_service": qualify_ros(
                                ns, "orchard/get_tree_info"
                            ),
                        }
                    ],
                    # /gps/filtered, /odometry/filtered/local: hardcoded
                    # absolute subscriptions, no param. /navigate_via_lidar:
                    # hardcoded absolute ActionClient (not a param, unlike
                    # its own action servers) — without this remap it would
                    # always dial the unnamespaced top-level action instead
                    # of this robot's own lidar_object_navigator below.
                    remappings=tf_remaps(ns)
                    + [
                        ("/gps/filtered", qualify_ros(ns, "gps/filtered")),
                        (
                            "/odometry/filtered/local",
                            qualify_ros(ns, "odometry/filtered/local"),
                        ),
                        ("/navigate_via_lidar", qualify_ros(ns, "navigate_via_lidar")),
                    ],
                ),
                Node(
                    package="amiga_navigation",
                    executable="linear_velo",
                    name="linear_velo",
                    namespace=ns,
                    output="screen",
                    parameters=[
                        {
                            "min_linear_velocity": 0.3,
                            "max_linear_velocity": 1.0,
                            "yaw_slowdown": 0.8,
                            "max_angular_velocity": 0.7,
                            "yaw_offset": yaw_offset,
                            "odom_topic": qualify_ros(ns, "odometry/filtered/local"),
                        }
                    ],
                    # /cmd_vel: hardcoded absolute publisher, no param.
                    remappings=tf_remaps(ns)
                    + [("/cmd_vel", qualify_ros(ns, "cmd_vel"))],
                ),
                Node(
                    package="amiga_navigation",
                    executable="lidar_object_navigator",
                    name="lidar_object_navigator",
                    namespace=ns,
                    output="screen",
                    parameters=[
                        {
                            "safety_distance": 2.5,
                            "lidar_topic": qualify_ros(ns, "ouster/points"),
                            "azimuth_tolerance": 0.4,
                            "min_object_height": 0.1,
                            "max_object_height": 1.5,
                            "min_object_distance": 1.0,
                            "max_object_distance": 5.0,
                            # base_frame/lidar_link default to bare
                            # "base_link"/"lidar_link" in the node itself,
                            # which stopped existing on this robot's own
                            # /<ns>/tf the moment robot_state_publisher got a
                            # frame_prefix (see urdf.launch.py) — every TF
                            # lookup here would fail without this.
                            "base_frame": f"{frame_prefix}base_link",
                            "lidar_link": f"{frame_prefix}lidar_link",
                        }
                    ],
                    remappings=tf_remaps(ns),
                ),
            ]

        # ── Mission/behavior-tree layer ────────────────────────────────────
        if launch_bt:
            actions.append(
                _include(
                    "amiga_ros2_behavior_tree",
                    "bt.launch.py",
                    namespace=ns,
                    port=str(mission_port_base + i - 1),
                    planner_host=planner_host,
                )
            )

    if spawn_person:
        actions.append(
            ExecuteProcess(
                cmd=[
                    os.path.join(
                        get_package_prefix("amiga_ros2_gazebo"),
                        "lib",
                        "amiga_ros2_gazebo",
                        "spawn_person.py",
                    ),
                    "--tree",
                    str(spawn_person),
                ],
                output="screen",
            )
        )

    if spawn_truck:
        actions.append(
            ExecuteProcess(
                cmd=[
                    os.path.join(
                        get_package_prefix("amiga_ros2_gazebo"),
                        "lib",
                        "amiga_ros2_gazebo",
                        "spawn_truck.py",
                    ),
                    "--tree",
                    str(spawn_truck),
                    "--entrance",
                    "--span",
                ],
                output="screen",
            )
        )

    if remove_tree:
        actions.append(
            ExecuteProcess(
                cmd=[
                    os.path.join(
                        get_package_prefix("amiga_ros2_gazebo"),
                        "lib",
                        "amiga_ros2_gazebo",
                        "remove_tree.py",
                    ),
                    "--tree",
                    str(remove_tree),
                ],
                output="screen",
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "world",
                default_value=os.path.join(
                    get_package_share_directory("amiga_ros2_gazebo"),
                    "worlds",
                    "orchard_nbv.sdf",
                ),
            ),
            DeclareLaunchArgument("headless", default_value="false"),
            DeclareLaunchArgument(
                "robot_count",
                default_value="1",
                description="How many identical robots to bring up (see "
                "module docstring). make sim-dual sets this to 2, "
                "make sim-multi to $(ROBOT_COUNT).",
            ),
            DeclareLaunchArgument(
                "robot_name_prefix",
                default_value="amiga",
                description="Name/namespace prefix for robots 2..N, and for "
                "robot1 too once robot_count>1",
            ),
            DeclareLaunchArgument("use_lidar", default_value="true"),
            DeclareLaunchArgument("use_gps", default_value="true"),
            DeclareLaunchArgument("launch_nav", default_value="true"),
            DeclareLaunchArgument("launch_arm", default_value="true"),
            DeclareLaunchArgument("launch_rviz", default_value="false"),
            DeclareLaunchArgument(
                "launch_helpers",
                default_value="true",
                description="Start waypoint_follower + linear_velo (as in tmux bringup)",
            ),
            DeclareLaunchArgument("launch_bt", default_value="true"),
            DeclareLaunchArgument(
                "planner_host",
                default_value="",
                description="Fleet planner to register and heartbeat with. "
                "Empty (the default here) disables discovery, because a sim is "
                "driven by netcat straight into each robot's mission port and "
                "has no planner to answer -- bt.launch.py's own default points "
                "at the real fleet host, which on a dev box just refuses every "
                "5s per robot. Set it to that host to opt back in.",
            ),
            DeclareLaunchArgument(
                "broken_sampler_robot",
                default_value="0",
                description="Give this robot (1-based) a failing leaf sampler; "
                "0, the default, breaks nobody. The orchard stays intact for "
                "everyone, so the tree it cannot sample is one its peers can "
                "still reach -- which is what makes the shed task worth "
                "auctioning rather than dropping.",
            ),
            DeclareLaunchArgument(
                "broken_sampler_mode",
                default_value="no_point_cloud",
                description="How that robot's sampler fails, and each mode has "
                "a different right answer. no_point_cloud is a fault in that "
                "robot, so a peer with a working camera should take the work; "
                "no_leaves is permanent for everyone, so it should be dropped; "
                "no_masks is neither -- the sensor works and the branch is not "
                "bare, the detector was simply defeated by the conditions, so "
                "a different position or moment is what fixes it. That third "
                "one needs the camera to show the conditions: pair it with "
                "vlm_static_image, because Gazebo will not render a sun-blinded "
                "frame.",
            ),
            DeclareLaunchArgument(
                "spawn_truck",
                default_value="0",
                description="Tree index whose lane to park a pickup across, or "
                "0 for none. Placed at the mouth of that lane, so the row "
                "cannot be entered at all -- unlike the person, who blocks one "
                "goal pose and leaves the lane open either side. A different "
                "fault to reason about, which is the reason for having both.",
            ),
            DeclareLaunchArgument(
                "spawn_person",
                default_value="0",
                description="Tree index to put a standing person in front of, "
                "or 0 for none. The person lands on that tree's row waypoint, "
                "which makes MoveToTreeID abort for real instead of routing "
                "around -- the fault the triage agent and the VLM read.",
            ),
            DeclareLaunchArgument(
                "remove_tree",
                default_value="0",
                description="Tree index to delete from the running world, or "
                "0 for none. GetTreeInfo keeps answering for it -- this only "
                "removes the Gazebo model, not the orchard map entry -- so a "
                "robot sent there finds a real, physical absence at a "
                "position its own map still calls a tree: a stale map, not a "
                "scripted fault.",
            ),
            DeclareLaunchArgument(
                "node_id",
                default_value="0",
                description="0 (default): this launch's robots get node_id "
                "1..robot_count, their position in its own loop. Non-zero "
                "overrides it for a robot_count:=1 launch -- one physical "
                "robot per machine, each its own Gazebo instance and real "
                "LoRa radio, needs a node_id that means the same robot on "
                "every machine, which its always-1 loop position cannot "
                "express on its own.",
            ),
            DeclareLaunchArgument(
                "mission_port_base",
                default_value="12346",
                description="TCP mission port for robot1; robot i gets "
                "mission_port_base + (i-1) (see module docstring).",
            ),
            DeclareLaunchArgument(
                "yaw_offset",
                default_value="0.0",
                description="Heading offset for waypoint helpers; sim GPS/IMU "
                "are ENU-consistent so 0.0 (production uses 1.57 for the real "
                "compass mounting)",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
