"""Environment and ownership checks, independent of ROS launch files."""
from urllib.parse import urlsplit

from precision_vision.model import number


def check_reference_limits(controller):
    # Match uav_ctrl's lower bounds. Its stream watchdog also caps pose_timeout at .30 s.
    for key in ("pose_timeout", "max_carrot_dist"):
        number(controller.get(key), key, .10)
    touchdown_speeds(controller)


def touchdown_speeds(controller):
    """Match the controller defaults and vertical velocity limit on existing vehicles."""
    touchdown = number(controller.get("touchdown_speed_mps", .14), "touchdown_speed_mps", .05, .30)
    contact = number(controller.get("touchdown_contact_mps", .30), "touchdown_contact_mps", touchdown, .40)
    cap = max(.05, number(controller.get("max_vel_cmd_z", .40), "max_vel_cmd_z"))
    return min(touchdown, cap), min(contact, cap)


def check_reference_input(subscribers, namespace="/"):
    node = namespace + "uav_ctrl_node"
    for key in ("cmd_pose_ref", "cmd_touchdown"):
        topic = namespace + "uav_ctrl/" + key
        listeners = subscribers.get(topic, [])
        if node not in listeners or any(n != node and n.endswith("/uav_ctrl_node") for n in listeners):
            raise ValueError("Expected local uav_ctrl on %s. 请更新并重新编译 uav_base_ws" % topic)
        if namespace != "/" and subscribers.get("/uav_ctrl/"+key):
            raise ValueError("Unscoped controller subscriber on " + key)


def verify_graph(environment, uri, use_sim_time, controller, publishers, own_name, use_servo,
                 camera_topics=None):
    sim = environment == "sim"
    addr = urlsplit(uri)
    if (environment not in ("sim", "physical") or (addr.port == 11321) != sim or
            (sim and addr.hostname not in ("127.0.0.1", "localhost")) or
            use_sim_time is not sim or controller.get("if_physical") is not (not sim)):
        raise ValueError("ROS master, clock and controller must match the selected environment")
    if not sim and (controller.get("sim_auto_start", False) is not False or
                    controller.get("use_ext_odom") is not True):
        raise ValueError("Expected physical, manual-start uav_ctrl with odometry monitoring")
    if not 0.3 <= controller["goal_heartbeat_timeout"] <= 2.0:
        raise ValueError("Expected 0.3..2 s goal heartbeat timeout")
    check_reference_limits(controller)
    if publishers.get("/uav_ctrl/cmd_vel"):
        raise ValueError("Unexpected velocity publisher")
    topics = ["/uav_ctrl/cmd_pose", "/uav_ctrl/cmd_pose_ref", "/uav_ctrl/cmd_touchdown", "/uav_ctrl/goal_heartbeat",
              "/precision/enable_vision"]
    if use_servo:
        topics.append("/uav_servo/command")
    for topic in topics:
        others = set(publishers.get(topic, [])) - {own_name}
        if others:
            raise ValueError("Competing publisher on %s: %s" % (topic, sorted(others)))
    for topic in ("/mavros/setpoint_raw/local", "/mavros/setpoint_position/local",
                  "/mavros/setpoint_velocity/cmd_vel", "/mavros/setpoint_velocity/cmd_vel_unstamped"):
        if set(publishers.get(topic, [])) - {"/uav_ctrl_node"}:
            raise ValueError("Second flight control source on " + topic)
    if camera_topics is None:
        camera = "/iris/camera/rgb" if sim else "/usb_cam"
        camera_topics = (camera+"/image_raw", camera+"/camera_info")
    peripherals = {topic: "/gazebo" for topic in camera_topics}
    if use_servo:
        peripherals["/uav_servo/ack"] = "/precision_sim_io"
    for topic, simulation_node in peripherals.items():
        nodes = publishers.get(topic, [])
        if (len(nodes) != 1 or (sim and nodes[0] != simulation_node)
                or (not sim and nodes[0] in ("/gazebo", "/precision_sim_io"))):
            raise ValueError("Missing, ambiguous or wrong-platform peripheral: " + topic)
    if camera_topics and publishers.get("/precision/target", []) != ["/precision_vision"]:
        raise ValueError("Expected one precision_vision instance")
