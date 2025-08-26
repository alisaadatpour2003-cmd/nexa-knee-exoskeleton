from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    ld = LaunchDescription()

    t_motor = Node(
        package = "my_cpp_py_pkg",
        executable = "motor_executable"
    )

    sensors_data_read = Node(
        package = "my_cpp_py_pkg",
        executable = "canread_executable"
    )

    # sensors_data_read = Node(
    #     package = "my_cpp_py_pkg",
    #     executable = "sensors_read_simulator.py"
    # )

    control = Node(
        package = "my_cpp_py_pkg",
        executable = "Control_node_web.py"
    )
    # data_gather = Node(
    #     package = "nexa_i_py_pkg",
    #     executable = "data_gather"
    # )
    # superviser = Node(
    #     package = "nexa_i_py_pkg",
    #     executable = "superviser"
    # )
    state_detection = Node(
        package = "my_cpp_py_pkg",
        executable = "LMR_node_flag.py"
    )
    # task = Node(
    #     package = "nexa_i_py_pkg",
    #     executable = "task"
    # )
    # data_gather_node  = Node(
    #     package = "my_cpp_py_pkg",
    #     executable = "DataGather_node.py"
    # )

    # ld.add_action(web_socket_node)
    ld.add_action(t_motor)
    ld.add_action(sensors_data_read)
    ld.add_action(control)
    # ld.add_action(data_gather)
    # ld.add_action(superviser)
    ld.add_action(state_detection)
    # ld.add_action(task)
    # ld.add_action(state_detection)

    # ld.add_action(data_gather_node)

    return ld
