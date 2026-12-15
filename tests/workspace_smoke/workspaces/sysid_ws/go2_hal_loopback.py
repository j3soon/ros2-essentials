#!/usr/bin/env python3
"""Check the Go2 HAL with synthetic Unitree messages in a network-isolated container."""

import signal
import socket
import subprocess
import time

import rclpy
from dls2_interface.msg import BlindState, ControlSignal
from unitree_api.msg import Request, Response
from unitree_go.msg import LowCmd, LowState


HAL = "/home/user/sysid-hal/install/go2_hal/bin/go2_hal"


def main():
    if {name for _, name in socket.if_nameindex()} != {"lo"}:
        raise RuntimeError("Run the HAL loopback check with Docker networking disabled.")

    rclpy.init()
    node = rclpy.create_node("sysid_go2_loopback")
    release_pub = node.create_publisher(Response, "/api/motion_switcher/response", 10)
    state_pub = node.create_publisher(LowState, "/lowstate", 10)
    control_pub = node.create_publisher(ControlSignal, "/control_signal_legged", 10)
    releases = []
    states = []
    commands = []

    def acknowledge_release(request):
        release = Response()
        release.header.identity = request.header.identity
        release.data = "{}"
        releases.append(request.header.identity.api_id)
        release_pub.publish(release)

    node.create_subscription(Request, "/api/motion_switcher/request", acknowledge_release, 10)
    node.create_subscription(BlindState, "/blind_state_legged", states.append, 10)
    node.create_subscription(LowCmd, "/lowcmd", commands.append, 10)

    state = LowState()
    for i in range(12):
        state.motor_state[i].q = float(i)
    control = ControlSignal(
        control_mode=1,
        joints_position=[float(i + 12) for i in range(12)],
        joints_velocity=[0.0] * 12,
        joints_torques=[0.0] * 12,
        kp=[25.0] * 12,
        kd=[1.5] * 12,
    )

    with subprocess.Popen([HAL]) as hal:
        def wait_until(predicate, *, send_control=False, timeout=5):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline and hal.poll() is None:
                state_pub.publish(state)
                if send_control:
                    control_pub.publish(control)
                rclpy.spin_once(node, timeout_sec=0.02)
                if predicate():
                    return
            raise RuntimeError("Expected Go2 HAL output did not arrive before the timeout.")

        try:
            wait_until(lambda: states and commands, timeout=25)
            assert releases and all(api_id == 1003 for api_id in releases)
            assert states[-1].header.timestamp > 0
            assert list(states[-1].joints_position) == [3, 4, 5, 0, 1, 2, 9, 10, 11, 6, 7, 8]
            assert commands[-1].motor_cmd[0].kp == 0.0

            wait_until(lambda: commands[-1].motor_cmd[0].kp == 25.0, send_control=True)
            assert commands[-1].motor_cmd[0].q == control.joints_position[3]
            assert commands[-1].motor_cmd[0].kd == 1.5

            wait_until(lambda: commands[-1].motor_cmd[0].kp == 0.0)
            print("Go2 HAL passed motion-mode handshake, joint mapping and stale command recovery.")
        finally:
            if hal.poll() is None:
                hal.send_signal(signal.SIGINT)
                try:
                    hal.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    hal.kill()
                    hal.wait()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
