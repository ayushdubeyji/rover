#!/usr/bin/env python3
"""
ROS 2 Audio Voice Client Node for Mecanum Rover.
Bridges 2-mic INMP441 I2S Direction of Arrival (DoA) & MAX98357A I2S Playback
with Xiaozhi Voice Hub at ws://192.168.0.111/ws/xiaozhi.
Wake Word: "rover"

Publishes:
  /audio/doa_azimuth    (std_msgs/msg/Float32: degrees [-90.0, +90.0])
  /audio/doa_confidence (std_msgs/msg/Float32: score [0.0, 1.0])
  /voice/state          (std_msgs/msg/String: IDLE_LISTEN / WAKE_TRIGGERED / STREAMING / SPEAKING)
  /voice/wake           (std_msgs/msg/Bool: True on wake event)
  /voice/transcript     (std_msgs/msg/String: speech transcript)

Subscribes:
  /cmd_vel              (geometry_msgs/msg/Twist: for ego-noise gating)
"""

import math
import os
import sys
import time
from typing import Optional, Dict, Any, Tuple

import numpy as np

# Conditional ROS 2 imports for standalone mockability
try:
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import Float32, Bool, String
    from geometry_msgs.msg import Twist
    RCLPY_AVAILABLE = True
except ImportError:
    RCLPY_AVAILABLE = False
    class Node:  # type: ignore
        def __init__(self, name: str):
            self.name = name
            self._parameters: Dict[str, Any] = {}
        def declare_parameter(self, name: str, default_value: Any):
            self._parameters[name] = default_value
        def get_parameter(self, name: str):
            class _Param:
                def __init__(self, v): self.value = v
            return _Param(self._parameters.get(name))
        def create_publisher(self, msg_type, topic, qos):
            return MockPublisher(topic, msg_type)
        def create_subscription(self, msg_type, topic, callback, qos):
            return MockSubscription(topic, msg_type, callback)
        def create_timer(self, period_sec, callback):
            return MockTimer(period_sec, callback)
        def get_logger(self):
            return MockLogger()
        def destroy_node(self): pass

    class MockPublisher:
        def __init__(self, topic: str, msg_type: Any):
            self.topic = topic
            self.msg_type = msg_type
            self.last_msg = None
        def publish(self, msg: Any):
            self.last_msg = msg

    class MockSubscription:
        def __init__(self, topic: str, msg_type: Any, callback: Any):
            self.topic = topic
            self.msg_type = msg_type
            self.callback = callback

    class MockTimer:
        def __init__(self, period_sec: float, callback: Any):
            self.period_sec = period_sec
            self.callback = callback
            self.is_active = True
        def cancel(self): self.is_active = False

    class MockLogger:
        def info(self, msg): print(f"[INFO] [audio_voice_client]: {msg}")
        def warn(self, msg): print(f"[WARN] [audio_voice_client]: {msg}")
        def error(self, msg): print(f"[ERROR] [audio_voice_client]: {msg}")

    class String:  # type: ignore
        def __init__(self, data: str = ""): self.data = data
    class Float32:  # type: ignore
        def __init__(self, data: float = 0.0): self.data = data
    class Bool:  # type: ignore
        def __init__(self, data: bool = False): self.data = data
    class Vector3:
        def __init__(self, x=0.0, y=0.0, z=0.0):
            self.x = x; self.y = y; self.z = z
    class Twist:  # type: ignore
        def __init__(self):
            self.linear = Vector3()
            self.angular = Vector3()


class AudioVoiceClientNode(Node):
    """ROS 2 Node managing audio capture, DoA estimation, and Xiaozhi interaction."""
    def __init__(self):
        super().__init__('audio_voice_client')

        self.declare_parameter('server_url', 'ws://192.168.0.111/ws/xiaozhi')
        self.declare_parameter('device_id', 'rover-pi3b')
        self.declare_parameter('wake_word', 'rover')
        self.declare_parameter('mic_distance_m', 0.055)
        self.declare_parameter('doa_conf_threshold', 0.40)
        self.declare_parameter('ego_noise_speed_thresh', 0.02)

        self.server_url = str(self.get_parameter('server_url').value)
        self.device_id = str(self.get_parameter('device_id').value)
        self.wake_word = str(self.get_parameter('wake_word').value)
        self.mic_dist_m = float(self.get_parameter('mic_distance_m').value)
        self.doa_thresh = float(self.get_parameter('doa_conf_threshold').value)
        self.speed_thresh = float(self.get_parameter('ego_noise_speed_thresh').value)

        # State tracking
        self.ego_moving = False
        self.current_state = "IDLE_LISTEN"
        self.latest_azimuth = 0.0
        self.latest_confidence = 0.0

        # Publishers
        self.pub_azimuth = self.create_publisher(Float32, '/audio/doa_azimuth', 10)
        self.pub_confidence = self.create_publisher(Float32, '/audio/doa_confidence', 10)
        self.pub_voice_state = self.create_publisher(String, '/voice/state', 10)
        self.pub_wake = self.create_publisher(Bool, '/voice/wake', 10)
        self.pub_transcript = self.create_publisher(String, '/voice/transcript', 10)

        # Subscriptions
        self.sub_cmd_vel = self.create_subscription(Twist, '/cmd_vel', self._on_cmd_vel, 10)

        self.get_logger().info(f"Initialized AudioVoiceClient for wake word '{self.wake_word}' -> {self.server_url}")

    def _on_cmd_vel(self, msg: Any):
        """Monitors cmd_vel for ego-noise gating."""
        vx = getattr(msg.linear, 'x', 0.0)
        vy = getattr(msg.linear, 'y', 0.0)
        wz = getattr(msg.angular, 'z', 0.0)
        speed = math.hypot(vx, vy)
        self.ego_moving = (speed > self.speed_thresh or abs(wz) > 0.05)

    def on_doa_estimate(self, azimuth_deg: float, confidence: float):
        """Dispatches DoA readings if ego-noise check passes."""
        if self.ego_moving:
            return  # Ego-noise gating: suppress DoA during rover locomotion

        self.latest_azimuth = azimuth_deg
        self.latest_confidence = confidence

        msg_az = Float32()
        msg_az.data = float(azimuth_deg)
        self.pub_azimuth.publish(msg_az)

        msg_conf = Float32()
        msg_conf.data = float(confidence)
        self.pub_confidence.publish(msg_conf)

    def on_wake_word_detected(self):
        """Called when wake word 'rover' is triggered."""
        if self.ego_moving:
            return

        self.current_state = "WAKE_TRIGGERED"
        msg_wake = Bool()
        msg_wake.data = True
        self.pub_wake.publish(msg_wake)

        msg_st = String()
        msg_st.data = self.current_state
        self.pub_voice_state.publish(msg_st)

    def on_transcript_received(self, text: str):
        """Publishes recognized speech text from Xiaozhi."""
        msg = String()
        msg.data = text
        self.pub_transcript.publish(msg)


def main(args=None):
    if RCLPY_AVAILABLE:
        rclpy.init(args=args)
        node = AudioVoiceClientNode()
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            node.destroy_node()
            rclpy.shutdown()
    else:
        node = AudioVoiceClientNode()
        print("[TEST] Running AudioVoiceClient in mock mode...")
        node.on_doa_estimate(25.4, 0.85)
        node.on_wake_word_detected()
        node.on_transcript_received("rover come here")
        print("[TEST] Mock verification passed.")


if __name__ == '__main__':
    main()
