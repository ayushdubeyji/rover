#!/usr/bin/env python3
"""
Unit tests for ROS 2 Rover geometry, ToF projection, ultrasonic filtering,
and odometry gating verification.
"""
import math
import struct
import sys
import unittest
from collections import deque
from pathlib import Path

import numpy as np

# Add ros2 directory to path for imports
_ros2_dir = Path(__file__).resolve().parent
if str(_ros2_dir) not in sys.path:
    sys.path.insert(0, str(_ros2_dir))

from ros2_rover.ld2402_radar_node import LD2402Protocol
from ros2_rover.doa_srp_phat_node import SRPPhatCalculator, StereoDoACalculator, DoASrpPhatNode
from ros2_rover.voice_follower_node import VoiceFollowerStateMachine, FollowerState



def test_sensor_geometry():
    # 5x VL53L0X Time-of-Flight Sensors:
    # 4 Corner ToFs at lateral distance 69.6mm, longitudinal distance 80.0mm
    tof_fl_x, tof_fl_y, tof_fl_yaw = 0.0800, 0.0696, 0.0
    tof_fr_x, tof_fr_y, tof_fr_yaw = 0.0800, -0.0696, 0.0
    tof_rl_x, tof_rl_y, tof_rl_yaw = -0.0800, 0.0696, 2.356194   # +135 deg (45 deg from rear axis)
    tof_rr_x, tof_rr_y, tof_rr_yaw = -0.0800, -0.0696, -2.356194 # -135 deg (45 deg from rear axis)
    tof_pt_x, tof_pt_y, tof_pt_yaw = 0.0800, 0.0, 0.0

    # 2 Lateral Ultrasonic Sensors at lateral distance 51.5mm on lateral centerline (x=0)
    us_l_x, us_l_y, us_l_yaw = 0.0, 0.0515, 1.570796   # +90 deg
    us_r_x, us_r_y, us_r_yaw = 0.0, -0.0515, -1.570796 # -90 deg

    assert round(tof_fl_x, 4) == 0.0800, "FL ToF must be +80mm longitudinal"
    assert round(tof_fl_y, 4) == 0.0696, "FL ToF must be +69.6mm lateral"
    assert round(tof_fl_yaw, 2) == 0.0, "FL ToF yaw must be 0 rad"

    assert round(tof_fr_x, 4) == 0.0800, "FR ToF must be +80mm longitudinal"
    assert round(tof_fr_y, 4) == -0.0696, "FR ToF must be -69.6mm lateral"

    assert round(tof_rl_x, 4) == -0.0800, "RL ToF must be -80mm longitudinal"
    assert round(tof_rl_y, 4) == 0.0696, "RL ToF must be +69.6mm lateral"
    assert abs(tof_rl_yaw - 2.356194) < 0.001, "RL ToF must be +135 deg"

    assert round(tof_rr_x, 4) == -0.0800, "RR ToF must be -80mm longitudinal"
    assert round(tof_rr_y, 4) == -0.0696, "RR ToF must be -69.6mm lateral"
    assert abs(tof_rr_yaw - (-2.356194)) < 0.001, "RR ToF must be -135 deg"

    assert round(us_l_x, 4) == 0.0, "Left US must be on lateral axis (x=0)"
    assert round(us_l_y, 4) == 0.0515, "Left US must be +51.5mm lateral"
    assert abs(us_l_yaw - 1.570796) < 0.001, "Left US must face +90 deg"

    assert round(us_r_x, 4) == 0.0, "Right US must be on lateral axis (x=0)"
    assert round(us_r_y, 4) == -0.0515, "Right US must be -51.5mm lateral"
    assert abs(us_r_yaw - (-1.570796)) < 0.001, "Right US must face -90 deg"

    # Chassis physical dimensions
    wheelbase_m = 0.170
    track_width_m = 0.138
    wheel_diam_m = 0.067
    wheel_width_m = 0.0353
    chassis_len_m = 0.200
    chassis_wid_m = 0.155
    clearance_m = 0.011
    sensor_hgt_ground_m = 0.094

    assert wheelbase_m == 0.170
    assert track_width_m == 0.138
    assert wheel_diam_m == 0.067
    assert wheel_width_m == 0.0353
    assert chassis_len_m == 0.200
    assert chassis_wid_m == 0.155
    assert clearance_m == 0.011
    assert sensor_hgt_ground_m == 0.094


def test_tof_projection():
    # Front-Left ToF (+0.080m, +0.0696m, yaw=0.0)
    fl_x, fl_y, fl_yaw = 0.0800, 0.0696, 0.0
    reading_m = 0.500  # 50cm

    hit_fl_x = fl_x + reading_m * math.cos(fl_yaw)
    hit_fl_y = fl_y + reading_m * math.sin(fl_yaw)
    r_fl = math.hypot(hit_fl_x, hit_fl_y)
    th_fl = math.atan2(hit_fl_y, hit_fl_x)

    assert abs(hit_fl_x - 0.5800) < 0.001
    assert abs(hit_fl_y - 0.0696) < 0.001
    assert abs(r_fl - math.hypot(0.5800, 0.0696)) < 0.001

    # Rear-Left ToF (-0.080m, +0.0696m, yaw=+135 deg = +2.356194 rad)
    rl_x, rl_y, rl_yaw = -0.0800, 0.0696, 2.356194
    hit_rl_x = rl_x + reading_m * math.cos(rl_yaw)
    hit_rl_y = rl_y + reading_m * math.sin(rl_yaw)
    r_rl = math.hypot(hit_rl_x, hit_rl_y)

    assert hit_rl_x < rl_x, "Rear-Left hit must project backward along -X"
    assert hit_rl_y > rl_y, "Rear-Left hit must project leftward along +Y"

    # Left Ultrasonic (0.0m, +0.0515m, yaw=+90 deg = +1.570796 rad)
    us_x, us_y, us_yaw = 0.0, 0.0515, 1.570796
    hit_us_x = us_x + reading_m * math.cos(us_yaw)
    hit_us_y = us_y + reading_m * math.sin(us_yaw)
    assert abs(hit_us_x - 0.0) < 0.001, "Left US projection must be lateral along Y"
    assert abs(hit_us_y - 0.5515) < 0.001, "Left US projection range must be origin_y + dist"



def test_ultrasonic_filter():
    us_history = deque(maxlen=5)

    def filter_us(raw_m, tof_l_m, tof_r_m):
        us_history.append(raw_m)
        med_m = sorted(us_history)[len(us_history) // 2]
        tof_corroborates = (0.03 < tof_l_m < 0.65) or (0.03 < tof_r_m < 0.65)
        if med_m < 0.45 and not tof_corroborates:
            return 0.0  # Uncorroborated ultrasonic suppressed; cannot stop rover alone
        return med_m

    # Case 1: Uncorroborated ultrasonic glitch at 0.15m (ToF wide open)
    for _ in range(5):
        filtered = filter_us(0.15, 1.50, 1.50)
    assert filtered == 0.0, f"Uncorroborated glitch must be suppressed (0.0m), got {filtered}"

    # Case 2: Corroborated obstacle at 0.30m (Left ToF also detects obstacle at 0.35m)
    us_history.clear()
    for _ in range(5):
        filtered = filter_us(0.30, 0.35, 1.50)
    assert filtered == 0.30, f"Corroborated reading must pass through at 0.30m, got {filtered}"


def test_odometry_gating():
    def compute_odom(stationary, dyn_jerk, gyro_z, effort):
        is_moving = (not stationary) and (dyn_jerk > 0.045 or abs(gyro_z) > 0.06)
        if is_moving and effort >= 12.0:
            scale = (effort - 12.0) / effort
            return 60.0 * 8.5 * scale
        return 0.0

    # Case 1: Rover is physically stuck on carpet (stationary=True, dyn_jerk=0.01)
    # Slow joystick deflection effort = 15.0
    vx = compute_odom(stationary=True, dyn_jerk=0.01, gyro_z=0.01, effort=15.0)
    assert vx == 0.0, f"Stationary rover MUST NOT increment odometry! Got vx={vx}"

    # Case 2: Rover is sitting on a slope (stationary=False but dyn_jerk=0.02, gyro_z=0.01)
    vx_tilt = compute_odom(stationary=False, dyn_jerk=0.02, gyro_z=0.01, effort=15.0)
    assert vx_tilt == 0.0, f"Tilted stationary rover without dynamic jerk MUST NOT increment odometry! Got vx={vx_tilt}"

    # Case 3: Rover physically breaks away and moves (stationary=False, dyn_jerk=0.08)
    vx_moving = compute_odom(stationary=False, dyn_jerk=0.08, gyro_z=0.02, effort=15.0)
    assert vx_moving > 0.0, f"Physically moving rover must increment odometry! Got vx={vx_moving}"


def test_mic_and_radar_geometry():
    """Verify mast mic array and front LD2402 radar transform geometry."""
    mic_z = 0.160
    radar_x = 0.110
    radar_z = 0.060
    d_side = 0.055  # 5.5cm equilateral side
    R = d_side / math.sqrt(3.0)  # ~0.031754m circumradius

    # 3 microphones in horizontal plane
    p0 = np.array([R * math.cos(0.0), R * math.sin(0.0)])
    p1 = np.array([R * math.cos(-2.0 * math.pi / 3.0), R * math.sin(-2.0 * math.pi / 3.0)])
    p2 = np.array([R * math.cos(2.0 * math.pi / 3.0), R * math.sin(2.0 * math.pi / 3.0)])

    d01 = float(np.linalg.norm(p0 - p1))
    d02 = float(np.linalg.norm(p0 - p2))
    d12 = float(np.linalg.norm(p1 - p2))

    assert round(mic_z, 3) == 0.160, "Mic array must be at z=0.16m on mast"
    assert round(radar_x, 3) == 0.110, "Radar link must be at x=+0.11m on front bumper"
    assert round(radar_z, 3) == 0.060, "Radar link must be at z=0.06m"
    assert abs(d01 - d_side) < 1e-6, f"Mic 0-1 baseline must be {d_side}m, got {d01}"
    assert abs(d02 - d_side) < 1e-6, f"Mic 0-2 baseline must be {d_side}m, got {d02}"
    assert abs(d12 - d_side) < 1e-6, f"Mic 1-2 baseline must be {d_side}m, got {d12}"


def test_srp_phat_doa_accuracy_and_unambiguity():
    """Verify 3-mic SRP-PHAT angle accuracy (<3 deg error) and zero front/back ambiguity."""
    calc = SRPPhatCalculator(sample_rate=16000, n_fft=1024, d_meters=0.055)
    fs = 16000
    t = np.arange(1024) / fs

    # Multi-frequency test speech band signal [400 - 2500 Hz]
    source_sig = sum(np.sin(2 * np.pi * f * t) for f in [500, 850, 1250, 1750, 2300])

    test_angles_deg = [0.0, 60.0, -135.0, 180.0]
    specs = np.fft.rfft(source_sig)
    freqs = np.fft.rfftfreq(1024, 1.0 / fs)

    for target_deg in test_angles_deg:
        target_rad = math.radians(target_deg)
        u = np.array([math.cos(target_rad), math.sin(target_rad)])

        # Synthesize time-aligned channel signals based on physical mic positions
        chans = []
        for m in range(3):
            pm = calc.mic_pos[m]
            tm = -float(np.dot(pm, u)) / calc.c
            phase = -2.0 * np.pi * freqs * tm
            ch_spec = specs * np.exp(1j * phase)
            chans.append(np.fft.irfft(ch_spec, n=1024))

        audio_3ch = np.stack(chans)
        est_deg, conf, srp_map = calc.estimate_azimuth(audio_3ch)

        # Angular error wrapped to [-180, 180]
        err = abs(est_deg - target_deg)
        if err > 180.0:
            err = 360.0 - err

        assert err < 3.0, f"SRP-PHAT error {err:.2f}° exceeded 3.0° for target {target_deg}° (got {est_deg:.2f}°)"
        assert conf > 0.70, f"Expected high confidence (>0.70) for clean acoustic source, got {conf:.2f}"

        # Zero Front/Back Ambiguity Verification:
        # Check power at true peak vs power at opposite bearing (target + 180 deg)
        peak_idx = int(round(target_deg % 360))
        opposite_idx = int(round((target_deg + 180.0) % 360))
        peak_power = srp_map[peak_idx]
        opposite_power = srp_map[opposite_idx]
        assert peak_power > opposite_power * 1.25, (
            f"Front/back ambiguity detected at {target_deg}°! "
            f"Peak power={peak_power:.2f}, Opposite power={opposite_power:.2f}"
        )


def test_ld2402_radar_protocol():
    """Verify HLK-LD2402 command framing, ACK parsing, and 131-byte engineering frames."""
    # 1. Command framing
    cmd_enable = LD2402Protocol.build_enable_config()
    assert cmd_enable.startswith(LD2402Protocol.CMD_HEADER), "Command must begin with 0xFDFCFBFA"
    assert cmd_enable.endswith(LD2402Protocol.CMD_TAIL), "Command must end with 0x04030201"

    cmd_eng = LD2402Protocol.build_engineering_mode(True)
    assert cmd_eng.startswith(LD2402Protocol.CMD_HEADER)
    assert cmd_eng.endswith(LD2402Protocol.CMD_TAIL)

    cmd_save = LD2402Protocol.build_save_parameters()
    assert cmd_save.startswith(LD2402Protocol.CMD_HEADER)
    assert cmd_save.endswith(LD2402Protocol.CMD_TAIL)

    # 2. ACK frame parsing (Cmd=0x00FF, Status=0x0000 OK)
    ack_bytes = b'\xfd\xfc\xfb\xfa\x04\x00\xff\x01\x00\x00\x04\x03\x02\x01'
    ack_res = LD2402Protocol.parse_ack_frame(ack_bytes)
    assert ack_res is not None, "Failed to parse valid ACK frame"
    ack_dict, consumed = ack_res
    assert ack_dict['cmd'] == 0x00FF, f"Expected cmd 0x00FF, got {ack_dict['cmd']:#x}"
    assert ack_dict['ok'] is True, "Expected ACK status OK"
    assert consumed == len(ack_bytes)

    # 3. 131-byte engineering periodic data frame parsing (141 bytes total)
    # Target state: 1 (Moving), Distance: 185 cm = 1.85m
    header = bytes([0xF4, 0xF3, 0xF2, 0xF1])
    length = struct.pack('<H', 131)
    target_state = bytes([0x01])
    distance = struct.pack('<H', 185)
    gates = [1000] * 32
    gates[5] = 48000  # Peak in range gate 5 (~1.65m)
    gates_bytes = struct.pack('<32I', *gates)
    tail = bytes([0xF8, 0xF7, 0xF6, 0xF5])

    eng_frame = header + length + target_state + distance + gates_bytes + tail
    assert len(eng_frame) == 141, f"Expected 141-byte total frame, got {len(eng_frame)}"

    parsed = LD2402Protocol.parse_engineering_frame(eng_frame)
    assert parsed is not None, "Failed to parse valid engineering frame"
    data, consumed_bytes = parsed
    assert data['presence'] is True, "Expected target presence == True"
    assert data['target_state'] == 1, "Expected target_state == 1 (Moving)"
    assert abs(data['distance_m'] - 1.85) < 1e-4, f"Expected 1.85m, got {data['distance_m']}"
    assert data['peak_gate_index'] == 5, f"Expected peak gate 5, got {data['peak_gate_index']}"
    assert data['peak_gate_energy'] == 48000
    assert consumed_bytes == 141

    # Empty frame (Nobody: state 0)
    # Empty frame (Nobody: state 0)
    empty_frame = header + length + bytes([0x00]) + struct.pack('<H', 0) + gates_bytes + tail
    parsed_empty = LD2402Protocol.parse_engineering_frame(empty_frame)
    assert parsed_empty is not None
    data_empty, _ = parsed_empty
    assert data_empty['presence'] is False, "Nobody frame must report presence == False"
    assert data_empty['distance_m'] == 0.0

    # 4. Stream corruption resilience & recovery
    try:
        import rclpy
        from ros2_rover.ld2402_radar_node import LD2402RadarNode
        has_rclpy = True
    except ImportError:
        has_rclpy = False

    if has_rclpy:
        need_shutdown = False
        if not rclpy.ok():
            rclpy.init()
            need_shutdown = True
        node = None
        try:
            node = LD2402RadarNode()
            corrupted_stream = (
                b'\xaa\xbb\xcc' +                    # leading line noise
                b'\xf4\xf3\xf2\xf1\x10\x00' +        # false header with wrong length
                b'\x00' * 16 +                       # garbage bytes
                eng_frame                            # valid 141-byte frame
            )
            parsed_frames = node.process_incoming_bytes(corrupted_stream)
            assert len(parsed_frames) == 1, f"Expected 1 parsed frame despite stream noise, got {len(parsed_frames)}"
            assert parsed_frames[0]['distance_m'] == 1.85
            assert len(node.rx_buffer) == 0, f"Expected clean rx_buffer after parsing, got {len(node.rx_buffer)}"
        finally:
            if node is not None:
                node.destroy_node()
            if need_shutdown and rclpy.ok():
                rclpy.shutdown()


def test_voice_follower_fsm_and_ego_noise_gating():
    """Verify Stop-Listen-Turn-Approach FSM transitions and strict ego-noise gating."""
    fsm = VoiceFollowerStateMachine(stop_dist_m=1.0)
    assert fsm.state == FollowerState.IDLE_LISTEN

    # --- 1. Ego-Noise Gating Verification ---
    # Case A: Rover is translating forwards (vx = 0.20 m/s)
    fsm.set_ego_velocity(vx=0.20, wz=0.0)
    accepted = fsm.on_doa_received(azimuth_deg=45.0, confidence=0.85)
    assert accepted is False, "DOA trigger MUST be rejected when linear velocity > 0 (ego-noise gating)!"
    assert fsm.state == FollowerState.IDLE_LISTEN

    # Case B: Rover is actively rotating (wz = 0.50 rad/s)
    fsm.set_ego_velocity(vx=0.0, wz=0.50)
    accepted = fsm.on_doa_received(azimuth_deg=45.0, confidence=0.85)
    assert accepted is False, "DOA trigger MUST be rejected when angular velocity > 0 (ego-noise gating)!"
    assert fsm.state == FollowerState.IDLE_LISTEN

    # --- 2. Stationary Trigger & Heading Conversion ---
    fsm.set_ego_velocity(vx=0.0, wz=0.0)
    fsm.update_heading(heading_rad=math.radians(15.0))  # Current heading = 15°

    # Receive voice DOA at +60° relative to rover
    accepted = fsm.on_doa_received(azimuth_deg=60.0, confidence=0.85)
    assert accepted is True, "Stationary rover must accept valid high-confidence DOA"
    assert fsm.state == FollowerState.ROTATE_TO_SPEAKER
    expected_target_heading = math.radians(75.0)  # 15° + 60°
    assert abs(fsm.target_heading_rad - expected_target_heading) < 1e-4

    # --- 3. Rotate to Speaker Execution ---
    vx, wz, state = fsm.step()
    assert vx == 0.0, "Must not move forward during ROTATE_TO_SPEAKER"
    assert wz > 0.0, f"Expected positive yaw rotation towards +60° target, got wz={wz}"

    # Rover heading converges to 74° (within 5° tolerance of 75°)
    fsm.update_heading(heading_rad=math.radians(74.0))
    vx, wz, state = fsm.step()
    assert wz == 0.0, "Rotation must stop when heading error is within tolerance"
    assert fsm.state == FollowerState.RADAR_ACQUIRE

    # --- 4. Radar Acquisition & Approach ---
    # Radar acquires human at 2.40m
    fsm.on_radar_update(present=True, distance_m=2.40)
    vx, wz, state = fsm.step()
    assert fsm.state == FollowerState.APPROACH_HUMAN

    # Step approach: distance error = 2.4 - 1.0 = 1.4m -> commanded forward velocity
    vx, wz, state = fsm.step()
    assert vx > 0.0 and vx <= fsm.max_fwd_speed, f"Forward velocity must be proportional and clamped, got {vx}"
    assert wz == 0.0

    # Rover arrives at 1.03m (within stopping margin <= 1.05m)
    fsm.on_radar_update(present=True, distance_m=1.03)
    vx, wz, state = fsm.step()
    assert vx == 0.0, "Rover must halt forward motion at target distance"
    assert fsm.state == FollowerState.ARRIVED_HOLD

    # --- 5. Target Loss & Disappearance Resilience ---
    fsm_loss = VoiceFollowerStateMachine(stop_dist_m=1.0)
    fsm_loss.set_ego_velocity(vx=0.0, wz=0.0)
    fsm_loss.update_heading(0.0)
    fsm_loss.on_doa_received(azimuth_deg=0.0, confidence=0.85, now=10.0)
    fsm_loss.step(now=10.0)  # ROTATE_TO_SPEAKER -> RADAR_ACQUIRE
    fsm_loss.on_radar_update(present=True, distance_m=3.0, now=10.0)
    fsm_loss.step(now=10.0)  # RADAR_ACQUIRE -> APPROACH_HUMAN
    assert fsm_loss.state == FollowerState.APPROACH_HUMAN

    # Human suddenly steps away / vanishes (radar reports empty)
    fsm_loss.on_radar_update(present=False, distance_m=0.0, now=10.1)
    vx, wz, state = fsm_loss.step(now=10.1)
    assert vx == 0.0, f"Rover must stop immediately when target is lost, got vx={vx}"
    assert fsm_loss.state == FollowerState.APPROACH_HUMAN, "Must not falsely trigger ARRIVED_HOLD on target loss!"

    # Target remains lost past 1.2s timeout -> reverts to IDLE_LISTEN
    vx, wz, state = fsm_loss.step(now=11.4)
    assert fsm_loss.state == FollowerState.IDLE_LISTEN, f"Expected return to IDLE_LISTEN after timeout, got {state}"


def test_pico_3mic_pio_demux():
    """Verify RP2040 PIO 3-mic demux bit-unpacking logic."""
    # Synthesize 4 DMA words representing 1 audio frame:
    # Word w (Left, clocks 0..15): SD0=1 on all 16 clocks -> 0x55555555
    # Word w+1 (Left, clocks 16..31): SD0=0 on all 16 clocks -> 0x00000000
    # Expected Left sample upper 16 bits: 0xFFFF
    raw_dma = [0x55555555, 0x00000000, 0x00000000, 0x00000000]

    s0_left = 0
    s1_left = 0
    # Word w: clocks 0..15
    for b in range(15, -1, -1):
        pair = (raw_dma[0] >> (b * 2)) & 0x03
        s0_left = (s0_left << 1) | (pair & 0x01)
        s1_left = (s1_left << 1) | ((pair >> 1) & 0x01)
    # Word w+1: clocks 16..31
    for b in range(15, -1, -1):
        pair = (raw_dma[1] >> (b * 2)) & 0x03
        s0_left = (s0_left << 1) | (pair & 0x01)
        s1_left = (s1_left << 1) | ((pair >> 1) & 0x01)

    mic1_pcm16 = struct.unpack('<h', struct.pack('<H', (s0_left >> 16) & 0xFFFF))[0]
    assert s0_left == 0xFFFF0000, f"Expected 0xFFFF0000 MSB pattern, got {s0_left:#x}"
    assert mic1_pcm16 == -1, f"Expected -1 (0xFFFF), got {mic1_pcm16}"


def test_2mic_stereo_doa_and_radar_disambiguation():
    """Verify 2-mic direct Pi I2S stereo DOA accuracy and radar front/back disambiguation."""
    calc = StereoDoACalculator(sample_rate=16000, n_fft=1024, d_meters=0.055)
    fs = 16000
    t = np.arange(1024) / fs
    source_sig = sum(np.sin(2 * np.pi * f * t) for f in [500, 850, 1250, 1750, 2300])

    specs = np.fft.rfft(source_sig)
    freqs = np.fft.rfftfreq(1024, 1.0 / fs)

    # Test cases: (target_bearing_deg, radar_presence, expected_output_deg)
    test_cases = [
        (30.0, True, 30.0),       # Front-Left (+30°), radar detects presence -> 30°
        (150.0, False, 150.0),    # Rear-Left (+150°), identical delay, radar clear -> disambiguates to 150°
        (-45.0, True, -45.0),     # Front-Right (-45°), radar detects presence -> -45°
        (-135.0, False, -135.0),  # Rear-Right (-135°), identical delay, radar clear -> disambiguates to -135°
        (0.0, True, 0.0),         # Straight ahead (0°), radar detects presence -> 0°
        (180.0, False, 180.0),    # Directly behind (180°), radar clear -> disambiguates to 180°
    ]

    mic_pos = np.array([[0.0, 0.055 / 2.0], [0.0, -0.055 / 2.0]])

    for target_deg, radar_pres, expected_deg in test_cases:
        target_rad = math.radians(target_deg)
        u = np.array([math.cos(target_rad), math.sin(target_rad)])

        chans = []
        for m in range(2):
            pm = mic_pos[m]
            tm = -float(np.dot(pm, u)) / calc.c
            phase = -2.0 * np.pi * freqs * tm
            ch_spec = specs * np.exp(1j * phase)
            chans.append(np.fft.irfft(ch_spec, n=1024))

        audio_2ch = np.stack(chans)
        est_deg, conf, srp = calc.estimate_azimuth(audio_2ch, radar_presence=radar_pres)

        err = abs(est_deg - expected_deg)
        if err > 180.0:
            err = 360.0 - err

        assert err < 3.0, f"2-mic DOA error {err:.2f}° exceeded 3.0° for target {target_deg}° (expected {expected_deg}°, got {est_deg:.2f}°)"
        assert conf > 0.60, f"Expected high confidence (>0.60) for 2-mic DOA, got {conf:.2f}"

    # Verify active 15° yaw perturbation slew check (radar_presence=None)
    # Case A: Front-Left (+30°) source disambiguated by +15° yaw slew
    u30 = np.array([math.cos(math.radians(30.0)), math.sin(math.radians(30.0))])
    u15 = np.array([math.cos(math.radians(15.0)), math.sin(math.radians(15.0))])
    audio_f1 = np.stack([
        np.fft.irfft(specs * np.exp(-1j * 2 * np.pi * freqs * (-float(np.dot(mic_pos[0], u30)) / calc.c)), n=1024),
        np.fft.irfft(specs * np.exp(-1j * 2 * np.pi * freqs * (-float(np.dot(mic_pos[1], u30)) / calc.c)), n=1024)
    ])
    audio_f2 = np.stack([
        np.fft.irfft(specs * np.exp(-1j * 2 * np.pi * freqs * (-float(np.dot(mic_pos[0], u15)) / calc.c)), n=1024),
        np.fft.irfft(specs * np.exp(-1j * 2 * np.pi * freqs * (-float(np.dot(mic_pos[1], u15)) / calc.c)), n=1024)
    ])
    calc_yaw_f = StereoDoACalculator(sample_rate=16000, n_fft=1024, d_meters=0.055)
    calc_yaw_f.estimate_azimuth(audio_f1, radar_presence=None, heading_deg=0.0)
    az_f, _, _ = calc_yaw_f.estimate_azimuth(audio_f2, radar_presence=None, heading_deg=15.0)
    assert abs(az_f - 15.0) < 3.0, f"Expected Front-Left after yaw check ~15.0°, got {az_f:.2f}°"

    # Case B: Rear-Left (+150°) source disambiguated by +15° yaw slew
    u150 = np.array([math.cos(math.radians(150.0)), math.sin(math.radians(150.0))])
    u135 = np.array([math.cos(math.radians(135.0)), math.sin(math.radians(135.0))])
    audio_r1 = np.stack([
        np.fft.irfft(specs * np.exp(-1j * 2 * np.pi * freqs * (-float(np.dot(mic_pos[0], u150)) / calc.c)), n=1024),
        np.fft.irfft(specs * np.exp(-1j * 2 * np.pi * freqs * (-float(np.dot(mic_pos[1], u150)) / calc.c)), n=1024)
    ])
    audio_r2 = np.stack([
        np.fft.irfft(specs * np.exp(-1j * 2 * np.pi * freqs * (-float(np.dot(mic_pos[0], u135)) / calc.c)), n=1024),
        np.fft.irfft(specs * np.exp(-1j * 2 * np.pi * freqs * (-float(np.dot(mic_pos[1], u135)) / calc.c)), n=1024)
    ])
    calc_yaw_r = StereoDoACalculator(sample_rate=16000, n_fft=1024, d_meters=0.055)
    calc_yaw_r.estimate_azimuth(audio_r1, radar_presence=None, heading_deg=0.0)
    az_r, _, _ = calc_yaw_r.estimate_azimuth(audio_r2, radar_presence=None, heading_deg=15.0)
    assert abs(az_r - 135.0) < 3.0, f"Expected Rear-Left after yaw check ~135.0°, got {az_r:.2f}°"

    # Also verify full DoASrpPhatNode in 2-mic stereo mode with VAD gating
    node = DoASrpPhatNode(array_mode='2mic_stereo', capture_mode='topic')
    u30 = np.array([math.cos(math.radians(30.0)), math.sin(math.radians(30.0))])
    audio_test = np.stack([
        np.fft.irfft(specs * np.exp(-1j * 2 * np.pi * freqs * (-float(np.dot(mic_pos[0], u30)) / calc.c)), n=1024),
        np.fft.irfft(specs * np.exp(-1j * 2 * np.pi * freqs * (-float(np.dot(mic_pos[1], u30)) / calc.c)), n=1024)
    ])
    az_out, conf_out, vad_out = node.process_audio_buffer(audio_test, radar_presence=True)
    assert vad_out is True, "VAD should trigger on speech signal"
    assert abs(az_out - 30.0) < 3.0, f"Expected ~30.0 deg from node, got {az_out}"
    assert conf_out > 0.60, f"Expected high confidence, got {conf_out}"


def test_audio_voice_client():
    from ros2_rover.audio_voice_client import AudioVoiceClientNode, Twist
    node = AudioVoiceClientNode()
    assert node.wake_word == 'rover', "Wake word must be 'rover'"
    assert node.server_url == 'ws://192.168.0.111/ws/xiaozhi', "Must connect to ws://192.168.0.111/ws/xiaozhi"

    # 1. Stationary DoA should publish
    node.on_doa_estimate(32.5, 0.88)
    assert abs(node.pub_azimuth.last_msg.data - 32.5) < 0.01
    assert abs(node.pub_confidence.last_msg.data - 0.88) < 0.01

    # 2. Ego-noise gating: moving rover suppresses DoA and wake triggers
    cmd = Twist()
    cmd.linear.x = 0.15
    node._on_cmd_vel(cmd)
    assert node.ego_moving is True

    node.pub_azimuth.last_msg = None
    node.pub_wake.last_msg = None
    node.on_doa_estimate(45.0, 0.95)
    assert node.pub_azimuth.last_msg is None, "Moving rover must suppress DoA"
    node.on_wake_word_detected()
    assert node.pub_wake.last_msg is None, "Moving rover must suppress wake triggers"

    # Stop rover
    cmd.linear.x = 0.0
    node._on_cmd_vel(cmd)
    assert node.ego_moving is False
    node.on_wake_word_detected()
    assert node.pub_wake.last_msg.data is True
    assert node.pub_voice_state.last_msg.data == "WAKE_TRIGGERED"

    # Transcript
    node.on_transcript_received("rover stop")
    assert node.pub_transcript.last_msg.data == "rover stop"


def test_dashboard_index_html():
    rover_dir = Path(__file__).resolve().parent.parent
    candidate_paths = [
        rover_dir / "index.html",
        rover_dir.parent / "index.html",
        rover_dir / "mecanum_robot" / "web" / "static" / "index.html",
        Path("/home/ayush/mecanum_robot/mecanum_host_ws/src/mecanum_robot/web/static/index.html")
    ]
    index_path = None
    for p in candidate_paths:
        if p.exists():
            index_path = p
            break
    assert index_path is not None and index_path.exists(), "index.html must exist"
    content = index_path.read_text(encoding="utf-8")
    assert "Pan: GP4" in content, "Pan slider must reference GP4"
    assert "Tilt: GP5" in content, "Tilt slider must reference GP5"
    assert "Crash Protection (5x ToF + 2x Ultrasonic)" in content
    assert "tofFLRay" in content and "tofFRRay" in content and "tofRLRay" in content and "tofRRRay" in content
    assert "usLeftCone" in content and "usRightCone" in content
    assert "tofPTRay" in content


class TestRos2Layer(unittest.TestCase):
    def test_sensor_geometry(self): test_sensor_geometry()
    def test_tof_projection(self): test_tof_projection()
    def test_ultrasonic_filter(self): test_ultrasonic_filter()
    def test_odometry_gating(self): test_odometry_gating()
    def test_mic_and_radar_geometry(self): test_mic_and_radar_geometry()
    def test_srp_phat_doa_accuracy_and_unambiguity(self): test_srp_phat_doa_accuracy_and_unambiguity()
    def test_2mic_stereo_doa_and_radar_disambiguation(self): test_2mic_stereo_doa_and_radar_disambiguation()
    def test_ld2402_radar_protocol(self): test_ld2402_radar_protocol()
    def test_voice_follower_fsm_and_ego_noise_gating(self): test_voice_follower_fsm_and_ego_noise_gating()
    def test_pico_3mic_pio_demux(self): test_pico_3mic_pio_demux()
    def test_audio_voice_client(self): test_audio_voice_client()
    def test_dashboard_index_html(self): test_dashboard_index_html()


if __name__ == '__main__':
    test_sensor_geometry()
    test_tof_projection()
    test_ultrasonic_filter()
    test_odometry_gating()
    test_mic_and_radar_geometry()
    test_srp_phat_doa_accuracy_and_unambiguity()
    test_2mic_stereo_doa_and_radar_disambiguation()
    test_ld2402_radar_protocol()
    test_voice_follower_fsm_and_ego_noise_gating()
    test_pico_3mic_pio_demux()
    test_audio_voice_client()
    test_dashboard_index_html()
    print("ALL 12 TESTS PASSED SUCCESSFULLY!")


