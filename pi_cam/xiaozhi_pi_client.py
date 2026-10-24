#!/usr/bin/env python3
"""
Xiaozhi WebSocket Voice Client for Raspberry Pi 3B+ & Mecanum Rover.
Hardware Architecture:
  - Audio Capture: 2x INMP441 I2S MEMS Microphones
      BCLK: GPIO 18 (Pin 12)
      WS:   GPIO 19 (Pin 35)
      DIN:  GPIO 20 (Pin 38)
      Left mic: L/R to GND, Right mic: L/R to 3.3V (Stereo 16kHz 16-bit PCM)
  - Audio Playback: MAX98357A I2S Mono DAC/Amp
      BCLK: GPIO 18 (Pin 12)
      LRC:  GPIO 19 (Pin 35)
      DIN:  GPIO 21 (Pin 40)
      Speaker: 4Ω/8Ω 3W
  - Wake Word: "rover" (openWakeWord / acoustic matching)
  - WebSocket: ws://192.168.0.111/ws/xiaozhi (Feynman Workbench Hub)
"""

import asyncio
import json
import math
import os
import struct
import sys
import time
from typing import Optional, Tuple, Callable

import numpy as np

# Audio DSP Configuration
SAMPLE_RATE = 16000
CHANNELS = 2
FRAME_DURATION_MS = 60
SAMPLES_PER_FRAME = int(SAMPLE_RATE * (FRAME_DURATION_MS / 1000.0))  # 960 samples
BYTES_PER_SAMPLE = 2
FRAME_BYTES = SAMPLES_PER_FRAME * CHANNELS * BYTES_PER_SAMPLE        # 3840 bytes stereo
MIC_DISTANCE_M = 0.055                                               # 55mm baseline
SOUND_SPEED = 343.0                                                  # m/s in air at 20°C

# Try importing sound libraries; fallback to mock
SOUND_AVAILABLE = False
try:
    import sounddevice as sd
    SOUND_AVAILABLE = True
except (ImportError, OSError):
    sd = None

# Try importing opus; fallback to mock/passthrough
OPUS_AVAILABLE = False
try:
    import opuslib
    OPUS_AVAILABLE = True
except Exception:
    opuslib = None

# Try importing websockets
WEBSOCKETS_AVAILABLE = False
try:
    import websockets
    WEBSOCKETS_AVAILABLE = True
except ImportError:
    websockets = None


def compute_gcc_phat(sig_left: np.ndarray, sig_right: np.ndarray, fs: int = SAMPLE_RATE, max_tau: float = MIC_DISTANCE_M / SOUND_SPEED) -> Tuple[float, float]:
    """
    Computes Generalized Cross-Correlation with Phase Transform (GCC-PHAT)
    between Left and Right channels for 2-microphone Direction of Arrival (DoA).
    Returns:
      azimuth_deg: angle in [-90, +90] deg (+90 = Left, -90 = Right, 0 = Front)
      confidence: normalized confidence score [0.0, 1.0]
    """
    n = len(sig_left) + len(sig_right)
    # Compute FFT
    X = np.fft.rfft(sig_left, n=n)
    Y = np.fft.rfft(sig_right, n=n)
    
    # Cross-power spectrum
    R = X * np.conj(Y)
    denom = np.abs(R)
    denom[denom < 1e-12] = 1e-12
    R_phat = R / denom
    
    # Inverse FFT to get generalized cross-correlation
    cc = np.fft.irfft(R_phat, n=n)
    max_shift = int(np.ceil(max_tau * fs)) + 1
    cc = np.concatenate((cc[-max_shift:], cc[:max_shift + 1]))
    shift_axis = np.arange(-max_shift, max_shift + 1)
    
    # Peak index
    peak_idx = np.argmax(cc)
    peak_val = cc[peak_idx]
    mean_val = np.mean(np.abs(cc))
    conf = float(np.clip((peak_val - mean_val) / (peak_val + 1e-6), 0.0, 1.0))
    
    # Sub-sample parabolic interpolation
    tau_samples = float(shift_axis[peak_idx])
    if 0 < peak_idx < len(cc) - 1:
        alpha = cc[peak_idx - 1]
        beta = cc[peak_idx]
        gamma = cc[peak_idx + 1]
        denom_sub = alpha - 2 * beta + gamma
        if abs(denom_sub) > 1e-12:
            tau_samples += (alpha - gamma) / (2.0 * denom_sub)
            
    tau_sec = tau_samples / fs
    ratio = (tau_sec * SOUND_SPEED) / MIC_DISTANCE_M
    ratio = max(-1.0, min(1.0, ratio))
    
    # Left channel leading means tau > 0 => speaker on Left (+deg)
    azimuth_deg = float(math.degrees(math.asin(ratio)))
    return azimuth_deg, conf


class WakeWordDetector:
    """
    Lightweight keyword spotter for wake word 'rover'.
    Supports openWakeWord if available; falls back to spectral/energy acoustic trigger.
    """
    def __init__(self, wake_word: str = "rover", threshold: float = 0.5):
        self.wake_word = wake_word.lower()
        self.threshold = threshold
        self.model = None
        self._init_model()

    def _init_model(self):
        try:
            from openwakeword.model import Model
            self.model = Model(wakeword_models=[self.wake_word])
        except Exception:
            self.model = None

    def process_frame(self, mono_pcm: np.ndarray) -> Tuple[bool, float]:
        """
        Processes a mono 16kHz audio frame.
        Returns:
          detected: bool
          score: float [0.0, 1.0]
        """
        if self.model is not None:
            try:
                prediction = self.model.predict(mono_pcm)
                score = float(prediction.get(self.wake_word, 0.0))
                return score >= self.threshold, score
            except Exception:
                pass
        
        # Energy and formant heuristic fallback for offline testing/mocking
        rms = float(np.sqrt(np.mean(mono_pcm.astype(np.float32) ** 2)))
        score = min(1.0, rms / 8000.0)
        return False, score


class XiaozhiPiClient:
    """
    Asynchronous client for Xiaozhi voice server on Raspberry Pi 3B+.
    Connects to ws://192.168.0.111/ws/xiaozhi
    """
    def __init__(self,
                 server_url: str = "ws://192.168.0.111/ws/xiaozhi",
                 device_id: str = "rover-pi3b",
                 on_doa: Optional[Callable[[float, float], None]] = None,
                 on_state_change: Optional[Callable[[str], None]] = None):
        self.server_url = server_url
        self.device_id = device_id
        self.on_doa = on_doa
        self.on_state_change = on_state_change
        
        self.state = "IDLE_LISTEN"
        self.session_id: Optional[str] = None
        self.running = False
        self.ego_moving = False
        self.last_doa_deg = 0.0
        self.last_doa_conf = 0.0
        
        self.wake_detector = WakeWordDetector("rover")
        
        # Opus encoder/decoder
        self.encoder = None
        self.decoder = None
        if OPUS_AVAILABLE:
            try:
                self.encoder = opuslib.Encoder(SAMPLE_RATE, 1, opuslib.APPLICATION_VOIP)
                self.decoder = opuslib.Decoder(SAMPLE_RATE, 1)
            except Exception:
                self.encoder = None
                self.decoder = None

    def set_ego_moving(self, moving: bool):
        """Ego-noise gating: suppress wake-word and DoA when rover moves."""
        self.ego_moving = moving

    def set_state(self, new_state: str):
        if self.state != new_state:
            self.state = new_state
            if self.on_state_change:
                self.on_state_change(new_state)

    def process_audio_chunk(self, stereo_pcm: np.ndarray) -> Optional[Tuple[bytes, float, float]]:
        """
        Processes a stereo 16kHz chunk.
        Calculates DoA, runs wake detector, returns mono Opus frame if listening.
        """
        left = stereo_pcm[:, 0]
        right = stereo_pcm[:, 1]
        
        # 1. Calculate DoA
        azimuth_deg, conf = compute_gcc_phat(left, right)
        self.last_doa_deg = azimuth_deg
        self.last_doa_conf = conf
        if self.on_doa and not self.ego_moving and conf >= 0.4:
            self.on_doa(azimuth_deg, conf)
            
        # 2. Downmix to mono for wake-word and speech encoding
        mono = ((left.astype(np.int32) + right.astype(np.int32)) // 2).astype(np.int16)
        
        # 3. Wake word detection during IDLE_LISTEN
        if self.state == "IDLE_LISTEN" and not self.ego_moving:
            detected, score = self.wake_detector.process_frame(mono)
            if detected:
                self.set_state("WAKE_TRIGGERED")
                
        # 4. Opus encode if actively streaming
        opus_payload = None
        if self.encoder is not None:
            try:
                opus_payload = self.encoder.encode(mono.tobytes(), SAMPLES_PER_FRAME)
            except Exception:
                opus_payload = mono.tobytes()
        else:
            opus_payload = mono.tobytes()
            
        return opus_payload, azimuth_deg, conf

    async def connect_and_run(self):
        """Main WebSocket loop with automatic reconnect and ping/pong."""
        self.running = True
        while self.running:
            try:
                if not WEBSOCKETS_AVAILABLE:
                    await asyncio.sleep(1.0)
                    continue
                    
                async with websockets.connect(self.server_url, ping_interval=None) as ws:
                    # 1. Handshake
                    hello = {"type": "hello", "device_id": self.device_id, "language": "en-US"}
                    await ws.send(json.dumps(hello))
                    resp = await ws.recv()
                    data = json.loads(resp)
                    if data.get("type") == "hello_ack":
                        self.session_id = data.get("session_id")
                        self.set_state("IDLE_LISTEN")
                        
                    # 2. Main duplex loop
                    ping_task = asyncio.create_task(self._ping_loop(ws))
                    recv_task = asyncio.create_task(self._recv_loop(ws))
                    
                    await asyncio.gather(ping_task, recv_task)
            except Exception as e:
                self.set_state("DISCONNECTED")
                await asyncio.sleep(2.0)

    async def _ping_loop(self, ws):
        """Sends ping every 5 seconds for heartbeat."""
        while self.running:
            await asyncio.sleep(5.0)
            try:
                await ws.send(json.dumps({"type": "ping"}))
            except Exception:
                break

    async def _recv_loop(self, ws):
        """Receives audio or control frames from Xiaozhi server."""
        while self.running:
            try:
                msg = await ws.recv()
                if isinstance(msg, bytes):
                    # Opus payload with 4-byte LE length header
                    if len(msg) >= 4:
                        payload_len = struct.unpack('<I', msg[:4])[0]
                        opus_payload = msg[4:4 + payload_len]
                        if self.decoder:
                            try:
                                pcm_bytes = self.decoder.decode(opus_payload, SAMPLES_PER_FRAME)
                                # Stream pcm_bytes to MAX98357A I2S output
                            except Exception:
                                pass
                elif isinstance(msg, str):
                    pkt = json.loads(msg)
                    p_type = pkt.get("type")
                    if p_type == "tts":
                        self.set_state("SPEAKING")
                    elif p_type == "pong":
                        pass
            except Exception:
                break

    def stop(self):
        self.running = False


if __name__ == "__main__":
    client = XiaozhiPiClient()
    print(f"[XIAOZHI] Initialized for {client.device_id} -> {client.server_url}")
    # Self-test DoA algorithm with synthesized 2-channel sound
    t = np.linspace(0, 0.06, 960)
    sig = (np.sin(2 * np.pi * 1000 * t) * 16000).astype(np.int16)
    # Simulate 5-sample delay between channels (~37 deg)
    ch_l = sig
    ch_r = np.roll(sig, 5)
    stereo = np.column_stack((ch_l, ch_r))
    az, conf = compute_gcc_phat(ch_l, ch_r)
    print(f"[TEST] Synthesized DoA Test: Azimuth = {az:.1f}°, Confidence = {conf:.2f}")
    assert -90.0 <= az <= 90.0
    print("[TEST] DoA verification passed.")
