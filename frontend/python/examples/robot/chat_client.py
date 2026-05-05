#!/usr/bin/env python3
"""
Audio client: record mic → POST to voice server → play reply.

Works on desktop (Windows/macOS/Linux) and Jetson: set RUN_PROFILE=jetson or use
--profile jetson if you use fixed USB device indices.
"""

from __future__ import annotations

import argparse
import base64
import os
import platform
import struct
import sys
import tempfile
import time
import traceback
from dataclasses import dataclass, field
from typing import Optional, Tuple

import numpy as np
import requests
import sounddevice as sd
from pydub import AudioSegment
from pydub.playback import play

# ---------------------------------------------------------------------------
# Configuration (defaults; CLI/env can override)
# ---------------------------------------------------------------------------


def _default_profile() -> str:
    if os.environ.get("RUN_PROFILE"):
        return os.environ["RUN_PROFILE"].strip().lower()
    m = platform.machine().lower()
    if platform.system() == "Linux" and m in ("aarch64", "arm64"):
        return "jetson"
    return "desktop"


@dataclass
class ClientConfig:
    """Runtime settings for the voice client."""

    # Server (match previous default: ngrok on unless --lan)
    use_ngrok: bool = True
    laptop_ip: str = "192.168.1.100"
    ngrok_url: str = "https://gino-unoutraged-unstringently.ngrok-free.dev"
    server_url: str = ""

    # Character preset (sent as X-Preset header; server uses for LLM personality)
    preset: str = "pika"

    # Audio I/O
    record_seconds: float = 4.0
    sample_rate: int = 16000
    channels: int = 1
    # None = system default input/output (recommended on desktop)
    input_device: Optional[int] = None
    output_device: Optional[int] = None
    volume_boost_db: float = 10.0

    # Playback backend: pydub is simplest on desktop; sounddevice helps USB DACs
    use_sounddevice_playback: bool = False

    # Streaming
    use_streaming: bool = True
    stream_buffer_chunks: int = 1
    network_chunk_size: int = 1024

    # Profile label for messages only
    profile: str = field(default_factory=_default_profile)

    def resolved_server_url(self) -> str:
        if self.server_url:
            return self.server_url
        if self.use_ngrok:
            return self.ngrok_url
        return f"http://{self.laptop_ip}:8080"

    def http_headers(self) -> dict:
        ua = (
            f"Mozilla/5.0 ({platform.system()} {platform.machine()}) "
            f"Python-requests"
        )
        h = {
            "ngrok-skip-browser-warning": "69420",
            "User-Agent": ua,
        }
        if self.preset:
            h["X-Preset"] = self.preset
        return h


def _config_from_args(ns: argparse.Namespace) -> ClientConfig:
    cfg = ClientConfig()
    if ns.profile == "auto":
        cfg.profile = _default_profile()
    else:
        cfg.profile = ns.profile
    if ns.preset:
        cfg.preset = ns.preset
    if ns.server:
        cfg.server_url = ns.server
    if ns.ngrok:
        cfg.use_ngrok = True
    if ns.lan:
        cfg.use_ngrok = False
    if ns.laptop_ip:
        cfg.laptop_ip = ns.laptop_ip
    if ns.ngrok_url:
        cfg.ngrok_url = ns.ngrok_url
    if ns.record_seconds is not None:
        cfg.record_seconds = ns.record_seconds
    if ns.input_device is not None:
        cfg.input_device = ns.input_device
    if ns.output_device is not None:
        cfg.output_device = ns.output_device
    if ns.volume_boost is not None:
        cfg.volume_boost_db = ns.volume_boost
    if ns.sounddevice_playback:
        cfg.use_sounddevice_playback = True
    if ns.no_stream:
        cfg.use_streaming = False
    if ns.stream_buffer is not None:
        cfg.stream_buffer_chunks = ns.stream_buffer
    if ns.network_chunk is not None:
        cfg.network_chunk_size = ns.network_chunk

    if cfg.profile == "jetson":
        ev = os.environ.get("JETSON_USB_AUDIO_DEVICE")
        if ev and cfg.output_device is None:
            cfg.output_device = int(ev)

    return cfg


def print_audio_devices() -> None:
    print("Audio devices (sounddevice):")
    print(sd.query_devices())
    print("\nDefault input/output:", sd.default.device)


# ---------------------------------------------------------------------------
# Recording
# ---------------------------------------------------------------------------


def record_to_wav_bytes(cfg: ClientConfig) -> bytes:
    """Record from microphone; return WAV bytes."""
    print(f"🎤 Recording for {cfg.record_seconds} seconds... speak now!")

    n_frames = int(cfg.record_seconds * cfg.sample_rate)
    kwargs = {
        "frames": n_frames,
        "samplerate": cfg.sample_rate,
        "channels": cfg.channels,
        "dtype": "int16",
    }
    if cfg.input_device is not None:
        kwargs["device"] = cfg.input_device

    recording = sd.rec(**kwargs)
    sd.wait()
    print("✅ Recording complete")

    audio_np = np.asarray(recording).astype(np.int16)
    if audio_np.ndim == 2 and audio_np.shape[1] > 1:
        audio_np = audio_np.astype(np.int32).mean(axis=1).astype(np.int16)
    audio_np = audio_np.reshape(-1)

    # --- Recording quality diagnostics ---------------------------------
    peak = int(np.max(np.abs(audio_np))) if audio_np.size else 0
    rms = (
        float(np.sqrt(np.mean(audio_np.astype(np.float32) ** 2)))
        if audio_np.size
        else 0.0
    )
    # Map RMS to dBFS so the number is interpretable regardless of bit depth.
    # 16-bit full-scale = 32768. silence → -inf dBFS. normal speech → -30 to -15 dBFS.
    dbfs = (20 * np.log10(rms / 32768.0)) if rms > 0 else float("-inf")
    clipping_ratio = float(np.mean(np.abs(audio_np) >= 32000))
    print(
        f"   Audio stats: peak={peak}/32768 "
        f"RMS={rms:.0f} ({dbfs:.1f} dBFS) "
        f"clipping={clipping_ratio * 100:.2f}%"
    )
    if peak < 1500:
        print(
            "   ⚠️  Very low volume — raise Windows mic level / enable mic boost."
        )
    elif dbfs < -40:
        print("   ⚠️  Signal weak. Speak closer to the mic or boost mic level.")
    elif clipping_ratio > 0.01:
        print("   ⚠️  Audio is clipping — lower mic level in Windows.")

    # Save the most recent recording so you can play it back and hear what
    # the server actually receives.
    debug_dir = os.path.join(tempfile.gettempdir(), "chatclient_rec")
    os.makedirs(debug_dir, exist_ok=True)
    debug_path = os.path.join(debug_dir, "last_recording.wav")
    try:
        import soundfile as _sf

        _sf.write(debug_path, audio_np, cfg.sample_rate, subtype="PCM_16")
        print(f"   (saved to {debug_path})")
    except Exception as _e:
        print(f"   (could not save debug WAV: {_e})")
    # -------------------------------------------------------------------

    seg = AudioSegment(
        audio_np.tobytes(),
        frame_rate=cfg.sample_rate,
        sample_width=2,
        channels=1,
    )
    wav_bytes = seg.export(format="wav").read()
    print(f"   Audio size: {len(wav_bytes)} bytes")
    return wav_bytes


# ---------------------------------------------------------------------------
# Playback
# ---------------------------------------------------------------------------


def play_audio_pydub(audio_path: str, cfg: ClientConfig) -> None:
    try:
        print("🔊 Playing audio...")
        audio = AudioSegment.from_wav(audio_path)
        if cfg.volume_boost_db > 0:
            audio = audio + cfg.volume_boost_db
            print(f"   Volume boosted by {cfg.volume_boost_db}dB")
        play(audio)
        print("✅ Playback complete")
    except Exception as e:
        print(f"❌ Playback error: {e}")


def play_audio_sounddevice(audio_path: str, cfg: ClientConfig) -> None:
    try:
        import soundfile as sf
        from scipy.signal import resample_poly

        data, orig_sr = sf.read(audio_path)
        data = np.array(data, dtype=np.float32).flatten()

        if cfg.volume_boost_db > 0:
            gain = 10 ** (cfg.volume_boost_db / 20.0)
            data = np.clip(data * gain, -1.0, 1.0)
            print(f"   Volume boosted by {cfg.volume_boost_db}dB")

        target_sr = 48000
        if orig_sr != target_sr:
            data = resample_poly(data, target_sr, orig_sr)

        if data.ndim == 1:
            data = np.stack([data, data], axis=-1)

        dev = cfg.output_device
        if dev is not None:
            print(f"🔊 Playing audio (output device {dev})...")
            sd.default.device = dev
        else:
            print("🔊 Playing audio (default output device)...")

        sd.play(data, target_sr)
        sd.wait()
        print("✅ Playback complete")
    except Exception as e:
        print(f"❌ Playback error: {e}")
        play_audio_pydub(audio_path, cfg)


# ---------------------------------------------------------------------------
# Network
# ---------------------------------------------------------------------------


def send_audio_get_voice(
    audio_bytes: bytes, cfg: ClientConfig
) -> Optional[Tuple[str, str, Optional[str]]]:
    """POST audio; return (recognized_text, llm_text, path_or_none)."""
    server_url = cfg.resolved_server_url()
    try:
        print("📡 Sending audio to server...")
        print(f"   URL: {server_url}")
        mode = "🚀 Progressive Streaming" if cfg.use_streaming else "Batch"
        print(f"   Mode: {mode}")

        files = {"file": ("audio.wav", audio_bytes, "audio/wav")}
        headers = cfg.http_headers()

        endpoint = (
            "/process_audio_with_voice_stream"
            if cfg.use_streaming
            else "/process_audio_with_voice"
        )

        start_time = time.time()
        response = requests.post(
            f"{server_url}{endpoint}",
            files=files,
            headers=headers,
            timeout=120,
            stream=True,
        )

        if response.status_code != 200:
            print(f"❌ Server error: {response.status_code}")
            print(f"   {response.text}")
            return None

        text_encoding = response.headers.get("X-Text-Encoding", "plain")
        recognized_text_raw = response.headers.get("X-Recognized-Text", "N/A")
        llm_text_raw = response.headers.get("X-LLM-Response", "N/A")

        if text_encoding == "base64-utf8" and recognized_text_raw != "N/A":
            try:
                recognized_text = base64.b64decode(recognized_text_raw).decode(
                    "utf-8"
                )
                llm_text = base64.b64decode(llm_text_raw).decode("utf-8")
            except Exception:
                recognized_text = recognized_text_raw
                llm_text = llm_text_raw
        else:
            recognized_text = recognized_text_raw
            llm_text = llm_text_raw

        is_progressive = (
            response.headers.get("X-Streaming", "") == "progressive"
        )

        print(f"   Response status: {response.status_code}")
        print(
            f"   Streaming mode: {response.headers.get('X-Streaming', 'none')}"
        )
        print(
            f"   Content-Type: {response.headers.get('Content-Type', 'unknown')}"
        )

        if cfg.use_streaming and is_progressive:
            print("   🚀 Progressive streaming mode - playing as we receive!")
            audio_path = receive_and_play_progressive(
                response, start_time, recognized_text, llm_text, cfg
            )
            return (recognized_text, llm_text, audio_path)

        first_chunk_time = None
        audio_data = b""
        bytes_received = 0
        print("   Receiving audio...")
        for chunk in response.iter_content(chunk_size=8192):
            if chunk:
                if first_chunk_time is None:
                    first_chunk_time = time.time() - start_time
                audio_data += chunk
                bytes_received += len(chunk)

        elapsed = time.time() - start_time
        print(f"✅ Response received ({elapsed:.1f}s)")
        if first_chunk_time:
            print(f"   First chunk: {first_chunk_time:.3f}s")

        fd, temp_audio = tempfile.mkstemp(suffix=".wav")
        os.close(fd)
        with open(temp_audio, "wb") as f:
            f.write(audio_data)
        print(f"   Audio saved: {bytes_received} bytes")
        return (recognized_text, llm_text, temp_audio)

    except requests.exceptions.Timeout:
        print("❌ Request timeout (>120s)")
        return None
    except Exception as e:
        print(f"❌ Error: {e}")
        traceback.print_exc()
        return None


def receive_and_play_progressive(
    response: requests.Response,
    start_time: float,
    recognized_text: str,
    llm_text: str,
    cfg: ClientConfig,
) -> Optional[str]:
    chunk_count = 0
    total_bytes = 0
    chunk_buffer = b""
    all_chunks: list = []

    try:
        print("   📥 Starting progressive audio reception...")

        audio_format = response.headers.get("X-Audio-Format", "unknown")
        streaming_mode = response.headers.get("X-Streaming", "unknown")
        print("   Response headers:")
        print(f"     X-Streaming: {streaming_mode}")
        print(f"     X-Audio-Format: {audio_format}")
        print(
            f"     Content-Type: {response.headers.get('Content-Type', 'unknown')}"
        )

        metadata_bytes = b""
        chunk_iter = response.iter_content(chunk_size=32)

        print("   Reading metadata header (32 bytes)...")
        for chunk in chunk_iter:
            if not chunk:
                print("   ⚠️  Got empty chunk, breaking")
                break
            metadata_bytes += chunk
            print(f"   Metadata bytes so far: {len(metadata_bytes)}")
            if len(metadata_bytes) >= 32:
                break

        if len(metadata_bytes) < 32:
            print(
                f"   ❌ Incomplete metadata: got {len(metadata_bytes)} bytes, need 32"
            )
            print(f"   Raw metadata: {metadata_bytes.hex()}")
            return None

        sample_rate, channels, sample_width = struct.unpack(
            "<III", metadata_bytes[:12]
        )
        format_tag = metadata_bytes[12:32].rstrip(b"\x00").decode("ascii")

        print(f"   Audio format: {format_tag}")
        print(
            f"   Sample rate: {sample_rate}Hz, Channels: {channels}, "
            f"Width: {sample_width} bytes"
        )

        print("   🔊 Starting audio playback stream...")

        audio_buffer = []
        buffer_threshold = cfg.stream_buffer_chunks
        first_chunk_time = None
        playback_started = False

        stream_kwargs = {
            "samplerate": sample_rate,
            "channels": channels,
            "dtype": "int16",
        }
        if cfg.output_device is not None:
            stream_kwargs["device"] = cfg.output_device

        with sd.OutputStream(**stream_kwargs) as stream:
            chunk_buffer = b""
            for network_chunk in response.iter_content(
                chunk_size=cfg.network_chunk_size
            ):
                if not network_chunk:
                    break

                chunk_buffer += network_chunk

                while len(chunk_buffer) >= 4:
                    chunk_size = struct.unpack("<I", chunk_buffer[:4])[0]
                    if len(chunk_buffer) < 4 + chunk_size:
                        break

                    audio_chunk = chunk_buffer[4 : 4 + chunk_size]
                    chunk_buffer = chunk_buffer[4 + chunk_size :]

                    if first_chunk_time is None:
                        first_chunk_time = time.time() - start_time
                        print(
                            f"   🚀 First audio chunk received: "
                            f"{first_chunk_time:.3f}s"
                        )

                    audio_np = np.frombuffer(audio_chunk, dtype=np.int16)
                    audio_buffer.append(audio_np)
                    all_chunks.append(audio_chunk)
                    chunk_count += 1
                    total_bytes += len(audio_chunk)

                    if (
                        len(audio_buffer) >= buffer_threshold
                        or playback_started
                    ):
                        if not playback_started:
                            print(
                                f"   ▶️  Playback started (buffered "
                                f"{len(audio_buffer)} chunks)"
                            )
                            playback_started = True

                        while audio_buffer:
                            chunk_to_play = audio_buffer.pop(0)
                            if cfg.volume_boost_db > 0:
                                gain = 10 ** (cfg.volume_boost_db / 20.0)
                                chunk_to_play = (
                                    (chunk_to_play.astype(np.float32) * gain)
                                    .clip(-32768, 32767)
                                    .astype(np.int16)
                                )
                            stream.write(chunk_to_play)

                    if chunk_count % 10 == 0:
                        elapsed = time.time() - start_time
                        print(
                            f"   📥 Received {chunk_count} chunks "
                            f"({total_bytes} bytes) - Playing live! "
                            f"({elapsed:.1f}s)"
                        )

            while audio_buffer:
                chunk_to_play = audio_buffer.pop(0)
                if cfg.volume_boost_db > 0:
                    gain = 10 ** (cfg.volume_boost_db / 20.0)
                    chunk_to_play = (
                        (chunk_to_play.astype(np.float32) * gain)
                        .clip(-32768, 32767)
                        .astype(np.int16)
                    )
                stream.write(chunk_to_play)

        elapsed = time.time() - start_time
        print("✅ Progressive streaming complete!")
        print(f"   Total chunks: {chunk_count}")
        print(f"   Total audio: {total_bytes} bytes")

        if first_chunk_time is not None:
            print(f"   First chunk: {first_chunk_time:.3f}s ⚡")
            print(f"   Total time: {elapsed:.3f}s")
            print(
                f"   🎯 Started playing ~{first_chunk_time:.1f}s earlier "
                f"than batch mode!"
            )
        else:
            print("   ⚠️  No audio chunks received!")
            print(f"   Total time: {elapsed:.3f}s")

        if all_chunks:
            fd, temp_audio = tempfile.mkstemp(suffix=".raw.pcm")
            os.close(fd)
            with open(temp_audio, "wb") as f:
                for chunk in all_chunks:
                    f.write(chunk)
            print(f"   Saved raw PCM to: {temp_audio}")
            return temp_audio
        print("   ⚠️  No audio data to save")
        return None

    except Exception as e:
        print(f"❌ Progressive playback error: {e}")
        traceback.print_exc()
        print("\nDebug info:")
        print(f"  Chunks received: {chunk_count}")
        print(f"  Bytes received: {total_bytes}")
        print(f"  Buffer size: {len(chunk_buffer)} bytes")

        if all_chunks:
            fd, temp_audio = tempfile.mkstemp(suffix=".raw.pcm")
            os.close(fd)
            with open(temp_audio, "wb") as f:
                for chunk in all_chunks:
                    f.write(chunk)
            print(f"  Saved partial audio to: {temp_audio}")
            return temp_audio
        print("  No audio data to save")
        return None


def test_connection(cfg: ClientConfig) -> bool:
    server_url = cfg.resolved_server_url()
    try:
        print(f"Testing connection to: {server_url}")
        response = requests.get(
            f"{server_url}/", timeout=10, headers=cfg.http_headers()
        )
        if response.status_code != 200:
            print(f"❌ Server returned: {response.status_code}")
            return False
        info = response.json()
        print("✅ Server connected")
        print(f"   Service: {info.get('service')}")
        print(f"   ASR: {info.get('asr')}")
        print(f"   LLM: {info.get('llm')}")
        print(f"   TTS: {info.get('tts')}")
        conn = "ngrok (internet)" if cfg.use_ngrok else "LAN (local)"
        print(f"   Connection: {conn}")
        return True
    except Exception as e:
        print(f"❌ Cannot connect to server: {e}")
        return False


def run_loop(cfg: ClientConfig) -> None:
    server_url = cfg.resolved_server_url()
    print("=" * 70)
    print(" Voice chat client (desktop / Jetson)")
    print("=" * 70)
    print()
    print(f"Profile: {cfg.profile}")
    print(
        f"Connection: {'ngrok (internet)' if cfg.use_ngrok else 'LAN (local)'}"
    )
    print(f"Server URL: {server_url}")
    print(f"Preset: {cfg.preset}")
    print(f"Recording: {cfg.record_seconds}s @ {cfg.sample_rate}Hz")
    if cfg.input_device is not None:
        print(f"Input device index: {cfg.input_device}")
    if cfg.output_device is not None:
        print(f"Output device index: {cfg.output_device}")
    pb = "sounddevice" if cfg.use_sounddevice_playback else "pydub (default)"
    print(f"Playback: {pb}")
    print(
        f"Streaming: {'🚀 ENABLED (lower latency)' if cfg.use_streaming else 'Disabled (batch mode)'}"
    )
    if cfg.volume_boost_db > 0:
        print(f"Volume Boost: +{cfg.volume_boost_db}dB")
    print()

    print("Testing connection to server...")
    if not test_connection(cfg):
        print()
        print("❌ Failed to connect to server!")
        return

    print()
    print("=" * 70)
    print(" Ready! Press Enter to record, or 'q' to quit")
    print("=" * 70)
    print()

    while True:
        try:
            user_input = (
                input("Press Enter to record (or 'q' to quit): ")
                .strip()
                .lower()
            )

            if user_input in ("q", "quit"):
                print("Goodbye!")
                break

            print()
            print("-" * 70)

            wav_bytes = record_to_wav_bytes(cfg)
            result = send_audio_get_voice(wav_bytes, cfg)

            if not result:
                print("❌ Failed to process audio")
                print()
                continue

            recognized_text, llm_text, audio_path = result

            print()
            print("Results:")
            print("-" * 70)
            print(f'🎤 You said: "{recognized_text}"')
            print()
            print(f"🤖 [{cfg.preset}] reply (with markup):")
            print(f"   {llm_text}")
            print("-" * 70)
            print()

            if audio_path:
                progressive_done = cfg.use_streaming and audio_path.endswith(
                    ".raw.pcm"
                )
                if not progressive_done:
                    if cfg.use_sounddevice_playback:
                        play_audio_sounddevice(audio_path, cfg)
                    else:
                        play_audio_pydub(audio_path, cfg)
                else:
                    print("✅ Audio already played via progressive streaming!")

                try:
                    os.unlink(audio_path)
                except OSError:
                    pass
            print()

        except KeyboardInterrupt:
            print("\n\nKeyboard interrupt - exiting")
            break
        except Exception as e:
            print(f"❌ Error: {e}")
            print()


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Voice client: record → server ASR/LLM/TTS → play reply.",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    p.add_argument(
        "--profile",
        choices=("auto", "desktop", "jetson"),
        default="auto",
        help="auto: Jetson if Linux aarch64/arm64, else desktop",
    )
    p.add_argument(
        "--preset",
        type=str,
        default="pika",
        help="Character preset name (sent as X-Preset header)",
    )
    p.add_argument(
        "--server",
        type=str,
        default="",
        metavar="URL",
        help="Full base URL (overrides --ngrok / LAN)",
    )
    p.add_argument(
        "--ngrok",
        action="store_true",
        help="Use NGROK_URL (see config) instead of LAN",
    )
    p.add_argument(
        "--lan",
        action="store_true",
        help="Use http://LAPTOP_IP:8080",
    )
    p.add_argument(
        "--laptop-ip",
        type=str,
        default="192.168.1.100",
        help="Used with --lan",
    )
    p.add_argument(
        "--ngrok-url",
        type=str,
        default="",
        help="Override ngrok URL",
    )
    p.add_argument(
        "--list-devices",
        action="store_true",
        help="Print sounddevice devices and exit",
    )
    p.add_argument(
        "--input-device",
        type=int,
        default=None,
        metavar="N",
        help="sounddevice input device index (default: system default)",
    )
    p.add_argument(
        "--output-device",
        type=int,
        default=None,
        metavar="N",
        help="sounddevice output device index for streaming/USB playback",
    )
    p.add_argument(
        "--record-seconds",
        type=float,
        default=None,
        help="Recording duration",
    )
    p.add_argument(
        "--volume-boost",
        type=float,
        default=None,
        help="Gain in dB",
    )
    p.add_argument(
        "--sounddevice-playback",
        action="store_true",
        help="Use sounddevice+scipy for batch WAV playback (optional USB)",
    )
    p.add_argument(
        "--no-stream",
        action="store_true",
        help="Disable progressive streaming (batch download)",
    )
    p.add_argument(
        "--stream-buffer",
        type=int,
        default=None,
        help="Chunks to buffer before playback (streaming)",
    )
    p.add_argument(
        "--network-chunk",
        type=int,
        default=None,
        help="Bytes per HTTP read (streaming)",
    )
    return p


def main(argv: Optional[list] = None) -> None:
    args = build_arg_parser().parse_args(argv)

    if args.list_devices:
        print_audio_devices()
        return

    if args.ngrok and args.lan:
        print("Use only one of --ngrok or --lan", file=sys.stderr)
        sys.exit(2)

    cfg = _config_from_args(args)

    run_loop(cfg)


if __name__ == "__main__":
    main()
