#!/usr/bin/env python3
"""
Audio Client for Jetson Nano - Receives VOICE responses from server
Records audio, sends to laptop server, receives and plays voice response
"""

import sounddevice as sd
import numpy as np
from pydub import AudioSegment
from pydub.playback import play
import requests
import json
import time
import sys
import tempfile
import os

# ============================================================================
# CONFIGURATION
# ============================================================================

# Server connection
USE_NGROK = True
LAPTOP_IP = "192.168.1.100"
SERVER_URL_LAN = f"http://{LAPTOP_IP}:8080"
NGROK_URL = "https://libidinally-multimetallic-zayden.ngrok-free.dev"
SERVER_URL = NGROK_URL if USE_NGROK else SERVER_URL_LAN

# Recording Configuration
RECORD_SECONDS = 4
SAMPLE_RATE = 16000
CHANNELS = 1

# Audio playback configuration
USE_SOUNDDEVICE_PLAYBACK = False  # Set True to use sounddevice
USB_AUDIO_DEVICE = 11  # Your USB device ID (if using sounddevice)
VOLUME_BOOST_DB = 10  # Increase volume by 10dB (adjust as needed: 0-20)

# Performance options
USE_STREAMING = True  # Use streaming endpoint for lower latency
STREAM_BUFFER_CHUNKS = 1  # Number of chunks to buffer before playing (1 = immediate, 4 = smoother)
NETWORK_CHUNK_SIZE = 1024  # Bytes per network read (smaller = lower latency, 512-4096 recommended)

# ============================================================================
# Recording Function
# ============================================================================


def record_to_wav_bytes(duration=RECORD_SECONDS,
                        samplerate=SAMPLE_RATE,
                        channels=CHANNELS):
    """Record audio from microphone and return WAV bytes"""
    print(f"🎤 Recording for {duration} seconds... speak now!")

    recording = sd.rec(int(duration * samplerate),
                       samplerate=samplerate,
                       channels=channels,
                       dtype='int16')
    sd.wait()
    print("✅ Recording complete")

    # Convert to WAV bytes
    audio_np = np.asarray(recording).astype(np.int16)
    seg = AudioSegment(audio_np.tobytes(),
                       frame_rate=samplerate,
                       sample_width=2,
                       channels=channels)

    # Export to WAV bytes
    wav_bytes = seg.export(format="wav").read()
    print(f"   Audio size: {len(wav_bytes)} bytes")

    return wav_bytes


# ============================================================================
# Playback Functions
# ============================================================================


def play_audio_pydub(audio_path):
    """Play audio using pydub (simple, works everywhere)"""
    try:
        print(f"🔊 Playing audio...")
        audio = AudioSegment.from_wav(audio_path)

        # Boost volume if configured
        if VOLUME_BOOST_DB > 0:
            audio = audio + VOLUME_BOOST_DB
            print(f"   Volume boosted by {VOLUME_BOOST_DB}dB")

        play(audio)
        print("✅ Playback complete")
    except Exception as e:
        print(f"❌ Playback error: {e}")


def play_audio_sounddevice(audio_path):
    """Play audio using sounddevice (USB device support)"""
    try:
        import soundfile as sf
        from scipy.signal import resample_poly

        # Read audio
        data, orig_sr = sf.read(audio_path)
        data = np.array(data, dtype=np.float32).flatten()

        # Boost volume (multiply by gain factor)
        if VOLUME_BOOST_DB > 0:
            gain = 10**(VOLUME_BOOST_DB / 20.0)  # Convert dB to linear gain
            data = data * gain
            # Prevent clipping
            data = np.clip(data, -1.0, 1.0)
            print(f"   Volume boosted by {VOLUME_BOOST_DB}dB")

        # Resample if needed
        target_sr = 48000
        if orig_sr != target_sr:
            data = resample_poly(data, target_sr, orig_sr)

        # Convert to stereo
        if data.ndim == 1:
            data = np.stack([data, data], axis=-1)

        # Play
        print(f"🔊 Playing audio (device {USB_AUDIO_DEVICE})...")
        sd.default.device = USB_AUDIO_DEVICE
        sd.play(data, target_sr)
        sd.wait()
        print("✅ Playback complete")
    except Exception as e:
        print(f"❌ Playback error: {e}")
        # Fallback to pydub
        play_audio_pydub(audio_path)


# ============================================================================
# Network Functions
# ============================================================================


def send_audio_get_voice(audio_bytes):
    """
    Send audio, get VOICE response with TRUE PROGRESSIVE STREAMING
    Receives and plays audio chunks as they're generated on the server!
    Returns: (recognized_text, llm_text, audio_path) or None
    """
    import struct

    try:
        print(f"📡 Sending audio to server...")
        print(f"   URL: {SERVER_URL}")
        print(
            f"   Mode: {'🚀 Progressive Streaming' if USE_STREAMING else 'Batch'}"
        )

        # Prepare file upload
        files = {'file': ('audio.wav', audio_bytes, 'audio/wav')}

        # Headers for ngrok compatibility
        headers = {
            "ngrok-skip-browser-warning": "69420",
            "User-Agent": "Mozilla/5.0 (X11; Linux aarch64) AppleWebKit/537.36"
        }

        # Choose endpoint
        endpoint = "/process_audio_with_voice_stream" if USE_STREAMING else "/process_audio_with_voice"

        # Send to server
        start_time = time.time()
        response = requests.post(
            f"{SERVER_URL}{endpoint}",
            files=files,
            headers=headers,
            timeout=120,
            stream=True  # Always enable streaming for progressive mode
        )

        if response.status_code == 200:
            # Get text from headers (decode base64 if Chinese)
            import base64

            text_encoding = response.headers.get('X-Text-Encoding', 'plain')
            recognized_text_raw = response.headers.get('X-Recognized-Text',
                                                       'N/A')
            llm_text_raw = response.headers.get('X-LLM-Response', 'N/A')

            # Decode if base64-encoded
            if text_encoding == 'base64-utf8' and recognized_text_raw != 'N/A':
                try:
                    recognized_text = base64.b64decode(
                        recognized_text_raw).decode('utf-8')
                    llm_text = base64.b64decode(llm_text_raw).decode('utf-8')
                except:
                    recognized_text = recognized_text_raw
                    llm_text = llm_text_raw
            else:
                recognized_text = recognized_text_raw
                llm_text = llm_text_raw

            is_progressive = response.headers.get('X-Streaming',
                                                  '') == 'progressive'

            print(f"   Response status: {response.status_code}")
            print(
                f"   Streaming mode: {response.headers.get('X-Streaming', 'none')}"
            )
            print(
                f"   Content-Type: {response.headers.get('Content-Type', 'unknown')}"
            )

            if USE_STREAMING and is_progressive:
                # TRUE PROGRESSIVE STREAMING - Play as we receive!
                print(
                    "   🚀 Progressive streaming mode - playing as we receive!")

                audio_path = receive_and_play_progressive(
                    response, start_time, recognized_text, llm_text)

                return (recognized_text, llm_text, audio_path)
            else:
                # BATCH MODE - Receive all, then play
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

                # Save to temp file
                temp_audio = tempfile.mktemp(suffix='.wav')
                with open(temp_audio, 'wb') as f:
                    f.write(audio_data)

                print(f"   Audio saved: {bytes_received} bytes")

                return (recognized_text, llm_text, temp_audio)
        else:
            print(f"❌ Server error: {response.status_code}")
            print(f"   {response.text}")
            return None

    except requests.exceptions.Timeout:
        print("❌ Request timeout (>120s)")
        return None

    except Exception as e:
        print(f"❌ Error: {e}")
        import traceback
        traceback.print_exc()
        return None


def receive_and_play_progressive(response, start_time, recognized_text,
                                 llm_text):
    """
    Receive raw PCM chunks and play them progressively as they arrive!
    This achieves true pipeline parallelism: generation → network → playback
    """
    import struct
    import io

    try:
        print("   📥 Starting progressive audio reception...")

        # Debug: Check response headers
        audio_format = response.headers.get('X-Audio-Format', 'unknown')
        streaming_mode = response.headers.get('X-Streaming', 'unknown')
        print(f"   Response headers:")
        print(f"     X-Streaming: {streaming_mode}")
        print(f"     X-Audio-Format: {audio_format}")
        print(
            f"     Content-Type: {response.headers.get('Content-Type', 'unknown')}"
        )

        # Read metadata header (32 bytes)
        metadata_bytes = b""
        chunk_iter = response.iter_content(chunk_size=32)

        print(f"   Reading metadata header (32 bytes)...")
        try:
            for chunk in chunk_iter:
                if not chunk:
                    print(f"   ⚠️  Got empty chunk, breaking")
                    break
                metadata_bytes += chunk
                print(f"   Metadata bytes so far: {len(metadata_bytes)}")
                if len(metadata_bytes) >= 32:
                    break
        except Exception as e:
            print(f"   ❌ Error reading metadata: {e}")
            return None

        if len(metadata_bytes) < 32:
            print(
                f"   ❌ Incomplete metadata: got {len(metadata_bytes)} bytes, need 32"
            )
            print(f"   Raw metadata: {metadata_bytes.hex()}")
            return None

        # Parse audio format
        sample_rate, channels, sample_width = struct.unpack(
            '<III', metadata_bytes[:12])
        format_tag = metadata_bytes[12:32].rstrip(b'\x00').decode('ascii')

        print(f"   Audio format: {format_tag}")
        print(
            f"   Sample rate: {sample_rate}Hz, Channels: {channels}, Width: {sample_width} bytes"
        )

        # Initialize audio playback using sounddevice (for streaming)
        import sounddevice as sd
        import numpy as np

        # Create output stream
        print("   🔊 Starting audio playback stream...")

        # Collect chunks for later saving
        all_chunks = []
        chunk_count = 0
        total_bytes = 0
        first_chunk_time = None
        playback_started = False

        # Create a buffer for smooth playback
        audio_buffer = []
        buffer_threshold = STREAM_BUFFER_CHUNKS  # Configurable: 1 = immediate, 4 = smoother

        # Start playback stream
        with sd.OutputStream(samplerate=sample_rate,
                             channels=channels,
                             dtype='int16') as stream:

            # Read chunks from network
            chunk_buffer = b""
            for network_chunk in response.iter_content(
                    chunk_size=NETWORK_CHUNK_SIZE):
                if not network_chunk:
                    break

                chunk_buffer += network_chunk

                # Process complete audio chunks (size header + data)
                while len(chunk_buffer) >= 4:
                    # Read chunk size
                    chunk_size = struct.unpack('<I', chunk_buffer[:4])[0]

                    # Check if we have the complete chunk
                    if len(chunk_buffer) < 4 + chunk_size:
                        break  # Wait for more data

                    # Extract audio chunk
                    audio_chunk = chunk_buffer[4:4 + chunk_size]
                    chunk_buffer = chunk_buffer[4 + chunk_size:]

                    if first_chunk_time is None:
                        first_chunk_time = time.time() - start_time
                        print(
                            f"   🚀 First audio chunk received: {first_chunk_time:.3f}s"
                        )

                    # Convert bytes to numpy array
                    audio_np = np.frombuffer(audio_chunk, dtype=np.int16)

                    # Add to buffer
                    audio_buffer.append(audio_np)
                    all_chunks.append(audio_chunk)
                    chunk_count += 1
                    total_bytes += len(audio_chunk)

                    # Start playing when we have enough chunks
                    if len(audio_buffer
                          ) >= buffer_threshold or playback_started:
                        if not playback_started:
                            print(
                                f"   ▶️  Playback started (buffered {len(audio_buffer)} chunks)"
                            )
                            playback_started = True

                        # Play buffered chunks
                        while audio_buffer:
                            chunk_to_play = audio_buffer.pop(0)
                            # Apply volume boost
                            if VOLUME_BOOST_DB > 0:
                                gain = 10**(VOLUME_BOOST_DB / 20.0)
                                chunk_to_play = (
                                    chunk_to_play.astype(np.float32) *
                                    gain).clip(-32768, 32767).astype(np.int16)
                            stream.write(chunk_to_play)

                    # Progress update
                    if chunk_count % 10 == 0:
                        elapsed = time.time() - start_time
                        print(
                            f"   📥 Received {chunk_count} chunks ({total_bytes} bytes) - Playing live! ({elapsed:.1f}s)"
                        )

            # Play remaining buffered chunks
            while audio_buffer:
                chunk_to_play = audio_buffer.pop(0)
                if VOLUME_BOOST_DB > 0:
                    gain = 10**(VOLUME_BOOST_DB / 20.0)
                    chunk_to_play = (chunk_to_play.astype(np.float32) *
                                     gain).clip(-32768, 32767).astype(np.int16)
                stream.write(chunk_to_play)

        elapsed = time.time() - start_time
        print(f"✅ Progressive streaming complete!")
        print(f"   Total chunks: {chunk_count}")
        print(f"   Total audio: {total_bytes} bytes")

        if first_chunk_time is not None:
            print(f"   First chunk: {first_chunk_time:.3f}s ⚡")
            print(f"   Total time: {elapsed:.3f}s")
            print(
                f"   🎯 Started playing ~{first_chunk_time:.1f}s earlier than batch mode!"
            )
        else:
            print(f"   ⚠️  No audio chunks received!")
            print(f"   Total time: {elapsed:.3f}s")

        # Save to temp file for reference
        if all_chunks:
            temp_audio = tempfile.mktemp(suffix='.raw.pcm')
            with open(temp_audio, 'wb') as f:
                for chunk in all_chunks:
                    f.write(chunk)
            print(f"   Saved raw PCM to: {temp_audio}")
            return temp_audio
        else:
            print(f"   ⚠️  No audio data to save")
            return None

    except Exception as e:
        print(f"❌ Progressive playback error: {e}")
        import traceback
        traceback.print_exc()

        # Debug info
        print(f"\nDebug info:")
        print(f"  Chunks received: {chunk_count}")
        print(f"  Bytes received: {total_bytes}")
        print(f"  Buffer size: {len(chunk_buffer)} bytes")

        # Fallback: save what we have
        if all_chunks:
            temp_audio = tempfile.mktemp(suffix='.raw.pcm')
            with open(temp_audio, 'wb') as f:
                for chunk in all_chunks:
                    f.write(chunk)
            print(f"  Saved partial audio to: {temp_audio}")
            return temp_audio
        else:
            print(f"  No audio data to save")
            return None


def test_connection():
    """Test connection to server"""
    try:
        print(f"Testing connection to: {SERVER_URL}")

        headers = {
            "ngrok-skip-browser-warning": "69420",
            "User-Agent": "Mozilla/5.0 (X11; Linux aarch64) AppleWebKit/537.36"
        }

        response = requests.get(f"{SERVER_URL}/", timeout=10, headers=headers)
        if response.status_code == 200:
            info = response.json()
            print("✅ Server connected")
            print(f"   Service: {info.get('service')}")
            print(f"   ASR: {info.get('asr')}")
            print(f"   LLM: {info.get('llm')}")
            print(f"   TTS: {info.get('tts')}")
            print(
                f"   Connection: {'ngrok (internet)' if USE_NGROK else 'LAN (local)'}"
            )
            return True
        else:
            print(f"❌ Server returned: {response.status_code}")
            return False
    except Exception as e:
        print(f"❌ Cannot connect to server: {e}")
        return False


# ============================================================================
# Main Loop
# ============================================================================


def main():
    print("=" * 70)
    print(" Jetson Audio Client - WITH VOICE RESPONSES")
    print("=" * 70)
    print()
    print(
        f"Connection mode: {'ngrok (internet)' if USE_NGROK else 'LAN (local)'}"
    )
    print(f"Server URL: {SERVER_URL}")
    print(f"Recording: {RECORD_SECONDS}s @ {SAMPLE_RATE}Hz")
    print(
        f"Playback: {'sounddevice (USB)' if USE_SOUNDDEVICE_PLAYBACK else 'pydub (default)'}"
    )
    print(
        f"Streaming: {'🚀 ENABLED (lower latency)' if USE_STREAMING else 'Disabled (batch mode)'}"
    )
    if VOLUME_BOOST_DB > 0:
        print(f"Volume Boost: +{VOLUME_BOOST_DB}dB")
    print()

    # Test connection
    print("Testing connection to server...")
    if not test_connection():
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
            # Wait for user
            user_input = input(
                "Press Enter to record (or 'q' to quit): ").strip().lower()

            if user_input == 'q' or user_input == 'quit':
                print("Goodbye!")
                break

            print()
            print("-" * 70)

            # Record audio
            wav_bytes = record_to_wav_bytes()

            # Send to server and get voice response
            result = send_audio_get_voice(wav_bytes)

            if result:
                recognized_text, llm_text, audio_path = result

                print()
                print("Results:")
                print("-" * 70)
                print(f"🎤 You said: \"{recognized_text}\"")
                print()
                print(f"🤖 Bot reply: \"{llm_text}\"")
                print("-" * 70)
                print()

                # If progressive streaming, audio is already played!
                if not (USE_STREAMING and audio_path.endswith('.raw.pcm')):
                    # Play voice response (batch mode)
                    if USE_SOUNDDEVICE_PLAYBACK:
                        play_audio_sounddevice(audio_path)
                    else:
                        play_audio_pydub(audio_path)
                else:
                    print("✅ Audio already played via progressive streaming!")

                # Clean up temp file
                try:
                    os.unlink(audio_path)
                except:
                    pass
            else:
                print("❌ Failed to process audio")

            print()

        except KeyboardInterrupt:
            print("\n\nKeyboard interrupt - exiting")
            break

        except Exception as e:
            print(f"❌ Error: {e}")
            print()


if __name__ == "__main__":
    main()
