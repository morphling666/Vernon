#!/usr/bin/env python3
"""
Audio Processing Server for Jetson Nano
Runs on laptop - receives audio bytes, does ASR + LLM + TTS, returns audio
"""

from fastapi import FastAPI, File, UploadFile, HTTPException, Request
from fastapi.responses import (
    JSONResponse,
    FileResponse,
    Response,
    StreamingResponse,
)
import uvicorn
import io
import re
import wave
import requests
import json
import os
import tempfile

dir_path = os.path.dirname(os.path.abspath(__file__))

# Set the path to your manually downloaded resource files
# Note: Do this BEFORE importing genie_tts
# os.environ["GENIE_DATA_DIR"] = (
#     r"C:\Users\12825\.cache\huggingface\hub\models--High-Logic--Genie\snapshots\52b17272e0b7032415e85ad37b551db2386b1810\GenieData"
# )

# The library will now load resources from the specified directory

# For ASR - choose one:
# Option 1: Vosk (offline, fast)
try:
    from vosk import Model, KaldiRecognizer

    VOSK_AVAILABLE = True
    print("✅ Vosk available for ASR")
except ImportError:
    VOSK_AVAILABLE = False
    print("⚠️  Vosk not available, install: pip install vosk")

# Option 2: Whisper (online/offline, high quality)
try:
    import whisper

    WHISPER_AVAILABLE = True
    print("✅ Whisper available for ASR")
except ImportError:
    WHISPER_AVAILABLE = False
    print("⚠️  Whisper not available, install: pip install openai-whisper")

# Option 3: Paraformer (best for Chinese!)
try:
    from funasr import AutoModel

    PARAFORMER_AVAILABLE = True
    print("✅ Paraformer available for ASR")
except ImportError:
    PARAFORMER_AVAILABLE = False
    print("⚠️  Paraformer not available, install: pip install funasr")

# For TTS - Genie
try:
    import genie_tts as genie
    import soundfile as sf

    GENIE_AVAILABLE = True
    print("✅ Genie TTS available")
except ImportError:
    GENIE_AVAILABLE = False
    print(
        "⚠️  Genie TTS not available, install: pip install genie-tts soundfile"
    )

# ============================================================================
# CONFIGURATION
# ============================================================================

# LLM Configuration — DashScope (Alibaba Cloud Qwen API, OpenAI-compatible)
LLM_BASE_URL = "https://dashscope.aliyuncs.com/compatible-mode/v1"
LLM_API_KEY = os.environ.get(
    "DASHSCOPE_API_KEY", "sk-d9dc61f58acd4392a13706abb8eb84ad"
)
LLM_MODEL = "qwen-plus"

# ASR Configuration
USE_PARAFORMER = True  # Best for Chinese! Set to False to use Vosk/Whisper
USE_VOSK = False  # Set to True if not using Paraformer
VOSK_MODEL_PATH = "models/vosk-model-small-cn-0.22"  # Chinese model

# Paraformer model (auto-downloads on first run)
PARAFORMER_MODEL = "paraformer-zh"  # or "iic/speech_paraformer-large_asr_nat-zh-cn-16k-common-vocab8404-pytorch"

# TTS Configuration
ENABLE_TTS = True  # Set to False to return text only (no audio)

# CHARACTER_NAME = 'misono_mika'
# CHARACTER_LANGUAGE = 'jp'  # Language code: 'en', 'zh', 'jp', etc.
# # Path to Hubert model (required by Genie TTS)
# HUBERT_MODEL_PATH = r'D:\project\Vernon\frontend\python\examples\robot\genie\chinese-hubert-base.onnx'
# # Path to character model directory
# CHARACTER_MODEL_DIR = r'D:\project\Vernon\frontend\python\examples\robot\genie\character_model\misono_mika'
# # Reference audio settings
# REFERENCE_AUDIO_PATH = r'D:\project\Vernon\frontend\python\examples\robot\genie\character_model\misono_mika\prompt.wav'
# REFERENCE_AUDIO_TEXT = "私も昔、これと似たようなの持ってたなぁ…。"

CHARACTER_NAME = "feibi"
CHARACTER_LANGUAGE = "zh"  # Language code: 'en', 'zh', 'jp', etc.
HUBERT_MODEL_PATH = os.path.join(
    dir_path, "chinese-hubert-base\\chinese-hubert-base.onnx"
)

CHARACTER_MODEL_DIR = os.path.join(dir_path, "feibi\\tts_models")
REFERENCE_AUDIO_PATH = os.path.join(
    dir_path, "feibi\\prompt_wav\\zh_vo_Main_Linaxita_2_1_10_26.wav"
)
REFERENCE_AUDIO_TEXT = "在此之前，请您务必继续享受旅居拉古那的时光。"
print(
    f"HUBERT_MODEL_PATH={HUBERT_MODEL_PATH}\n, CHARACTER_MODEL_DIR={CHARACTER_MODEL_DIR}\n, REFERENCE_AUDIO_PATH={REFERENCE_AUDIO_PATH}\n"
)
# CHARACTER_NAME = 'thirtyseven'
# CHARACTER_LANGUAGE = 'en'  # Language code: 'en', 'zh', 'jp', etc.
# HUBERT_MODEL_PATH = r'D:\project\Vernon\frontend\python\examples\robot\genie\chinese-hubert-base.onnx'
# CHARACTER_MODEL_DIR = r'D:\project\Vernon\frontend\python\examples\robot\genie\character_model\thirtyseven\tts_models'
# REFERENCE_AUDIO_PATH = r'D:\project\Vernon\frontend\python\examples\robot\genie\character_model\thirtyseven\prompt_wav\En_play_hero3066_mainvoc_6.wav'
# REFERENCE_AUDIO_TEXT = "Urrrrgh, I will not take another step closer to that table unless those brown bean juice drinkers leave first!"

# TTS Output Directory
TTS_OUTPUT_DIR = os.path.join(dir_path, "test", "tts_output")

# Server Configuration
HOST = "0.0.0.0"  # Listen on all interfaces
PORT = 8080

# Character personality presets: one .txt file per preset in presets/ folder.
# Filename (without extension) = preset name, file content = system prompt.
PRESETS_DIR = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "presets"
)
DEFAULT_PRESET_NAME = "pika"

# ============================================================================
# Preset loading
# ============================================================================

_presets_cache = None


def load_presets():
    global _presets_cache
    if _presets_cache is not None:
        return _presets_cache
    _presets_cache = {}
    if os.path.isdir(PRESETS_DIR):
        try:
            for fn in os.listdir(PRESETS_DIR):
                base, ext = os.path.splitext(fn)
                if not base or ext.lower() not in (".txt", ".json"):
                    continue
                path = os.path.join(PRESETS_DIR, fn)
                if not os.path.isfile(path):
                    continue
                with open(path, "r", encoding="utf-8") as f:
                    _presets_cache[base] = f.read().strip()
            if _presets_cache:
                print(
                    f"✅ Loaded {len(_presets_cache)} presets: {list(_presets_cache.keys())}"
                )
        except Exception as e:
            print(f"⚠️  Could not load presets from {PRESETS_DIR}: {e}")
    return _presets_cache


def get_system_prompt(preset_name: str = None) -> str:
    presets = load_presets()
    name = preset_name or DEFAULT_PRESET_NAME
    if name in presets:
        return presets[name]
    if presets:
        first = next(iter(presets))
        print(f"   Preset '{name}' not found, using '{first}'")
        return presets[first]
    return "You are a helpful assistant. Reply in Chinese."


# ============================================================================
# Markup stripping (so TTS only speaks clean text, not 【无语】【40%】 etc.)
# ============================================================================


def strip_markup(text: str) -> str:
    if not text or not text.strip():
        return text
    cleaned = text
    cleaned = re.sub(r"【[^】]+】【\d+(?:\.\d+)?%】", "", cleaned)
    cleaned = re.sub(r"【动作[:：][^】]+】", "", cleaned)
    cleaned = re.sub(r"\([^)]*Param\w+[^)]*\)", "", cleaned)
    cleaned = re.sub(r"\s+", " ", cleaned).strip()
    return cleaned or text.strip()


# ============================================================================
# Initialize ASR
# ============================================================================

vosk_model = None
whisper_model = None
paraformer_model = None
tts_initialized = False

# Initialize Paraformer (best for Chinese)
if USE_PARAFORMER and PARAFORMER_AVAILABLE:
    try:
        print(f"Loading Paraformer model ({PARAFORMER_MODEL})...")
        print(
            "   (This will auto-download on first run - may take a few minutes)"
        )
        paraformer_model = AutoModel(model=PARAFORMER_MODEL, device="cpu")
        print("✅ Paraformer model loaded")
    except Exception as e:
        print(f"❌ Failed to load Paraformer model: {e}")
        print("   Falling back to Vosk...")
        USE_PARAFORMER = False

if not USE_PARAFORMER and USE_VOSK and VOSK_AVAILABLE:
    try:
        print(f"Loading Vosk model from {VOSK_MODEL_PATH}...")
        vosk_model = Model(VOSK_MODEL_PATH)
        print("✅ Vosk model loaded")
    except Exception as e:
        print(f"❌ Failed to load Vosk model: {e}")
        print("   Download from: https://alphacephei.com/vosk/models")
        USE_VOSK = False

if not USE_PARAFORMER and not USE_VOSK and WHISPER_AVAILABLE:
    print("Loading Whisper model (this may take a while)...")
    whisper_model = whisper.load_model("base")
    print("✅ Whisper model loaded")

# Initialize TTS
if ENABLE_TTS and GENIE_AVAILABLE:
    try:
        print(f"Initializing Genie TTS ({CHARACTER_NAME})...")

        # Set environment variable for Hubert model
        os.environ["HUBERT_MODEL_PATH"] = HUBERT_MODEL_PATH

        # Load character model
        print(f"   Loading character model from {CHARACTER_MODEL_DIR}...")
        genie.load_character(
            character_name=CHARACTER_NAME,
            onnx_model_dir=CHARACTER_MODEL_DIR,
            language=CHARACTER_LANGUAGE,
        )
        # language=CHARACTER_LANGUAGE,

        # Set reference audio
        print("   Setting reference audio...")
        genie.set_reference_audio(
            character_name=CHARACTER_NAME,
            audio_path=REFERENCE_AUDIO_PATH,
            audio_text=REFERENCE_AUDIO_TEXT,
        )

        # Ensure output directory exists
        os.makedirs(TTS_OUTPUT_DIR, exist_ok=True)

        tts_initialized = True
        print(f"✅ TTS initialized: {CHARACTER_NAME}")
    except Exception as e:
        print(f"❌ Failed to initialize TTS: {e}")
        print("   Will return text only")
        ENABLE_TTS = False

# ============================================================================
# ASR Functions
# ============================================================================


def asr_paraformer(audio_bytes):
    """Speech to text using Paraformer (excellent for Chinese!)"""
    if not paraformer_model:
        raise Exception("Paraformer model not loaded")

    # Save audio to temp file
    import tempfile

    with tempfile.NamedTemporaryFile(suffix=".wav", delete=False) as f:
        f.write(audio_bytes)
        temp_path = f.name

    try:
        # Run inference
        result = paraformer_model.generate(input=temp_path)

        # Extract text from result
        if result and len(result) > 0:
            text = result[0].get("text", "")
        else:
            text = ""

        return text
    finally:
        # Clean up temp file
        os.unlink(temp_path)


def asr_vosk(audio_bytes):
    """Speech to text using Vosk (fast, offline)"""
    if not vosk_model:
        raise Exception("Vosk model not loaded")

    # Parse WAV file
    wf = wave.open(io.BytesIO(audio_bytes), "rb")

    # Check format
    if (
        wf.getnchannels() != 1
        or wf.getsampwidth() != 2
        or wf.getframerate() not in [8000, 16000, 32000, 44100, 48000]
    ):
        raise Exception(
            f"Unsupported audio format: channels={wf.getnchannels()}, width={wf.getsampwidth()}, rate={wf.getframerate()}"
        )

    # Create recognizer
    rec = KaldiRecognizer(vosk_model, wf.getframerate())
    rec.SetWords(True)

    # Process audio
    while True:
        data = wf.readframes(4000)
        if len(data) == 0:
            break
        rec.AcceptWaveform(data)

    # Get final result
    result = json.loads(rec.FinalResult())
    text = result.get("text", "")

    return text


def asr_whisper(audio_bytes):
    """Speech to text using Whisper (slower, high quality)"""
    if not whisper_model:
        raise Exception("Whisper model not loaded")

    # Save audio to temp file (Whisper needs file path)
    import tempfile

    with tempfile.NamedTemporaryFile(suffix=".wav", delete=False) as f:
        f.write(audio_bytes)
        temp_path = f.name

    # Transcribe
    result = whisper_model.transcribe(temp_path)

    # Clean up
    import os

    os.unlink(temp_path)

    return result["text"]


def asr_from_audio_bytes(audio_bytes):
    """Main ASR function - routes to appropriate engine"""
    if USE_PARAFORMER:
        return asr_paraformer(audio_bytes)
    elif USE_VOSK:
        return asr_vosk(audio_bytes)
    else:
        return asr_whisper(audio_bytes)


# ============================================================================
# LLM Functions
# ============================================================================


def call_llm(text, system_prompt=None):
    """Call cloud Qwen (DashScope) via OpenAI-compatible API."""
    if system_prompt is None:
        system_prompt = get_system_prompt()
    try:
        response = requests.post(
            f"{LLM_BASE_URL}/chat/completions",
            headers={
                "Authorization": f"Bearer {LLM_API_KEY}",
                "Content-Type": "application/json",
            },
            json={
                "model": LLM_MODEL,
                "messages": [
                    {"role": "system", "content": system_prompt},
                    {"role": "user", "content": text},
                ],
                "stream": False,
            },
            timeout=60,
        )

        if response.status_code == 200:
            result = response.json()
            return result["choices"][0]["message"]["content"]
        else:
            print(f"   LLM API error body: {response.text}")
            return f"LLM Error: {response.status_code}"

    except Exception as e:
        return f"LLM Error: {str(e)}"


# ============================================================================
# TTS Functions
# ============================================================================


async def text_to_speech(text):
    """
    Convert text to speech using Genie TTS
    Returns: bytes of WAV audio (in-memory, no disk I/O!)
    """
    import time
    import io
    import wave

    if not tts_initialized:
        raise Exception("TTS not initialized")

    try:
        print(f"   Generating TTS audio (streaming)...")
        start_gen = time.time()

        # Collect all audio chunks from async generator
        audio_chunks = []

        # Directly await the async generator (we're already in async context)
        async for chunk in genie.tts_async(
            character_name=CHARACTER_NAME,
            text=text,
            play=False,
            split_sentence=True,
            save_path=None,  # No file saving!
        ):
            audio_chunks.append(chunk)

        gen_time = time.time() - start_gen
        print(f"   TTS generation: {gen_time:.3f}s (streaming, no disk I/O)")

        # Combine all chunks into single WAV file
        start_combine = time.time()

        # Convert raw audio bytes to WAV format
        wav_buffer = io.BytesIO()
        with wave.open(wav_buffer, "wb") as wav_file:
            wav_file.setnchannels(1)  # Mono
            wav_file.setsampwidth(2)  # 16-bit
            wav_file.setframerate(32000)  # Genie uses 32kHz

            # Write all chunks
            for chunk in audio_chunks:
                wav_file.writeframes(chunk)

        audio_bytes = wav_buffer.getvalue()
        combine_time = time.time() - start_combine
        print(f"   WAV packaging: {combine_time:.3f}s")
        print(f"   Total audio: {len(audio_bytes)} bytes")

        return audio_bytes

    except Exception as e:
        print(f"   ❌ TTS Error: {e}")
        import traceback

        traceback.print_exc()
        raise


# ============================================================================
# FastAPI Server
# ============================================================================

app = FastAPI(title="Audio Processing Server")


@app.get("/")
def root():
    """Health check"""
    # Determine ASR engine
    if USE_PARAFORMER:
        asr_engine = "paraformer"
    elif USE_VOSK:
        asr_engine = "vosk"
    else:
        asr_engine = "whisper"

    return {
        "status": "ok",
        "service": "Audio Processing Server",
        "asr": asr_engine,
        "llm": LLM_MODEL,
        "tts": f"{CHARACTER_NAME} (genie)" if tts_initialized else "disabled",
        "preset": DEFAULT_PRESET_NAME,
    }


@app.post("/process_audio_with_voice")
async def process_audio_with_voice(
    request: Request, file: UploadFile = File(...)
):
    """
    Receive audio file, do ASR + LLM + TTS, return audio.
    Optional header X-Preset: personality name (e.g. pika, Doro).
    Returns: WAV body (speech only, markup stripped) + X-LLM-Response header (full text with markup).
    """
    import time

    try:
        preset_name = request.headers.get("X-Preset", "").strip() or None
        system_prompt = get_system_prompt(preset_name)
        if preset_name:
            print(f"   Using preset: {preset_name}")

        start_total = time.time()

        # Read audio bytes
        start_io = time.time()
        audio_bytes = await file.read()
        io_time = time.time() - start_io
        print(
            f"📡 Received audio: {len(audio_bytes)} bytes (I/O: {io_time:.3f}s)"
        )

        # Step 1: ASR (speech to text)
        print("🎤 Running ASR...")
        start_asr = time.time()
        text = asr_from_audio_bytes(audio_bytes)
        asr_time = time.time() - start_asr

        if not text or text.strip() == "":
            return JSONResponse(
                status_code=400, content={"error": "Could not recognize speech"}
            )

        print(f"✅ ASR result: '{text}' (Time: {asr_time:.3f}s)")

        # Step 2: Call LLM (with character preset)
        print("🤖 Calling LLM...")
        start_llm = time.time()
        llm_response = call_llm(text, system_prompt=system_prompt)
        llm_time = time.time() - start_llm
        print(f"✅ LLM response: '{llm_response}' (Time: {llm_time:.3f}s)")

        # Step 3: Strip markup → TTS speaks clean text only
        tts_text = strip_markup(llm_response)
        if tts_text != llm_response:
            print(f"   TTS text (markup stripped): '{tts_text}'")

        if ENABLE_TTS and tts_initialized:
            try:
                print("🗣️  Generating TTS...")
                start_tts = time.time()
                audio_bytes = await text_to_speech(tts_text)
                tts_time = time.time() - start_tts
                print(
                    f"✅ TTS complete: {len(audio_bytes)} bytes (Time: {tts_time:.3f}s)"
                )

                # Calculate total time
                total_time = time.time() - start_total

                # Print timing breakdown
                print("\n" + "=" * 70)
                print("⏱️  TIMING BREAKDOWN")
                print("=" * 70)
                print(
                    f"  Network I/O:  {io_time:6.3f}s  ({io_time/total_time*100:5.1f}%)"
                )
                print(
                    f"  ASR:          {asr_time:6.3f}s  ({asr_time/total_time*100:5.1f}%)"
                )
                print(
                    f"  LLM:          {llm_time:6.3f}s  ({llm_time/total_time*100:5.1f}%)"
                )
                print(
                    f"  TTS:          {tts_time:6.3f}s  ({tts_time/total_time*100:5.1f}%)"
                )
                print(f"  " + "-" * 66)
                print(f"  TOTAL:        {total_time:6.3f}s")
                print("=" * 70 + "\n")

                # Return audio bytes directly (faster - no disk I/O)
                return Response(
                    content=audio_bytes,
                    media_type="audio/wav",
                    headers={
                        # Base64-encode Chinese text for HTTP header compatibility
                        "X-Recognized-Text": __import__("base64")
                        .b64encode(text.encode("utf-8"))
                        .decode("ascii"),
                        "X-LLM-Response": __import__("base64")
                        .b64encode(llm_response.encode("utf-8"))
                        .decode("ascii"),
                        "X-Text-Encoding": "base64-utf8",
                        "X-Timing-ASR": f"{asr_time:.3f}",
                        "X-Timing-LLM": f"{llm_time:.3f}",
                        "X-Timing-TTS": f"{tts_time:.3f}",
                        "X-Timing-Total": f"{total_time:.3f}",
                    },
                )
            except Exception as tts_error:
                print(f"❌ TTS error: {tts_error}")
                print("   Falling back to text response")
                # Fallback to text if TTS fails
                return {
                    "status": "success",
                    "recognized_text": text,
                    "llm_response": llm_response,
                    "audio_available": False,
                    "tts_error": str(tts_error),
                }
        else:
            # Fallback: return JSON if TTS not available
            return {
                "status": "success",
                "recognized_text": text,
                "llm_response": llm_response,
                "audio_available": False,
            }

    except Exception as e:
        print(f"❌ Error: {e}")
        raise HTTPException(status_code=500, detail=str(e))


@app.post("/process_audio_with_voice_stream")
async def process_audio_with_voice_stream(
    request: Request, file: UploadFile = File(...)
):
    """
    Receive audio file, do ASR + LLM + TTS, return audio as STREAMING chunks.
    Optional header X-Preset: personality name (e.g. pika, Doro).
    Returns: PCM stream body (speech only) + X-LLM-Response header (full text with markup).
    """
    import time
    import struct

    try:
        preset_name = request.headers.get("X-Preset", "").strip() or None
        system_prompt = get_system_prompt(preset_name)
        if preset_name:
            print(f"   Using preset: {preset_name}")

        start_total = time.time()

        # Read audio bytes
        audio_bytes = await file.read()
        print(f"📡 Received audio: {len(audio_bytes)} bytes")

        # Step 1: ASR (speech to text)
        print("🎤 Running ASR...")
        start_asr = time.time()
        text = asr_from_audio_bytes(audio_bytes)
        asr_time = time.time() - start_asr

        if not text or text.strip() == "":
            return JSONResponse(
                status_code=400, content={"error": "Could not recognize speech"}
            )

        print(f"✅ ASR result: '{text}' (Time: {asr_time:.3f}s)")

        # Step 2: Call LLM (with character preset)
        print("🤖 Calling LLM...")
        start_llm = time.time()
        llm_response = call_llm(text, system_prompt=system_prompt)
        llm_time = time.time() - start_llm
        print(f"✅ LLM response: '{llm_response}' (Time: {llm_time:.3f}s)")

        # Step 3: Strip markup → TTS speaks clean text only
        tts_text = strip_markup(llm_response)
        if tts_text != llm_response:
            print(f"   TTS text (markup stripped): '{tts_text}'")

        if ENABLE_TTS and tts_initialized:
            print("🗣️  Starting TRUE progressive TTS streaming...")
            start_tts = time.time()

            async def generate_pcm_stream():
                """
                Stream raw PCM audio chunks immediately as they're generated!
                Client receives and plays chunks in real-time (pipeline parallelism)
                """
                import io
                import struct

                chunk_count = 0
                total_bytes = 0
                first_chunk_time = None
                last_chunk_time = None

                # Send audio format metadata first (32 bytes header)
                # Format: sample_rate (4), channels (4), sample_width (4), format_tag (20)
                metadata = struct.pack(
                    "<III20s", 32000, 1, 2, b"PCM_RAW_16BIT_32KHZ"
                )
                yield metadata
                print(f"   📤 Sent audio format metadata")

                # Stream TTS chunks as they're generated (clean text only)
                async for chunk in genie.tts_async(
                    character_name=CHARACTER_NAME,
                    text=tts_text,
                    play=False,
                    split_sentence=True,
                    save_path=None,
                ):
                    current_time = time.time() - start_tts

                    if first_chunk_time is None:
                        first_chunk_time = current_time
                        print(
                            f"   🚀 First chunk ready: {first_chunk_time:.3f}s - STREAMING NOW!"
                        )

                    # Log timing between chunks
                    if last_chunk_time is not None:
                        time_since_last = current_time - last_chunk_time
                        print(
                            f"   📦 Chunk {chunk_count + 1}: {len(chunk)} bytes (Δ{time_since_last:.3f}s)"
                        )
                    else:
                        print(
                            f"   📦 Chunk {chunk_count + 1}: {len(chunk)} bytes"
                        )

                    last_chunk_time = current_time

                    # Send chunk size (4 bytes) + chunk data
                    chunk_size = len(chunk)
                    size_header = struct.pack("<I", chunk_size)

                    yield size_header + chunk
                    print(f"   ✅ Yielded chunk {chunk_count + 1}")

                    chunk_count += 1
                    total_bytes += chunk_size

                tts_time = time.time() - start_tts
                total_time = time.time() - start_total

                print(f"✅ Progressive streaming complete!")
                print(f"   Chunks sent: {chunk_count}")
                print(f"   Total audio: {total_bytes} bytes")
                print(f"   Time to first chunk: {first_chunk_time:.3f}s")
                print(f"   Total TTS time: {tts_time:.3f}s")
                print(f"   Total request time: {total_time:.3f}s")
                print(
                    f"   🎯 Client started playing ~{first_chunk_time:.1f}s earlier!"
                )

            return StreamingResponse(
                generate_pcm_stream(),
                media_type="application/octet-stream",  # Raw binary stream
                headers={
                    # Base64-encode Chinese text for HTTP header compatibility
                    "X-Recognized-Text": __import__("base64")
                    .b64encode(text.encode("utf-8"))
                    .decode("ascii"),
                    "X-LLM-Response": __import__("base64")
                    .b64encode(llm_response.encode("utf-8"))
                    .decode("ascii"),
                    "X-Text-Encoding": "base64-utf8",  # Tell client how to decode
                    "X-Streaming": "progressive",
                    "X-Audio-Format": "PCM_RAW_16BIT_32KHZ",
                    "X-Sample-Rate": "32000",
                    "X-Channels": "1",
                    "X-Sample-Width": "2",
                },
            )
        else:
            # Fallback: return JSON if TTS not available
            return {
                "status": "success",
                "recognized_text": text,
                "llm_response": llm_response,
                "audio_available": False,
            }

    except Exception as e:
        print(f"❌ Error: {e}")
        import traceback

        traceback.print_exc()
        raise HTTPException(status_code=500, detail=str(e))


@app.post("/process_audio")
async def process_audio(request: Request, file: UploadFile = File(...)):
    """
    Receive audio file, do ASR + LLM, return text (backward compatibility)
    """
    try:
        preset_name = request.headers.get("X-Preset", "").strip() or None
        system_prompt = get_system_prompt(preset_name)

        audio_bytes = await file.read()
        print(f"📡 Received audio: {len(audio_bytes)} bytes")

        print("🎤 Running ASR...")
        text = asr_from_audio_bytes(audio_bytes)

        if not text or text.strip() == "":
            return JSONResponse(
                status_code=400, content={"error": "Could not recognize speech"}
            )

        print(f"✅ ASR result: '{text}'")

        print("🤖 Calling LLM...")
        llm_response = call_llm(text, system_prompt=system_prompt)
        print(f"✅ LLM response: '{llm_response}'")

        return {
            "status": "success",
            "recognized_text": text,
            "llm_response": llm_response,
        }

    except Exception as e:
        print(f"❌ Error: {e}")
        raise HTTPException(status_code=500, detail=str(e))


@app.post("/asr_only")
async def asr_only(file: UploadFile = File(...)):
    """
    Just do ASR, no LLM (faster)
    """
    try:
        audio_bytes = await file.read()
        print(f"📡 Received audio: {len(audio_bytes)} bytes")

        print("🎤 Running ASR...")
        text = asr_from_audio_bytes(audio_bytes)

        if not text or text.strip() == "":
            return JSONResponse(
                status_code=400, content={"error": "Could not recognize speech"}
            )

        print(f"✅ ASR result: '{text}'")

        return {"status": "success", "recognized_text": text}

    except Exception as e:
        print(f"❌ Error: {e}")
        raise HTTPException(status_code=500, detail=str(e))


# ============================================================================
# Main
# ============================================================================


def main():
    print("=" * 70)
    print(" Audio Processing Server")
    print("=" * 70)
    print()

    # Show ASR engine
    if USE_PARAFORMER:
        asr_engine = "Paraformer (best for Chinese! 🇨🇳)"
    elif USE_VOSK:
        asr_engine = "Vosk (fast, offline)"
    else:
        asr_engine = "Whisper (slow, high quality)"

    load_presets()
    print(f"ASR: {asr_engine}")
    print(f"LLM: {LLM_MODEL} @ DashScope (cloud)")
    print(f"TTS: {CHARACTER_NAME if tts_initialized else 'Disabled'}")
    print(f"Preset: {DEFAULT_PRESET_NAME}")
    print()
    print("Starting server...")
    print(f"Listening on http://{HOST}:{PORT}")
    print()
    print("Endpoints:")
    print(f"  GET  /                                 - Health check")
    print(
        f"  POST /process_audio                    - ASR + LLM (text response)"
    )
    print(
        f"  POST /process_audio_with_voice         - ASR + LLM + TTS (audio response)"
    )
    print(
        f"  POST /process_audio_with_voice_stream  - ASR + LLM + TTS (⚡ STREAMING)"
    )
    print(f"  POST /asr_only                         - ASR only (faster)")
    print()
    print("💡 Tip: Use /process_audio_with_voice_stream for lowest latency!")
    print()
    print("=" * 70)
    print()

    uvicorn.run(app, host=HOST, port=PORT)


if __name__ == "__main__":
    main()
