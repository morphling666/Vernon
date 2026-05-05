import os
import requests
import re
import uvicorn
from fastapi import FastAPI, File, UploadFile, HTTPException, Request
from fastapi.responses import (
    JSONResponse,
    FileResponse,
    Response,
    StreamingResponse,
)

from funasr import AutoModel

dir_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "assets")
os.environ["GENIE_DATA_DIR"] = os.path.join(dir_path, "GenieData")


import genie_tts as genie

_presets_cache = None


class ChatServer:
    def __init__(self, app: FastAPI):
        # ============================================================================
        # CONFIGURATION
        # ============================================================================

        # LLM Configuration — DashScope (Alibaba Cloud Qwen API, OpenAI-compatible)
        self.LLM_BASE_URL = "https://dashscope.aliyuncs.com/compatible-mode/v1"
        self.LLM_API_KEY = os.environ.get(
            "DASHSCOPE_API_KEY", "sk-d9dc61f58acd4392a13706abb8eb84ad"
        )
        self.LLM_MODEL = "qwen-plus"

        # ASR Configuration
        self.USE_PARAFORMER = (
            True  # Best for Chinese! Set to False to use Vosk/Whisper
        )
        self.USE_VOSK = False  # Set to True if not using Paraformer
        self.VOSK_MODEL_PATH = (
            "models/vosk-model-small-cn-0.22"  # Chinese model
        )

        # Paraformer model (auto-downloads on first run)
        self.PARAFORMER_MODEL = "paraformer-zh"  # or "iic/speech_paraformer-large_asr_nat-zh-cn-16k-common-vocab8404-pytorch"

        # TTS Configuration
        self.ENABLE_TTS = True  # Set to False to return text only (no audio)

        # CHARACTER_NAME = 'misono_mika'
        # CHARACTER_LANGUAGE = 'jp'  # Language code: 'en', 'zh', 'jp', etc.
        # # Reference audio settings
        # REFERENCE_AUDIO_PATH = r'D:\project\Vernon\frontend\python\examples\robot\genie\character_model\misono_mika\prompt.wav'
        # REFERENCE_AUDIO_TEXT = "私も昔、これと似たようなの持ってたなぁ…。"

        self.CHARACTER_NAME = "feibi"
        self.language = "zh"  # Language code: 'en', 'zh', 'jp', etc.
        self.HUBERT_MODEL_PATH = os.path.join(
            dir_path, "GenieData/chinese-hubert-base/chinese-hubert-base.onnx"
        )
        self.character_base = os.path.join(
            dir_path, "CharacterModels/v2ProPlus"
        )
        self.CHARACTER_MODEL_DIR = os.path.join(
            self.character_base, f"{self.CHARACTER_NAME}/tts_models"
        )
        self.REFERENCE_AUDIO_PATH = os.path.join(
            self.character_base,
            f"{self.CHARACTER_NAME}/prompt_wav/zh_vo_Main_Linaxita_2_1_10_26.wav",
        )
        self.REFERENCE_AUDIO_TEXT = (
            "在此之前，请您务必继续享受旅居拉古那的时光。"
        )
        print(
            f"HUBERT_MODEL_PATH={self.HUBERT_MODEL_PATH}\n, CHARACTER_MODEL_DIR={self.CHARACTER_MODEL_DIR}\n, REFERENCE_AUDIO_PATH={self.REFERENCE_AUDIO_PATH}\n"
        )
        # CHARACTER_NAME = 'thirtyseven'
        # CHARACTER_LANGUAGE = 'en'  # Language code: 'en', 'zh', 'jp', etc.
        # REFERENCE_AUDIO_TEXT = "Urrrrgh, I will not take another step closer to that table unless those brown bean juice drinkers leave first!"

        # TTS Output Directory
        self.TTS_OUTPUT_DIR = os.path.join(dir_path, "tts_output")

        # Character personality presets: one .txt file per preset in presets/ folder.
        # Filename (without extension) = preset name, file content = system prompt.
        self.PRESETS_DIR = os.path.join(dir_path, "presets")
        self.DEFAULT_PRESET_NAME = "pika"

        self.paraformer_model = AutoModel(
            model=self.PARAFORMER_MODEL, device="cuda", disable_update=True
        )
        print("✅ Paraformer model loaded")
        self._load_genie()
        self._register_routes(app)

    def _load_genie(self):
        print(f"Initializing Genie TTS ({self.CHARACTER_NAME})...")

        # Set environment variable for Hubert model
        os.environ["HUBERT_MODEL_PATH"] = self.HUBERT_MODEL_PATH
        # Load character model
        print(f"   Loading character model from {self.CHARACTER_MODEL_DIR}...")
        genie.load_character(
            character_name=self.CHARACTER_NAME,
            onnx_model_dir=self.CHARACTER_MODEL_DIR,
            language=self.language,
        )

        # Set reference audio
        print("   Setting reference audio...")
        genie.set_reference_audio(
            character_name=self.CHARACTER_NAME,
            audio_path=self.REFERENCE_AUDIO_PATH,
            audio_text=self.REFERENCE_AUDIO_TEXT,
        )

        # Ensure output directory exists
        os.makedirs(self.TTS_OUTPUT_DIR, exist_ok=True)
        print(f"✅ TTS initialized: {self.CHARACTER_NAME}")

    def _register_routes(self, app: FastAPI):
        @app.get("/")
        def root():
            """Health check"""
            return {
                "status": "ok",
                "service": "Audio Processing Server",
                "asr": "paraformer",
                "llm": self.LLM_MODEL,
                "tts": f"{self.CHARACTER_NAME} (genie)",
                "preset": self.DEFAULT_PRESET_NAME,
            }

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

            preset_name = request.headers.get("X-Preset", "").strip() or None
            system_prompt = self.get_system_prompt(preset_name)
            if preset_name:
                print(f"   Using preset: {preset_name}")

            start_total = time.time()

            # Read audio bytes
            audio_bytes = await file.read()
            print(f"📡 Received audio: {len(audio_bytes)} bytes")

            # Step 1: ASR (speech to text)
            print("🎤 Running ASR...")
            start_asr = time.time()
            text = self.asr_from_audio_bytes(audio_bytes)
            asr_time = time.time() - start_asr

            if not text or text.strip() == "":
                return JSONResponse(
                    status_code=400,
                    content={"error": "Could not recognize speech"},
                )

            print(f"✅ ASR result: '{text}' (Time: {asr_time:.3f}s)")

            # Step 2: Call LLM (with character preset)
            print("🤖 Calling LLM...")
            start_llm = time.time()
            llm_response = self.call_llm(text, system_prompt=system_prompt)
            llm_time = time.time() - start_llm
            print(f"✅ LLM response: '{llm_response}' (Time: {llm_time:.3f}s)")

            # Step 3: Strip markup → TTS speaks clean text only
            tts_text = self.strip_markup(llm_response)
            if tts_text != llm_response:
                print(f"   TTS text (markup stripped): '{tts_text}'")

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
                    character_name=self.CHARACTER_NAME,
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

    def load_presets(self):
        global _presets_cache
        if _presets_cache is not None:
            return _presets_cache
        _presets_cache = {}
        if os.path.isdir(self.PRESETS_DIR):
            try:
                for fn in os.listdir(self.PRESETS_DIR):
                    base, ext = os.path.splitext(fn)
                    if not base or ext.lower() not in (".txt", ".json"):
                        continue
                    path = os.path.join(self.PRESETS_DIR, fn)
                    if not os.path.isfile(path):
                        continue
                    with open(path, "r", encoding="utf-8") as f:
                        _presets_cache[base] = f.read().strip()
                if _presets_cache:
                    print(
                        f"✅ Loaded {len(_presets_cache)} presets: {list(_presets_cache.keys())}"
                    )
            except Exception as e:
                print(f"⚠️  Could not load presets from {self.PRESETS_DIR}: {e}")
        return _presets_cache

    def get_system_prompt(self, preset_name: str = None) -> str:
        presets = self.load_presets()
        name = preset_name or self.DEFAULT_PRESET_NAME
        if name in presets:
            return presets[name]
        if presets:
            first = next(iter(presets))
            print(f"   Preset '{name}' not found, using '{first}'")
            return presets[first]
        return "You are a helpful assistant. Reply in Chinese."

    def asr_paraformer(self, audio_bytes):
        """Speech to text using Paraformer (excellent for Chinese!)"""
        if not self.paraformer_model:
            raise Exception("Paraformer model not loaded")

        # Save audio to temp file
        import tempfile

        with tempfile.NamedTemporaryFile(suffix=".wav", delete=False) as f:
            f.write(audio_bytes)
            temp_path = f.name

        try:
            # Run inference
            result = self.paraformer_model.generate(input=temp_path)

            # Extract text from result
            if result and len(result) > 0:
                text = result[0].get("text", "")
            else:
                text = ""

            return text
        finally:
            # Clean up temp file
            os.unlink(temp_path)

    def asr_from_audio_bytes(self, audio_bytes):
        """Main ASR function - routes to appropriate engine"""
        return self.asr_paraformer(audio_bytes)

    # ============================================================================
    # LLM Functions
    # ============================================================================
    def call_llm(self, text, system_prompt=None):
        """Call cloud Qwen (DashScope) via OpenAI-compatible API."""
        if system_prompt is None:
            system_prompt = self.get_system_prompt()

        response = requests.post(
            f"{self.LLM_BASE_URL}/chat/completions",
            headers={
                "Authorization": f"Bearer {self.LLM_API_KEY}",
                "Content-Type": "application/json",
            },
            json={
                "model": self.LLM_MODEL,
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

    # ============================================================================
    # Markup stripping (so TTS only speaks clean text, not 【无语】【40%】 etc.)
    # ============================================================================
    def strip_markup(self, text: str) -> str:
        if not text or not text.strip():
            return text
        cleaned = text
        cleaned = re.sub(r"【[^】]+】【\d+(?:\.\d+)?%】", "", cleaned)
        cleaned = re.sub(r"【动作[:：][^】]+】", "", cleaned)
        cleaned = re.sub(r"\([^)]*Param\w+[^)]*\)", "", cleaned)
        cleaned = re.sub(r"\s+", " ", cleaned).strip()
        return cleaned or text.strip()


def main() -> None:
    app = FastAPI(title="ChatServer (standalone, no Vernon)")
    chat = ChatServer(app)
    _ = chat  # keep a reference so it is not gc'd
    print("=" * 70)
    print(" Standalone chat server ready on http://0.0.0.0:8080")
    print(" Use the same chat_client.py to hit it — no Vernon Application is")
    print(" running here, so ASR gets the full GPU.")
    print("=" * 70)
    uvicorn.run(app, host="0.0.0.0", port=8080, log_level="info")


if __name__ == "__main__":
    main()
