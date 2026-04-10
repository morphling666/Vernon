# Voice Chatbot: Full Setup Guide (Server + Client)

Complete guide: PC server (ASR + LLM + TTS) + Jetson client (record + play).

## Architecture

```
Jetson Nano (Client)                         PC / Laptop (Server)
┌───────────────────────┐    HTTP POST       ┌─────────────────────────────┐
│ audio_client_voice.py │ ────────────────→  │ audio_server.py (port 8080) │
│                       │                    │                             │
│ 1. Record mic (4s)    │                    │ 1. Paraformer ASR → text    │
│ 2. Send WAV bytes     │  ←──────────────── │ 2. Ollama LLM → response   │
│ 3. Receive voice      │    WAV / stream    │ 3. Genie TTS → voice       │
│ 4. Play audio         │                    │ 4. Return audio + text      │
└───────────────────────┘                    └─────────────────────────────┘
```

---

## Part 1: Server Setup (PC / Laptop)

### 1.1 Install dependencies

```bash
pip install fastapi uvicorn requests
pip install funasr modelscope     # Paraformer (Chinese ASR)
pip install genie-tts soundfile   # Genie TTS
```

### 1.2 Install and start Ollama (LLM)

#### Install

Download from https://ollama.com/download

- **Windows:** download the `.exe` installer, run it (just click Next)
- **Linux:** `curl -fsSL https://ollama.ai/install.sh | sh`
- **Mac:** `brew install ollama` or download from site

Verify installation:
```bash
ollama --version
```

#### Pull a model

```bash
ollama pull qwen:0.5b
```

#### Start Ollama (listen on all interfaces)

By default Ollama only listens on `127.0.0.1`. To allow ngrok (and external access) to reach it:

```powershell
# Windows PowerShell
$env:OLLAMA_HOST="0.0.0.0:11434"
ollama serve
```

```bash
# Linux
OLLAMA_HOST=0.0.0.0:11434 ollama serve
```

#### Verify

```bash
# Check Ollama is running
curl http://127.0.0.1:11434
# Expected: "Ollama is running"

# Test the API endpoint
curl http://127.0.0.1:11434/api/generate -d '{"model":"qwen:0.5b","prompt":"Hello","stream":false}'

# Verify it's bound to 0.0.0.0 (not just 127.0.0.1)
netstat -ano | findstr 11434       # Windows
ss -tlnp | grep 11434             # Linux
# Should show: 0.0.0.0:11434
```

> The correct API endpoint is `/api/generate` (not `/predict`).

### 1.3 Paraformer model (Chinese ASR)

**Download:** Paraformer **auto-downloads** the first time you run the server (~400MB). No manual download needed.

**Where it goes:** FunASR/ModelScope cache:
- **Linux:** `~/.cache/modelscope/hub/iic/speech_paraformer-large_asr_nat-zh-cn-16k-common-vocab8404-pytorch/`
- **Windows:** `C:\Users\<you>\.cache\modelscope\hub\iic\speech_paraformer-large_asr_nat-zh-cn-16k-common-vocab8404-pytorch\`

**Model name in code:**
```python
PARAFORMER_MODEL = "paraformer-zh"
# Full name: "iic/speech_paraformer-large_asr_nat-zh-cn-16k-common-vocab8404-pytorch"
```

After the first download it's cached and fully offline.

**If auto-download fails:** set the full model name explicitly in `audio_server.py`:
```python
PARAFORMER_MODEL = "iic/speech_paraformer-large_asr_nat-zh-cn-16k-common-vocab8404-pytorch"
```

**Verify cached model:**
```bash
# Linux
ls ~/.cache/modelscope/hub/iic/speech_paraformer*/

# Windows
dir %USERPROFILE%\.cache\modelscope\hub\iic\speech_paraformer*
```

| Model | Chinese Accuracy | Speed | Size |
|-------|-----------------|-------|------|
| Vosk (small-cn) | 70-80% | Fast | ~50MB |
| Paraformer | 95%+ | Fast | ~400MB |
| Whisper | Good | Slow | Large |

### 1.4 Genie TTS model files

**GitHub:** https://github.com/High-Logic/Genie-TTS

Genie requires two things: **pretrained resource files** (GenieData, ~391MB) and **character model files**.

#### GenieData (pretrained resources — includes chinese-hubert-base)

On first run, Genie prompts to auto-download from HuggingFace (~391MB). This includes:
- `chinese-hubert-base/chinese-hubert-base.onnx` (HuBERT model for speech encoding)
- `chinese-hubert-base/chinese-hubert-base_weights_fp16.bin`
- `speaker_encoder.onnx`
- G2P (grapheme-to-phoneme) data for Japanese/English/Chinese

**Auto-download:** just run your script — Genie will ask to download on first import.

**Manual download:** https://huggingface.co/High-Logic/Genie/tree/main/GenieData

Download the `GenieData` folder and set the environment variable **before** importing:
```python
import os
os.environ["GENIE_DATA_DIR"] = r"C:\path\to\your\GenieData"  # BEFORE import
import genie_tts as genie
```

Default location: `./GenieData` (relative to the working directory).

#### Character models (predefined, auto-download)

No manual download needed. Genie downloads character ONNX models from HuggingFace on first use:

```python
genie.load_predefined_character('mika')  # auto-downloads from HuggingFace
```

**Available predefined characters:**

| Name | Alias(es) | Language | Source |
|------|-----------|----------|--------|
| `mika` | `misono mika`, `圣园未花`, `未花` | Japanese | Blue Archive |
| `thirtyseven` | `37` | English | Reverse: 1999 |
| `feibi` | `菲比` | Chinese | Wuthering Waves |

Browse all characters: https://huggingface.co/High-Logic/Genie/tree/main/CharacterModels

Character models are downloaded to `./CharacterModels/v2ProPlus/<name>/` (relative to working directory).

#### Using your own GPT-SoVITS model (manual paths)

If you have your own trained model, convert and load manually:

```python
# Convert GPT-SoVITS model to ONNX (requires torch)
genie.convert_to_onnx(
    torch_pth_path=r"<YOUR .PTH FILE>",
    torch_ckpt_path=r"<YOUR .CKPT FILE>",
    output_dir=r"<ONNX OUTPUT DIR>"
)

# Load manually
genie.load_character(
    character_name='my_char',
    onnx_model_dir=r"path/to/onnx_model_dir",
    language='jp',  # 'jp', 'en', 'zh', 'ko'
)
genie.set_reference_audio(
    character_name='my_char',
    audio_path=r"path/to/prompt.wav",
    audio_text="Reference text matching the audio",
)
```

**ONNX model directory structure:**
```
onnx_model_dir/
├── t2s_encoder_fp32.onnx
├── t2s_first_stage_decoder_fp32.onnx
├── t2s_stage_decoder_fp32.onnx
├── vits_fp32.onnx
└── prompt.wav                      # reference audio
```

If you need to copy models to another machine (e.g. Jetson for local TTS):
```bash
# From laptop
tar -czf my_char.tar.gz onnx_model_dir/
scp my_char.tar.gz xinyuy@JETSON_IP:~/genie/
# Also copy GenieData if not yet on the target machine
```

#### TTS Performance

| Stage | First Run | Subsequent Runs |
|-------|-----------|-----------------|
| GenieData download | ~2-3 min | 0s (cached) |
| Character download | ~1 min | 0s (cached) |
| TTS generation | ~1.13s (CPU i7) | ~1.13s |

> Latency based on 100 Japanese sentences (~20 chars each), averaged, CPU i7-13620H.

#### System dependencies for TTS (if running on Jetson locally)

```bash
sudo apt-get install -y libsndfile1 portaudio19-dev
pip install genie-tts soundfile sounddevice scipy numpy
```

### 1.5 Configure server

Edit `audio_server.py` top section:

```python
# LLM
LLM_URL = "http://localhost:11434"     # Ollama address
LLM_MODEL = "qwen:0.5b"               # Which model

# ASR
USE_PARAFORMER = True                  # Best for Chinese
PARAFORMER_MODEL = "paraformer-zh"     # Auto-downloads

# TTS (Genie) — predefined character (auto-downloads from HuggingFace)
ENABLE_TTS = True
CHARACTER_NAME = 'mika'           # or 'thirtyseven', 'feibi'

# TTS — custom model (if you have your own GPT-SoVITS ONNX model)
# CHARACTER_MODEL_DIR = r'path/to/onnx_model_dir'
# REFERENCE_AUDIO_PATH = r'path/to/prompt.wav'

# Server
HOST = "0.0.0.0"
PORT = 8080

# Live2D markup (Doro-style expressions in LLM response)
USE_LIVE2D_MARKUP = True
```

Character presets are in the `presets/` folder (one `.txt` per preset: `Doro.txt`, `pika.txt`, etc.).

### 1.6 Start the server

```bash
python audio_server.py
```

First run output (models auto-download):
```
✅ Paraformer available for ASR
✅ Genie TTS available
Loading Paraformer model (paraformer-zh)...
   (This will auto-download on first run - may take a few minutes)
✅ Paraformer model loaded
Initializing Genie TTS (mika)...
🚀 Starting download of model for character 'mika'. This may take a few moments...
🎉 All model files for 'mika' have been downloaded
✅ TTS initialized: mika

======================================================================
 Audio Processing Server
======================================================================

ASR: Paraformer (best for Chinese!)
LLM: qwen:0.5b @ http://localhost:11434
TTS: mika (genie)

Listening on http://0.0.0.0:8080
```

**ASR fallback chain:** Paraformer -> Vosk -> Whisper (server tries each in order).

### 1.7 Check server is reachable

```bash
# On the server machine
curl http://localhost:8080/
# Should return: {"status":"ok","service":"Audio Processing Server","asr":"paraformer",...}

# From another machine (replace with server IP)
curl http://192.168.1.100:8080/
```

If unreachable, open the firewall:
```bash
# Linux
sudo ufw allow 8080/tcp

# Windows: allow port 8080 in Windows Firewall or run:
netsh advfirewall firewall add rule name="AudioServer" dir=in action=allow protocol=tcp localport=8080
```

### 1.8 Expose server via ngrok

The Jetson and PC are typically **not on the same LAN**, so ngrok is needed to create a public tunnel to your server.

#### What ngrok does

```
Client (Jetson / Python)
        ↓
   ngrok public URL (https://xxx.ngrok-free.dev)
        ↓
   ngrok client on laptop
        ↓
   audio_server.py (localhost:8080)
        ↓
   Ollama (localhost:11434) + Paraformer + Genie TTS
```

#### Install ngrok

Download from https://ngrok.com/download

**Windows:**
1. Download the Windows zip
2. Extract to a folder, e.g. `C:\tools\ngrok\`
3. (Optional) Add to PATH so you can run `ngrok` from anywhere

**Linux/Mac:**
```bash
sudo snap install ngrok     # Ubuntu
brew install ngrok           # Mac
```

#### Connect your ngrok account

1. Sign up at https://ngrok.com (free)
2. Get your **authtoken** from the dashboard
3. Run:

```bash
ngrok config add-authtoken YOUR_TOKEN_HERE
```

#### Start the tunnel

```bash
ngrok http 8080
```

Output:
```
Session Status       online
Forwarding           https://abc-xyz-123.ngrok-free.dev -> http://localhost:8080
```

Copy the `https://...ngrok-free.dev` URL.

#### Verify from server

```bash
curl https://abc-xyz-123.ngrok-free.dev/
# Should return JSON: {"status":"ok","asr":"paraformer",...}
```

#### Update client config

On Jetson, edit `audio_client_voice.py`:
```python
USE_NGROK = True
NGROK_URL = "https://abc-xyz-123.ngrok-free.dev"   # paste your URL
```

#### ngrok vs direct LAN

| | ngrok | Direct LAN |
|---|---|---|
| Same WiFi required | No | Yes |
| Extra latency | +50-200ms | None |
| URL changes on restart | Yes (free tier) | No (use IP) |
| Internet required | Yes | No |
| Firewall config | Not needed | May need port 8080 open |

**If both devices are on the same network, direct LAN is simpler and faster** -- just use the server's IP address directly.

---

## Part 2: Client Setup (Jetson Nano)

### 2.1 Install dependencies

```bash
pip install sounddevice numpy pydub requests
sudo apt install -y libportaudio2
```

No ASR, LLM, or TTS on the Jetson; all heavy work is on the server.

**Check USB audio device ID (for recording/playback on Jetson):**
```bash
python -m sounddevice
# Look for your USB device:
#   0 bcm2835 HDMI 1, bcm2835 HDMI 1 (2 in, 8 out)
#   ...
#   11 USB Audio Device, USB Audio (0 in, 2 out) ← Your device
```

### 2.2 Configure client

Edit `audio_client_voice.py` top section:

```python
# Connection (via ngrok)
USE_NGROK = True                                   # True = ngrok, False = direct LAN
NGROK_URL = "https://your-url.ngrok-free.dev"      # paste your ngrok URL here
LAPTOP_IP = "192.168.1.100"                        # only used if USE_NGROK=False

# Recording
RECORD_SECONDS = 4
SAMPLE_RATE = 16000

# Playback
VOLUME_BOOST_DB = 20       # 0-30

# Streaming (lower latency)
USE_STREAMING = True       # True = progressive streaming, False = batch
```

### 2.3 Check server port and address

**Verify from Jetson (via ngrok):**
```bash
curl https://your-url.ngrok-free.dev/
# Should return JSON: {"status":"ok","asr":"paraformer","llm":"qwen:0.5b","tts":"mika",...}
```

**Check Ollama is running (on server PC):**
```bash
curl http://localhost:11434/api/tags
# Should list models (e.g. qwen:0.5b)
```

**If using direct LAN instead of ngrok:**
```bash
# Find server IP
hostname -I          # Linux
ipconfig             # Windows

# Verify from Jetson
curl http://192.168.1.100:8080/
```

### 2.4 Test connection

```bash
python audio_client_voice.py
# First thing it does is test_connection()
# Should print: ✅ Server connected
```

### 2.5 Run the client

```bash
python audio_client_voice.py
```

Press Enter → speak for 4 seconds → audio is sent to server → ASR → LLM → TTS → voice is streamed back and played.

---

## Full flow step by step

### Step 1: Start Ollama (PC)

```bash
ollama serve
# Verify: curl http://localhost:11434/api/tags
```

### Step 2: Start audio server (PC)

```bash
python audio_server.py
# Wait for: "Listening on http://0.0.0.0:8080"
```

### Step 3: Start ngrok tunnel (PC, new terminal)

```bash
ngrok http 8080
```

Copy the forwarding URL, e.g. `https://abc-xyz-123.ngrok-free.dev`

### Step 4: Configure client (Jetson)

Edit `audio_client_voice.py`:
```python
USE_NGROK = True
NGROK_URL = "https://abc-xyz-123.ngrok-free.dev"   # paste ngrok URL
```

### Step 5: Verify connection (Jetson)

```bash
curl https://abc-xyz-123.ngrok-free.dev/
# Should return JSON: {"status":"ok","asr":"paraformer",...}
```

### Step 6: Run client (Jetson)

```bash
python audio_client_voice.py
# Press Enter to record, speak, wait for response
```

### What happens

```
Jetson                          ngrok                         PC (laptop)
──────                          ─────                         ──────────
1. Record 4s audio
2. Encode as WAV
3. HTTP POST ──────────→  ngrok tunnel  ──────────→  audio_server.py
                                                     4. Paraformer ASR → text
                                                     5. Ollama LLM → response
                                                     6. Genie TTS → WAV audio
7. Receive audio  ←────────  ngrok tunnel  ←────────  7. Return audio + text
8. Play audio
```

1. **Client** records 4s of audio → encodes as WAV → HTTP POST via ngrok to server
2. **Server** receives WAV → **Paraformer ASR** → recognized Chinese text
3. **Server** sends text to **Ollama LLM** (with personality preset from `presets/`) → gets response (with optional Live2D markup)
4. **Server** strips markup → feeds clean text to **Genie TTS** → generates WAV audio
5. **Server** returns: audio (body) + original LLM text with markup (header, base64)
6. **Client** receives audio (streaming or batch) via ngrok → plays it

---

## Server endpoints

| Endpoint | What it does | Returns |
|----------|-------------|---------|
| `GET /` | Health check | JSON: ASR/LLM/TTS status |
| `POST /process_audio` | ASR + LLM (text only) | JSON |
| `POST /process_audio_with_voice` | ASR + LLM + TTS (batch) | WAV + headers |
| `POST /process_audio_with_voice_stream` | ASR + LLM + TTS (streaming) | PCM stream + headers |
| `POST /asr_only` | ASR only | JSON |

The client uses `/process_audio_with_voice_stream` by default for lowest latency.

---

## Quick checklist

### Server (PC)

- [ ] Ollama installed (`ollama --version`)
- [ ] `OLLAMA_HOST=0.0.0.0:11434` set
- [ ] `ollama serve` running
- [ ] `curl http://127.0.0.1:11434` returns "Ollama is running"
- [ ] Model pulled (`ollama pull qwen:0.5b`)
- [ ] `python audio_server.py` running on port 8080
- [ ] ngrok installed and authenticated
- [ ] `ngrok http 8080` running
- [ ] `curl https://your-url.ngrok-free.dev/` returns JSON

### Client (Jetson)

- [ ] `pip install sounddevice numpy pydub requests` done
- [ ] `NGROK_URL` set in `audio_client_voice.py`
- [ ] `curl https://your-url.ngrok-free.dev/` returns JSON
- [ ] `python audio_client_voice.py` connects and records

---

## Troubleshooting

### Common issues

| Issue | Cause | Fix |
|-------|-------|-----|
| Connection refused to Ollama | Bound to `127.0.0.1` only | Set `OLLAMA_HOST=0.0.0.0:11434` |
| JSON error from Ollama | Wrong endpoint (e.g. `/predict`) | Use `/api/generate` or `/api/chat` |
| ngrok works but API fails | Missing correct path | Check endpoint is `/api/generate` |
| ngrok access denied page | Session expired / free tier limit | Restart `ngrok http 8080` |
| ngrok URL changed | Free tier gives new URL on restart | Update `NGROK_URL` in client config |

### Cannot connect to server
```bash
# Check audio server is running
curl http://localhost:8080/

# Check ngrok is running and URL is correct
curl https://your-url.ngrok-free.dev/

# Check Ollama is bound to 0.0.0.0
netstat -ano | findstr 11434       # Windows
ss -tlnp | grep 11434             # Linux
```

### Paraformer model not loading
```bash
# Reinstall
pip install funasr modelscope

# Check cache exists
ls ~/.cache/modelscope/hub/iic/speech_paraformer*/   # Linux
dir %USERPROFILE%\.cache\modelscope\hub\iic\speech_paraformer*   # Windows
```

### Ollama not responding
```bash
curl http://localhost:11434/api/tags
# If empty: ollama pull qwen:0.5b
# If connection refused: OLLAMA_HOST=0.0.0.0:11434 ollama serve
```

### Audio not playing on Jetson
```bash
# Check audio devices
python -c "import sounddevice; print(sounddevice.query_devices())"

# Check portaudio
sudo apt install -y libportaudio2
```

### Switch ASR engine

In `audio_server.py`:
```python
# Paraformer (default, best for Chinese)
USE_PARAFORMER = True; USE_VOSK = False

# Vosk (fast, offline, worse Chinese)
USE_PARAFORMER = False; USE_VOSK = True

# Whisper (slow, high quality)
USE_PARAFORMER = False; USE_VOSK = False
```
