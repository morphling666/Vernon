"""
chatbot.py

Simple console chatbot:
 - Sends user text to OpenAI chat model (GPT-5 / modern chat model)
 - Gets the reply text
 - Uses OpenAI Audio (TTS) to synthesize speech
 - Saves audio file and plays it

Requires:
  pip install openai playsound
  AND set environment variable OPENAI_API_KEY
"""

import os
import tempfile
import time
from pathlib import Path

# OpenAI Python library (official). Newer examples use: from openai import OpenAI
# The pip package name remains "openai".
from openai import OpenAI

# playsound is a tiny cross-platform player for short audio files
# pip install playsound
try:
    from playsound import playsound
except Exception:  # fallback or instruct user
    playsound = None

# 1. Set the key in the current Python process
os.environ[
    "OPENAI_API_KEY"] = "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"

# Create client from env (OPENAI_API_KEY must be set)
client = OpenAI()


# --- Chat function ---------------------------------------------------------
def ask_gpt(messages, model: str = "gpt-5"):
    """
    Send the message list to the chat model and return the assistant text.
    messages: list of {"role":"user"/"system"/"assistant", "content": "..."}
    """
    # Use the Chat Completions (or Responses) endpoint depending on SDK.
    # This example uses chat completions style.
    resp = client.chat.completions.create(
        model=model,
        messages=messages,
        max_tokens=512,
        temperature=0.7,
    )
    # The exact path to the text depends on SDK version; this works for modern SDKs:
    text = resp.choices[0].message["content"]
    return text


# --- TTS function ----------------------------------------------------------
def text_to_speech_openai(text: str,
                          filename: str = None,
                          tts_model: str = "gpt-4o-mini-tts"):
    """
    Convert `text` to audio using OpenAI TTS model and save to `filename` (mp3).
    Returns final filename.
    Note: API responses may change across SDK versions; adapt if needed.
    """
    if filename is None:
        fd, filename = tempfile.mkstemp(suffix=".mp3")
        os.close(fd)

    # The Audio/Speech endpoint usage can vary — this is a typical approach:
    # client.audio.speech.create(...) or client.audio.speech.create(model=..., input=...)
    # The returned object often contains raw bytes in `.audio`/`.data`/`.content`.
    # We'll try the common pattern of writing the returned bytes.

    # Example using the modern "audio.speech.create" call:
    try:
        audio_resp = client.audio.speech.create(
            model=tts_model,  # e.g. "gpt-4o-mini-tts"
            voice=
            "alloy",  # some APIs expose 'voice' option; remove if unsupported
            input=text,
        )
        # Many SDKs return bytes in audio_resp.data or audio_resp.audio
        audio_bytes = None
        # Try a few possible attributes depending on SDK:
        for attr in ("audio", "data", "content"):
            if hasattr(audio_resp, attr):
                val = getattr(audio_resp, attr)
                # If it's bytes already:
                if isinstance(val, (bytes, bytearray)):
                    audio_bytes = bytes(val)
                    break
                # If it's a base64 string, decode:
                if isinstance(val, str):
                    try:
                        import base64
                        audio_bytes = base64.b64decode(val)
                        break
                    except Exception:
                        pass

        if audio_bytes is None:
            # Fallback: try to read a streaming iterator (.iter_content or similar)
            if hasattr(audio_resp, "read"):
                audio_bytes = audio_resp.read()
            elif hasattr(audio_resp, "getvalue"):  # io.BytesIO
                audio_bytes = audio_resp.getvalue()

        if audio_bytes is None:
            raise RuntimeError(
                "Could not find audio bytes in TTS response (SDK mismatch)")

        Path(filename).write_bytes(audio_bytes)
        return filename

    except Exception as e:
        raise RuntimeError(f"TTS request failed: {e}")


# --- Playback helper ------------------------------------------------------
def play_file(path: str):
    if playsound is not None:
        try:
            playsound(path)
            return
        except Exception as e:
            print(f"playsound failed: {e}")

    # fallback: try using platform tools (simple)
    if os.name == "posix":
        # macOS: afplay, linux: ffplay or aplay (ffplay needs ffmpeg installed)
        if os.system(f"which afplay > /dev/null 2>&1") == 0:
            os.system(f"afplay '{path}'")
            return
        if os.system(f"which ffplay > /dev/null 2>&1") == 0:
            os.system(f"ffplay -autoexit -nodisp '{path}' >/dev/null 2>&1")
            return
        if os.system(f"which aplay > /dev/null 2>&1") == 0:
            os.system(f"aplay '{path}'")
            return
    elif os.name == "nt":
        # Windows: use PowerShell
        os.system(
            f'powershell -c (New-Object Media.SoundPlayer "{path}").PlaySync();'
        )
        return

    raise RuntimeError(
        "No audio player available on system. Install playsound or ffmpeg.")


# --- Simple interactive loop ----------------------------------------------
def main():
    print("Simple GPT chatbot (text -> GPT -> TTS)")
    messages = [{"role": "system", "content": "You are a helpful assistant."}]

    while True:
        try:
            text = input("\nYou: ").strip()
        except (KeyboardInterrupt, EOFError):
            print("\nGoodbye.")
            break

        if not text:
            continue
        if text.lower() in ("quit", "exit"):
            print("Exiting.")
            break

        messages.append({"role": "user", "content": text})

        # 1) Ask model
        # try:
        #     reply = ask_gpt(messages)
        # except Exception as e:
        #     print("Chat error:", e)
        #     continue
        reply = "Test the reply voice"
        print("\nAssistant:", reply)
        messages.append({"role": "assistant", "content": reply})

        # 2) Synthesize audio
        try:
            audio_path = text_to_speech_openai(reply)
        except Exception as e:
            print("TTS error:", e)
            continue

        # 3) Play audio (blocking)
        try:
            play_file(audio_path)
        except Exception as e:
            print("Playback error:", e)
        finally:
            # Optionally clean up audio file
            try:
                os.remove(audio_path)
            except Exception:
                pass


if __name__ == "__main__":
    main()
