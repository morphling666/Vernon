#!/usr/bin/env python3
"""
pokemon_bot.py
Simple pipeline:
  1) Record audio from microphone (press Enter to start, configurable duration)
  2) Run VOSK offline ASR -> user_text
  3) Send user_text to GPT API (or mock) with a system prompt to "be a Pokemon"
  4) Parse GPT output for (thinking: ...), [emotion: ...], "speech"
  5) Create human TTS wav via pyttsx3, then "animalize" using pydub (pitch/speed)
  6) Play audio (playsound or ffplay)
"""

import os
import queue
import sys
import tempfile
import json
import time
import re
import requests
import subprocess
from pathlib import Path
from vosk import Model, KaldiRecognizer
import sounddevice as sd
import numpy as np
from pydub import AudioSegment, effects
from pydub.playback import play
import pyttsx3
from playsound import playsound

# ====== CONFIG ======
VOSK_MODEL_PATH = os.environ.get("VOSK_MODEL_PATH",
                                 "./models/vosk-model-small-en-us-0.15")
RECORD_SECONDS = int(os.environ.get("RECORD_SECONDS", "4"))
SAMPLE_RATE = 16000
CHANNELS = 1

GPT_API_URL = os.environ.get("GPT_API_URL", "")
GPT_API_KEY = os.environ.get("GPT_API_KEY", "")
GPT_MODEL_NAME = os.environ.get(
    "GPT_MODEL_NAME", "gpt-3.5-turbo")  # used for OpenAI-style requests

# Prompt to make GPT behave like a Pokemon with thoughts and emotion tags
SYSTEM_PROMPT = """
You are an expressive Pokémon character (e.g., Pikachu). When replying to the player's text, always produce exactly three parts in the single response:
1) A private thought in parentheses like: (thinking: ...). Keep it short.
2) An emotion tag in square brackets like: [emotion: happy] — choose one of: happy, sad, excited, scared, angry, curious, sleepy.
3) The audible "speech" in double quotes like: "Pika pika!"

Example single-line reply:
(thinking: I hope Ash has a berry!) [emotion: happy] "Pika pika!"
"""

# ====== Helpers ======


def asr_from_audio_bytes(wav_bytes):
    """Run VOSK recognizer on WAV bytes (16k mono PCM WAV). Returns recognized text."""
    # Vosk expects raw bytes of 16k PCM; but we will feed it WAV with header stripped using model's Recognizer.AcceptWaveform
    model = Model(VOSK_MODEL_PATH)
    rec = KaldiRecognizer(model, SAMPLE_RATE)
    rec.SetWords(False)
    # feed chunked
    CHUNK = 4000
    i = 0
    text = ""
    while i < len(wav_bytes):
        chunk = wav_bytes[i:i + CHUNK]
        if rec.AcceptWaveform(chunk):
            res = json.loads(rec.Result())
            text += " " + res.get("text", "")
        else:
            # partial = json.loads(rec.PartialResult())
            pass
        i += CHUNK
    res = json.loads(rec.FinalResult())
    text += " " + res.get("text", "")
    return text.strip()


def record_to_wav_bytes(duration=RECORD_SECONDS,
                        samplerate=SAMPLE_RATE,
                        channels=CHANNELS):
    """Record a fixed duration from default mic and return WAV bytes (16-bit PCM mono, 16k)."""
    print(f"Recording for {duration} seconds... speak now.")
    recording = sd.rec(int(duration * samplerate),
                       samplerate=samplerate,
                       channels=channels,
                       dtype='int16')
    sd.wait()
    # convert to bytes and add WAV header via numpy -> pydub AudioSegment
    audio_np = np.asarray(recording).astype(np.int16)
    # pydub can build WAV bytes from raw data if we wrap it appropriately
    seg = AudioSegment(audio_np.tobytes(),
                       frame_rate=samplerate,
                       sample_width=2,
                       channels=channels)
    # export to wav bytes
    bts = seg.export(format="wav").read()
    return bts


def call_gpt_api(user_text):
    """Call GPT-like API. If GPT_API_URL is empty, return a mock response for quick testing."""
    if not GPT_API_URL:
        # Mock: very simple mapping to show format
        mock_thought = "(thinking: smells like a Poke-berry!)"
        mock_emotion = "[emotion: happy]"
        mock_speech = "\"Pika... Pika!\""
        return f"{mock_thought} {mock_emotion} {mock_speech}"

    # Try to detect OpenAI-compatible API shape (chat/completions)
    headers = {"Content-Type": "application/json"}
    if GPT_API_KEY:
        headers["Authorization"] = f"Bearer {GPT_API_KEY}"

    body = {
        "model": GPT_MODEL_NAME,
        "messages": [{
            "role": "system",
            "content": SYSTEM_PROMPT
        }, {
            "role": "user",
            "content": user_text
        }],
        "temperature": 0.9,
        "max_tokens": 150,
    }

    resp = requests.post(GPT_API_URL, json=body, headers=headers, timeout=30)
    resp.raise_for_status()
    data = resp.json()
    # Try to extract content for OpenAI-like responses
    if "choices" in data and len(data["choices"]) > 0:
        content = data["choices"][0]["message"]["content"]
        return content
    # If different API shape (Libre-Chat / others) you may need to adapt here:
    if "output" in data:
        # generic
        return str(data["output"])
    return json.dumps(data)


def parse_gpt_output(text):
    """Extract thought, emotion, and speech. Returns 3-tuple (thought, emotion, speech_text)."""
    thought = ""
    emotion = "neutral"
    speech = ""
    m_th = re.search(r"\(thinking\s*:\s*(.*?)\)", text, re.IGNORECASE)
    m_em = re.search(r"\[emotion\s*:\s*(.*?)\]", text, re.IGNORECASE)
    m_sp = re.search(r"\"(.*?)\"", text, re.DOTALL)
    if m_th:
        thought = m_th.group(1).strip()
    if m_em:
        emotion = m_em.group(1).strip().lower()
    if m_sp:
        speech = m_sp.group(1).strip()
    # If not found, try fallback heuristics
    if not speech:
        # last quoted-like phrase or last sentence
        pieces = re.split(r'\.\s+|\n', text)
        if pieces:
            speech = pieces[-1].strip().strip('"')
    return thought, emotion, speech


def create_tts_wav(text, out_path):
    """Synthesize speech to a WAV file using pyttsx3 (blocking). Returns path."""
    engine = pyttsx3.init()
    # Optionally tune voice properties
    engine.setProperty('rate', 150)  # base speaking rate
    # Save to file
    engine.save_to_file(text, out_path)
    engine.runAndWait()
    # pyttsx3 produces a file on disk; return path
    return out_path


def animalize_audio(in_wav_path, out_wav_path, emotion):
    """
    Load in_wav_path, then change pitch/speed/gain based on emotion to produce an animal-like voice.
    We'll:
      - speed up for excited/happy, slow down for sad/sleepy
      - pitch shift by changing frame rate (cheap but effective)
      - apply a subtle vibrato or gain change for some emotions (via normalization + slight echo)
    """
    seg = AudioSegment.from_file(in_wav_path)
    seg = seg.set_frame_rate(44100)  # work at 44.1k

    # base adjustments per emotion
    if emotion == "happy" or emotion == "excited":
        # higher pitch, faster, louder
        seg = seg.speedup(playback_speed=1.25)
        seg = pitch_shift(seg, semitones=4)
        seg = seg + 4  # gain
    elif emotion == "sad" or emotion == "sleepy":
        seg = seg.speedup(playback_speed=0.85)
        seg = pitch_shift(seg, semitones=-3)
        seg = seg - 2
    elif emotion == "angry":
        seg = seg.speedup(playback_speed=1.15)
        seg = pitch_shift(seg, semitones=-2)  # slightly lower to sound growly
        seg = seg + 6
        seg = effects.normalize(seg)
    elif emotion == "scared":
        seg = seg.speedup(playback_speed=1.4)
        seg = pitch_shift(seg, semitones=6)
        seg = seg - 1
    elif emotion == "curious":
        seg = seg.speedup(playback_speed=1.05)
        seg = pitch_shift(seg, semitones=2)
    else:
        # neutral: small pitch up to make it more creature-like
        seg = pitch_shift(seg, semitones=2)

    # Optional: apply a mild filter / echo to make it "animal"
    seg = seg.overlay(
        seg.low_pass_filter(3000).reverse().fade_in(50).fade_out(50),
        gain_during_overlay=-12)
    seg = effects.normalize(seg)
    seg.export(out_wav_path, format="wav")
    return out_wav_path


def pitch_shift(sound: AudioSegment, semitones: float):
    """
    Pitch shift by changing frame rate. This is a naive method: change frame rate then set it back.
    Positive semitones -> higher pitch.
    """
    if semitones == 0:
        return sound
    new_sample_rate = int(sound.frame_rate * (2.0**(semitones / 12.0)))
    pitched = sound._spawn(sound.raw_data,
                           overrides={'frame_rate': new_sample_rate})
    return pitched.set_frame_rate(sound.frame_rate)


def play_wav_sync(wav_path):
    print(f"Playing via playsound: {wav_path}")
    playsound(wav_path)
    print("Played successfully.")


# def play_wav_sync(wav_path):
#     print(f"Using ffplay to play: {wav_path}")
#     # -nodisp: no video window
#     # -autoexit: exit when done
#     # -loglevel quiet: suppress output
#     result = subprocess.run(
#         ["ffplay", "-nodisp", "-autoexit", "-loglevel", "quiet", wav_path])
#     print(f"ffplay returned code: {result.returncode}")

# ====== Main flow ======


def main_loop():
    print("=== Pokémon Roleplay Bot ===")
    print("Press Enter to record a short message (Ctrl+C to quit).")
    print(f"Using VOSK model at: {VOSK_MODEL_PATH}")
    while True:
        try:
            input("Press Enter to record...")
            wav_bts = record_to_wav_bytes()
            print("Recognizing (ASR)...")
            user_text = asr_from_audio_bytes(wav_bts)
            if not user_text:
                print("[ASR] didn't catch anything. Try again.")
                continue
            print(f"You said: {user_text}")

            # Call GPT
            print("Talking to GPT (Pokemon roleplay)...")
            gpt_raw = call_gpt_api(user_text)
            print("GPT raw:", gpt_raw)

            # Parse
            thought, emotion, speech = parse_gpt_output(gpt_raw)
            print(f"THOUGHT (in heart): {thought}")
            print(f"EMOTION: {emotion}")
            print(f"SPEECH (to vocalize): {speech}")

            # If no speech, fallback
            if not speech:
                speech = "..."

            # TTS to temp WAV
            with tempfile.TemporaryDirectory() as td:
                tts_wav = os.path.join(td, "tts.wav")
                animal_wav = os.path.join(td, "animal.wav")
                print("Generating TTS...")
                create_tts_wav(speech, tts_wav)
                # small sleep to ensure file flush
                time.sleep(0.25)
                print("Animalizing voice...")
                animalize_audio(tts_wav, animal_wav, emotion)
                print("Playing...")
                print(f"animal_wav={animal_wav}")
                play_wav_sync(animal_wav)
                print("Audio played successfully.")
                time.sleep(0.5)
                print("Audio played successfully.")
            print("Done — go again!\n")

        except KeyboardInterrupt:
            print("Exiting.")
            break
        except Exception as e:
            print("Error:", e)
            print("Continuing...")


if __name__ == "__main__":
    main_loop()
