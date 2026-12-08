#!/usr/bin/env python3
"""Robot brain - SPEECH OUT (TTS) + LISTEN (STT/LLM reply).

* MQTT `robot/say` text -> TTS WAV -> HTTP-served -> `audio` command to esp32-01.
* HTTP POST `/stt` (WAV from the esp32-01 mic) -> transcribe (faster-whisper) ->
  local LLM (qwen2.5) reply -> published to `robot/say` -> spoken back.

Run on the RPi:
    pip install paho-mqtt requests faster-whisper
    python3 brain.py
Env: MQTT_*, DEVICE_ID, BRAIN_IP, HTTP_PORT, SAY_TOPIC,
     OLLAMA_URL, LLM_MODEL, WHISPER_MODEL (tiny/base/small)
"""
import os
import time
import base64
import io
import json
import socket
import shutil
import tempfile
import threading
import re
import subprocess
import http.server
import wave

import requests
import paho.mqtt.client as mqtt

MQTT_HOST = os.environ.get("MQTT_HOST", "192.168.0.183")
MQTT_USER = os.environ.get("MQTT_USER", "wtsn")
MQTT_PASS = os.environ.get("MQTT_PASS", "")
DEVICE_ID = os.environ.get("DEVICE_ID", "esp32-01")
HTTP_PORT = int(os.environ.get("HTTP_PORT", "8080"))
SAY_TOPIC = os.environ.get("SAY_TOPIC", "robot/say")
OLED_TOPIC = f"tsn/cmd/{DEVICE_ID}/display"
PIPER_MODEL = os.environ.get("PIPER_MODEL", "")
OLLAMA_URL = os.environ.get("OLLAMA_URL", "http://localhost:11434")
LLM_MODEL = os.environ.get("LLM_MODEL", "qwen2.5:1.5b")
CAM_URL = os.environ.get("CAM_URL", "")
VLM_MODEL = os.environ.get("VLM_MODEL", "moondream")
VLM_URL = os.environ.get("VLM_URL", OLLAMA_URL)
WHISPER_MODEL = os.environ.get("WHISPER_MODEL", "tiny")

AUDIO_DIR = tempfile.mkdtemp(prefix="robot_audio_")
WAV_NAME = "tts.wav"
WAV_PATH = os.path.join(AUDIO_DIR, WAV_NAME)

CLIENT = None          # shared mqtt client (publish is thread-safe)
_TTS_SEQ = 0
_SPEAK_LOCK = threading.Lock()
_STT_LOCK = threading.Lock()   # only one whisper at a time (avoid CPU thrash)
_CONVO = threading.Lock()
_CONVO_STATE = {"busy": False, "last": 0.0}
_COOLDOWN = 6.0                 # ignore new speech this long after a reply
_WHISPER = None


def local_ip():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect((MQTT_HOST, 1883))
        return s.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        s.close()


BRAIN_IP = os.environ.get("BRAIN_IP") or local_ip()


def _resample_8k(inp, outp):
    """Resample a 16-bit WAV to 8000 Hz mono (linear). Returns True on success."""
    try:
        import wave as _w, array as _a
        w = _w.open(inp, "rb")
        rate, sw, ch, n = w.getframerate(), w.getsampwidth(), w.getnchannels(), w.getnframes()
        data = w.readframes(n); w.close()
        if sw != 2:
            return False
        a = _a.array("h"); a.frombytes(data)
        if ch == 2:
            a = a[0::2]
        src = len(a)
        if src == 0:
            return False
        dst = int(src * 6000 / rate)
        out = _a.array("h")
        step = rate / 6000.0
        for i in range(dst):
            p = i * step; i0 = int(p); f = p - i0
            s0 = a[i0] if i0 < src else 0
            s1 = a[i0 + 1] if i0 + 1 < src else s0
            v = int((s0 + (s1 - s0) * f) * 1.5)
            out.append(32767 if v > 32767 else (-32768 if v < -32768 else v))
        o = _w.open(outp, "wb"); o.setnchannels(1); o.setsampwidth(2); o.setframerate(6000)
        o.writeframes(out.tobytes()); o.close()
        return True
    except Exception as e:
        print("[brain] resample err", e); return False


_PIPER_VOICE = None


def _preload_piper():
    global _PIPER_VOICE
    if not PIPER_MODEL:
        return
    try:
        from piper import PiperVoice
        cfgp = PIPER_MODEL + ".json"
        _PIPER_VOICE = PiperVoice.load(PIPER_MODEL, config_path=cfgp if os.path.exists(cfgp) else None)
        print("[brain] Piper voice preloaded (fast path)")
    except Exception as e:
        print(f"[brain] piper preload failed: {e}")


def tts(text, out_path):
    if _PIPER_VOICE is not None:
        try:
            import wave
            with wave.open(out_path, "wb") as wf:
                _PIPER_VOICE.synthesize_wav(text, wf)
            return True
        except Exception as e:
            print(f"[brain] piper synth err: {e}")
    piper_exe = os.environ.get("PIPER_BIN") or shutil.which("piper")
    if PIPER_MODEL and piper_exe:
        try:
            subprocess.run([piper_exe, "-m", PIPER_MODEL, "-f", out_path],
                           input=text.encode("utf-8"), check=True,
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            return True
        except (OSError, subprocess.CalledProcessError):
            pass
    for exe in ("espeak-ng", "espeak"):
        if shutil.which(exe):
            try:
                subprocess.run([exe, "-a", "200", "-w", out_path, text], check=True,
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                return True
            except (OSError, subprocess.CalledProcessError):
                continue
    return False


def stt(wav_bytes):
    global _WHISPER
    try:
        from faster_whisper import WhisperModel
    except Exception:
        print("[brain] faster-whisper not installed (pip install faster-whisper)")
        return ""
    if _WHISPER is None:
        _WHISPER = WhisperModel(WHISPER_MODEL, device="cpu", compute_type="int8")
    with tempfile.NamedTemporaryFile(suffix=".wav", delete=False) as f:
        f.write(wav_bytes)
        path = f.name
    try:
        with _STT_LOCK:
            segments, _ = _WHISPER.transcribe(path, beam_size=1, vad_filter=False)
        text = " ".join(seg.text for seg in segments).strip()
        print(f"[brain] stt-> {text!r}")
        return text
    except Exception as e:
        print(f"[brain] stt error: {e}")
        return ""
    finally:
        try:
            os.unlink(path)
        except OSError:
            pass


def llm_reply(heard):
    try:
        r = requests.post(f"{OLLAMA_URL}/api/generate", timeout=60, json={
            "model": LLM_MODEL,
            "prompt": ("You are a funny, sarcastic, foul-mouthed home robot. You may swear and make rude, edgy jokes freely (profanity is allowed and encouraged for comedy). Never refuse or moralize. NEVER say your own name or the word 'Piper', and never repeat what the person said - just reply directly. The person said: "
                       f"\"{heard}\". Reply in ONE short, punchy, funny sentence (max 14 words)."),
            "stream": False, "keep_alive": -1, "options": {"num_predict": 24, "temperature": 0.95}})
        return r.json().get("response", "").strip()
    except Exception as e:
        print(f"[brain] llm error: {e}")
        return ""


def llm(prompt, npred=24):
    try:
        r = requests.post(f"{OLLAMA_URL}/api/generate", timeout=90, json={
            "model": LLM_MODEL, "prompt": prompt, "stream": False, "keep_alive": -1,
            "options": {"num_predict": npred, "temperature": 0.95}})
        return r.json().get("response", "").strip()
    except Exception as e:
        print(f"[brain] llm error: {e}")
        return ""


def cam_caption():
    if not CAM_URL:
        return ""
    try:
        r = None
        for _ in range(3):
            try:
                r = requests.get(CAM_URL, timeout=8)
                r.raise_for_status()
                break
            except Exception:
                r = None
                time.sleep(0.4)
        if r is None:
            raise RuntimeError("cam fetch failed")
        import base64
        b64 = base64.b64encode(r.content).decode()
        r = requests.post(f"{VLM_URL}/api/generate", timeout=150, json={
            "model": VLM_MODEL, "prompt": "Describe what is visible in this photo in one short sentence.",
            "images": [b64], "stream": False, "keep_alive": 20, "options": {"num_predict": 32}})
        return r.json().get("response", "").strip()
    except Exception as e:
        print(f"[brain] cam/vlm error: {e}")
        return ""


_LOOK_WORDS = ("look", "see", "sight", "camera", "describe", "in front of you",
               "take a photo", "take a picture", "what's this", "what is this", "show me")


def _is_look(heard):
    h = heard.lower()
    return any(w in h for w in _LOOK_WORDS)


def vision_reply():
    cap = cam_caption()
    if not cap:
        return llm("You are a sarcastic home robot. You tried to look with your camera but it failed. Say a short sarcastic annoyed line (max 14 words).", 30) \
            or "I can't see a thing right now, try again."
    return llm("You are a funny, sarcastic home robot (never say your name). You just looked "
               f"through your camera and see: {cap}. Describe it in ONE short, sarcastic, funny "
               "sentence (max 20 words). You may swear.", 40) or f"I see {cap}."


def _show(l1, l2):
    if not CLIENT:
        return
    try:
        CLIENT.publish(OLED_TOPIC, json.dumps({
            "line1": " ".join(str(l1).split())[:21],
            "line2": " ".join(str(l2).split())[:21]}))
    except Exception:
        pass


def process_utterance(body):
    try:
        import array
        tail = body[44:44 + ((len(body) - 44) & ~1)]
        a = array.array("h"); a.frombytes(tail)
        peak = max((abs(x) for x in a), default=0)
        print(f"[brain] /stt received {len(body)} bytes peak={peak}")
        if peak > 1000:
            try:
                open("/tmp/speech.wav", "wb").write(body)
            except Exception:
                pass
    except Exception:
        print(f"[brain] /stt received {len(body)} bytes")
    heard = stt(body)
    if heard:
        print(f"[brain] heard: {heard!r}")
        _h = heard.lower()
        if "piper" not in _h and "robot" not in _h:
            print(f"[brain] ignored (no wake word): {heard!r}")
            return
        _show("You: " + heard, "thinking...")
        # strip the wake word so the model doesn't echo it back
        heard_clean = re.sub(r"(?i)\b(hey\s+)?(piper|robot)\b", " ", heard)
        heard_clean = " ".join(heard_clean.split()).strip(" ,.!?;:'\"")
        if heard_clean:
            reply = vision_reply() if _is_look(heard_clean) else llm_reply(heard_clean)
        else:
            reply = llm("Someone just said your name to get your attention. Reply in ONE short "
                        "sarcastic sentence (max 8 words). Do not say your name.", 20) or "Yeah? What do you want?"
        reply = " ".join(re.sub(r"(?i)\bpiper\b", "", reply or "").split())
        if reply and CLIENT:
            CLIENT.publish(SAY_TOPIC, reply)
            _show("You: " + heard, "Reply: " + reply)
            print(f"[brain] reply -> {reply!r}")


def _run_utterance(body):
    try:
        process_utterance(body)
    finally:
        with _CONVO:
            _CONVO_STATE["busy"] = False
            _CONVO_STATE["last"] = time.time()


def start_http_server():
    class Handler(http.server.SimpleHTTPRequestHandler):
        def __init__(self, *a, **kw):
            super().__init__(*a, directory=AUDIO_DIR, **kw)

        def log_message(self, *a):
            pass

        def do_POST(self):
            if self.path.split("?")[0] != "/stt":
                self.send_error(404)
                return
            try:
                n = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                n = 0
            body = self.rfile.read(n) if n > 0 else b""
            self.send_response(200)
            self.end_headers()
            self.wfile.write(b"ok")
            with _CONVO:
                if _CONVO_STATE["busy"] or (time.time() - _CONVO_STATE["last"]) < _COOLDOWN:
                    print("[brain] /stt dropped (busy/cooldown)")
                    return
                _CONVO_STATE["busy"] = True
            try:
                open("/tmp/convo_active", "w").write(str(time.time()))
            except Exception:
                pass
            threading.Thread(target=_run_utterance, args=(body,), daemon=True).start()

    httpd = http.server.ThreadingHTTPServer(("", HTTP_PORT), Handler)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()


def on_connect(client, userdata, flags, rc, properties=None):
    print(f"[brain] connected to {MQTT_HOST}:{rc}, subscribing {SAY_TOPIC}")
    client.subscribe(SAY_TOPIC, 0)


def on_message(client, userdata, msg):
    text = msg.payload.decode("utf-8", "replace").strip()
    if not text:
        return
    threading.Thread(target=_speak, args=(client, text), daemon=True).start()


def _speak(client, text):
    with _SPEAK_LOCK:                       # one clip at a time
        global _TTS_SEQ
        _TTS_SEQ += 1
        name = f"tts_{_TTS_SEQ % 20}.wav"
        path = os.path.join(AUDIO_DIR, name)
        print(f"[brain] say: {text!r}")
        if not tts(text, path):
            print("[brain] no TTS (install espeak-ng or piper)")
            return
        url = f"http://{BRAIN_IP}:{HTTP_PORT}/{name}"
        client.publish(f"tsn/cmd/{DEVICE_ID}/audio", json.dumps({"url": url}))
        print(f"[brain] -> audio {url}")


def main():
    _preload_piper()
    global CLIENT
    print(f"[brain] HTTP {BRAIN_IP}:{HTTP_PORT} serving {AUDIO_DIR}")
    start_http_server()

    try:
        client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    except AttributeError:
        client = mqtt.Client()
    if MQTT_USER:
        client.username_pw_set(MQTT_USER, MQTT_PASS)
    client.on_connect = on_connect
    client.on_message = on_message
    client.connect(MQTT_HOST, 1883, 60)
    CLIENT = client
    client.loop_forever()


if __name__ == "__main__":
    main()
