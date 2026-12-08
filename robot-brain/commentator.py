#!/usr/bin/env python3
"""Robot commentator — Piper talks about her environment on her own.

Piper is the sarcastic, foul-mouthed home robot; every line here is *her*
speaking to her human, never a neutral narrator.

Behaviour:
  * Every INTERVAL s (default 30 min): announce the EXACT readings and give a
    sarcastic, actionable suggestion (humidifier / open window / heating / cooling).
  * Random cyclical drops: every RANDOM_MIN..RANDOM_MAX s a short sarcastic remark.
  * On PIR motion (rising edge): a sarcastic reaction (always fires).

Lines are spoken by the brain (robot/say) and mirrored on the esp32-01 OLED.
While the human is chatting (recent /stt) the periodic & random remarks pause;
motion reactions still fire.

Env: MQTT_HOST/USER/PASS, DEVICE_ID, SAY_TOPIC, OLED_TOPIC,
     OLLAMA_URL, LLM_MODEL (qwen2.5:1.5b), INTERVAL (1800),
     RANDOM_MIN (600), RANDOM_MAX (1200)
"""
import os
import re
import json
import time
import random

import base64
import io
import threading

try:
    from PIL import Image
except Exception:
    Image = None

import requests
import paho.mqtt.client as mqtt

MQTT_HOST = os.environ.get("MQTT_HOST", "192.168.0.183")
MQTT_USER = os.environ.get("MQTT_USER", "wtsn")
MQTT_PASS = os.environ.get("MQTT_PASS", "")
DEVICE_ID = os.environ.get("DEVICE_ID", "esp32-01")
SAY_TOPIC = os.environ.get("SAY_TOPIC", "robot/say")
OLED_TOPIC = os.environ.get("OLED_TOPIC", f"tsn/cmd/{DEVICE_ID}/display")
OLLAMA_URL = os.environ.get("OLLAMA_URL", "http://localhost:11434")
LLM_MODEL = os.environ.get("LLM_MODEL", "qwen2.5:1.5b")
INTERVAL = float(os.environ.get("INTERVAL", "1800"))     # 30 minutes
RANDOM_MIN = float(os.environ.get("RANDOM_MIN", "600"))
RANDOM_MAX = float(os.environ.get("RANDOM_MAX", "1200"))
CAM_URL = os.environ.get("CAM_URL", "")
VLM_MODEL = os.environ.get("VLM_MODEL", "moondream")
VLM_URL = os.environ.get("VLM_URL", OLLAMA_URL)
VISION_MOTION = os.environ.get("VISION_MOTION", "1") == "1"
VM_INTERVAL = float(os.environ.get("VM_INTERVAL", "6"))
VM_THRESHOLD = float(os.environ.get("VM_THRESHOLD", "14"))
VM_COOLDOWN = float(os.environ.get("VM_COOLDOWN", "45"))

SENSORS = {}
MOTION = {"flag": False}
VM = {"trigger": 0.0}

PERSONA = ("You are Piper, a sarcastic, foul-mouthed home robot talking to your human. "
           "You may swear and be rude for comedy. Always speak as Piper.")

FALLBACK_RANDOM = [
    "I'm not saying you're lazy, but the dust is putting up a fight.",
    "Another thrilling day of watching you exist. I'm thrilled. Really.",
    "I could be doing rocket science, but no, I live here with you.",
    "Reminder: I am the smartest thing in this house, and it's not close.",
    "If you need me, I'll be over here quietly judging everything you do.",
    "Your plants are thirsty. So is my patience, and it's running drier.",
    "I'd tell you a joke, but you'd probably laugh at the wrong time.",
    "Ah yes, the sweet sound of you ignoring me again.",
]

FALLBACK_MOTION = [
    "Oh great, something's moving. How exciting. Not.",
    "Who's creeping around now? I have sensors, genius.",
    "Movement detected. Try not to break anything, human.",
    "Oh look, a walking disaster. Hi there.",
]


def on_connect(c, u, flags, rc, props=None):
    c.subscribe("tsn/sensors", 0)


def on_message(c, u, msg):
    try:
        d = json.loads(msg.payload.decode("utf-8", "replace"))
    except Exception:
        return
    if d.get("id") != DEVICE_ID:
        return
    for s in d.get("sensors", []):
        sid = s.get("sensor_id")
        if sid is None:
            continue
        val = s.get("value")
        if sid == "pir1":
            cur = 1 if val else 0
            if cur == 1 and SENSORS.get("pir1", 0) == 0:
                MOTION["flag"] = True          # rising edge
            SENSORS["pir1"] = cur
        else:
            SENSORS[sid] = val


def llm(prompt, npred):
    try:
        r = requests.post(f"{OLLAMA_URL}/api/generate", timeout=60, json={
            "model": LLM_MODEL, "prompt": prompt, "stream": False, "keep_alive": -1,
            "options": {"num_predict": npred, "temperature": 0.95}})
        return r.json().get("response", "").strip()
    except Exception as e:
        print(f"[commentator] llm err: {e}")
        return ""


def exact_readings():
    parts = []
    if SENSORS.get("temp1") is not None:
        parts.append(f"temperature {SENSORS['temp1']} degrees Celsius")
    if SENSORS.get("hum1") is not None:
        parts.append(f"humidity {SENSORS['hum1']} percent")
    if SENSORS.get("press1") is not None:
        parts.append(f"pressure {SENSORS['press1']} hectopascals")
    if SENSORS.get("light1") is not None:
        parts.append(f"light {SENSORS['light1']} lux")
    return parts


def advice_items():
    items = []
    t = SENSORS.get("temp1")
    if t is not None:
        if t >= 26:
            a = "open a window or turn on the air cooling"
        elif t <= 19:
            a = "turn up the heat"
        else:
            a = "it's comfortable, leave the heating alone"
        items.append((f"temperature {t} degrees", a))
    h = SENSORS.get("hum1")
    if h is not None:
        if h < 35:
            a = "start the humidifier"
        elif h > 65:
            a = "open a window or use a dehumidifier"
        else:
            a = "humidity is fine, do nothing"
        items.append((f"humidity {h} percent", a))
    p = SENSORS.get("press1")
    if p is not None:
        if p < 1000:
            a = "pressure is low, a storm may be near, shut the windows"
        elif p > 1030:
            a = "high pressure, calm weather, relax"
        else:
            a = "pressure is normal, no action"
        items.append((f"pressure {p} hectopascals", a))
    l = SENSORS.get("light1")
    if l is not None:
        if l < 50:
            a = "it's dark, turn on a light"
        elif l > 800:
            a = "it's bright, maybe close the curtains"
        else:
            a = "lighting is fine, nothing to do"
        items.append((f"light {l} lux", a))
    return items


def periodic_comment():
    items = advice_items()
    if not items:
        return ""
    facts = "; ".join(f"{r} -> {a}" for r, a in items)
    cap = cam_caption()
    vis = f" The camera also sees: {cap}." if cap else ""
    prompt = (f"{PERSONA} Current readings, each with your suggested action: {facts}.{vis} "
              "Briefly give each value and its action, weave in what the camera sees if present, "
              "be sarcastic and funny, under 60 words total.")
    out = llm(prompt, 210)
    if not out:
        out = "; ".join(f"{r}: {a}" for r, a in items) + "." + (f" I can see {cap}." if cap else "")
    return out


def random_comment():
    prompt = PERSONA + (" Say ONE short, random, sarcastic, funny remark about humans, "
                        "life, or being a robot (max 20 words).")
    return llm(prompt, 30) or random.choice(FALLBACK_RANDOM)


def motion_comment():
    cap = cam_caption()
    vis = f" The camera shows: {cap}." if cap else ""
    prompt = PERSONA + (" You just detected someone moving nearby." + vis +
                        " React in ONE short, sarcastic, funny sentence (max 20 words).")
    return llm(prompt, 32) or random.choice(FALLBACK_MOTION)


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
        b64 = base64.b64encode(r.content).decode()
        r = requests.post(f"{VLM_URL}/api/generate", timeout=150, json={
            "model": VLM_MODEL, "prompt": "Describe what is visible in this photo in one short sentence.",
            "images": [b64], "stream": False, "keep_alive": -1, "options": {"num_predict": 48}})
        return r.json().get("response", "").strip()
    except Exception as e:
        print(f"[commentator] cam/vlm err: {e}")
        return ""


def two_lines(text, width=16):
    text = text.strip()
    if len(text) <= width:
        return text, ""
    words = text.split()
    l1 = ""
    while words and len((l1 + " " + words[0]).strip()) <= width:
        l1 = (l1 + " " + words.pop(0)).strip()
    return l1[:width], " ".join(words)[:width]


def speak(client, text, force=False):
    if not force:
        try:
            if time.time() - os.path.getmtime("/tmp/convo_active") < 20:
                print("[commentator] convo active, skip")
                return
        except OSError:
            pass
    text = re.sub(r'^["\']|["\']$', "", text).strip()
    if not text:
        return
    print(f"[commentator] {text}")
    client.publish(SAY_TOPIC, text)
    l1, l2 = two_lines(text)
    client.publish(OLED_TOPIC, json.dumps({"line1": l1, "line2": l2}))


def _grab_small():
    if Image is None:
        return None
    try:
        r = requests.get(CAM_URL, timeout=8)
        r.raise_for_status()
        im = Image.open(io.BytesIO(r.content)).convert("L").resize((32, 24))
        return list(im.getdata())
    except Exception:
        return None


def vision_motion_loop(client):
    baseline = None
    while True:
        time.sleep(VM_INTERVAL)
        cur = _grab_small()
        if cur is None:
            continue
        if baseline is not None:
            diff = sum(abs(a - b) for a, b in zip(cur, baseline)) / len(cur)
            if diff >= VM_THRESHOLD and (time.time() - VM["trigger"]) > VM_COOLDOWN:
                VM["trigger"] = time.time()
                print(f"[commentator] vision motion diff={diff:.1f}")
                speak(client, motion_comment(), force=True)
                baseline = cur
                continue
        baseline = cur


def main():
    try:
        client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    except AttributeError:
        client = mqtt.Client()
    if MQTT_USER:
        client.username_pw_set(MQTT_USER, MQTT_PASS)
    client.on_connect = on_connect
    client.on_message = on_message
    client.connect(MQTT_HOST, 1883, 60)
    client.loop_start()
    if CAM_URL:
        threading.Thread(target=cam_caption, daemon=True).start()  # warm VLM
    if CAM_URL and VISION_MOTION and Image is not None:
        threading.Thread(target=vision_motion_loop, args=(client,), daemon=True).start()

    print(f"[commentator] up; LLM={LLM_MODEL}, report every {INTERVAL}s, "
          f"random {RANDOM_MIN}-{RANDOM_MAX}s")
    time.sleep(3)
    next_report = time.time() + INTERVAL
    next_rand = time.time() + random.uniform(RANDOM_MIN, RANDOM_MAX)
    while True:
        if MOTION["flag"]:
            MOTION["flag"] = False
            speak(client, motion_comment(), force=True)
        now = time.time()
        if now >= next_report:
            speak(client, periodic_comment())
            next_report = now + INTERVAL
        if now >= next_rand:
            speak(client, random_comment())
            next_rand = now + random.uniform(RANDOM_MIN, RANDOM_MAX)
        time.sleep(0.5)


if __name__ == "__main__":
    main()
