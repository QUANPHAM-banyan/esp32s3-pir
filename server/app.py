import os
import time
import json
import threading
from datetime import datetime
from flask import Flask, request, jsonify, Response, render_template_string, send_from_directory
app = Flask(__name__)

# File lưu danh sách thẻ RFID
RFID_DB_FILE = os.path.join(os.path.dirname(__file__), "rfid_cards.json")
PIR_CONFIG_FILE = os.path.join(os.path.dirname(__file__), "pir_config.json")

def load_pir_action():
    try:
        with open(PIR_CONFIG_FILE, "r") as f:
            return int(json.load(f).get("action", 0))
    except (OSError, ValueError, TypeError):
        return 0

def save_pir_action(action):
    with open(PIR_CONFIG_FILE, "w") as f:
        json.dump({"action": action}, f, indent=2)

pir_action = load_pir_action()

def load_rfid_cards():
    if os.path.exists(RFID_DB_FILE):
        try:
            with open(RFID_DB_FILE, "r") as f:
                return json.load(f)
        except Exception:
            pass
    return []

def save_rfid_cards(cards):
    try:
        with open(RFID_DB_FILE, "w") as f:
            json.dump(cards, f, indent=2)
    except Exception as e:
        print(f"Error saving RFID cards: {e}")

# Trạng thái hệ thống trong bộ nhớ
device_state = {
    "device_id": "esp32s3cam",
    "pir": False,
    "gas": False,
    "rain": False,
    "door_unlocked": False,
    "fan": False,
    "lamp": False,
    "temp": 0.0,
    "hum": 0.0,
    "uptime": 0,
    "last_seen": 0,
    "online": False
}

device_commands = {
    "fan": 0,
    "lamp": 0,
    # None means there is no door command waiting for the ESP32. Door values
    # 0 and 1 are one-shot commands (lock now / unlock for the configured time).
    "door": None,
    "buzzer": 0,
    "rfid_scan": 0
}
device_commands["pir_action"] = pir_action
rfid_scan_seq = 0
rfid_pending_name = None
rfid_scan_result = None

latest_jpeg_frame = None
latest_frame_time = 0
latest_frame_seq = 0
frame_condition = threading.Condition()

raw_jpeg_frame = None
raw_frame_seq = 0
raw_condition = threading.Condition()

ai_state = {
    "available": False,
    "enabled": True,
    "person_count": 0,
    "last_log_time": 0.0,
    "device": "cpu"
}
yolo_model = None

rfid_whitelist = load_rfid_cards()
event_logs = []

def add_log(msg):
    ts = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    event_logs.insert(0, f"[{ts}] {msg}")
    if len(event_logs) > 50:
        event_logs.pop()

add_log("SYSTEM INITIALIZED")

def init_yolo_worker():
    global yolo_model
    try:
        import cv2
        import numpy as np
        import torch
        from ultralytics import YOLO

        model_name = os.environ.get("YOLO_MODEL", "yolov8n.pt")
        if torch.cuda.is_available():
            ai_state["device"] = "cuda:0"
        elif hasattr(torch.backends, "mps") and torch.backends.mps.is_available():
            ai_state["device"] = "mps"
        else:
            ai_state["device"] = "cpu"

        yolo_model = YOLO(model_name)
        ai_state["available"] = True
        add_log(f"YOLO READY ({model_name} on {ai_state['device']})")
    except Exception as e:
        ai_state["available"] = False
        add_log(f"YOLO DISABLED: {e}")
        return

    def yolo_worker_loop():
        global latest_jpeg_frame, latest_frame_time, latest_frame_seq
        processed_seq = 0
        while True:
            with raw_condition:
                raw_condition.wait_for(lambda: raw_frame_seq != processed_seq, timeout=2.0)
                if raw_frame_seq == processed_seq or raw_jpeg_frame is None:
                    continue
                raw_data = raw_jpeg_frame
                processed_seq = raw_frame_seq

            if not ai_state["enabled"]:
                with frame_condition:
                    latest_jpeg_frame = raw_data
                    latest_frame_time = time.time()
                    latest_frame_seq += 1
                    frame_condition.notify_all()
                ai_state["person_count"] = 0
                continue

            try:
                arr = np.frombuffer(raw_data, dtype=np.uint8)
                img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
                if img is None:
                    continue

                results = yolo_model.predict(
                    img,
                    classes=[0],
                    conf=0.45,
                    imgsz=320,
                    device=ai_state["device"],
                    verbose=False
                )

                person_count = 0
                if results and len(results) > 0 and results[0].boxes is not None:
                    boxes = results[0].boxes
                    person_count = len(boxes)
                    for box in boxes:
                        x1, y1, x2, y2 = map(int, box.xyxy[0].tolist())
                        conf = float(box.conf[0])
                        cv2.rectangle(img, (x1, y1), (x2, y2), (0, 255, 0), 2)
                        label = f"Person {conf:.2f}"
                        (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)
                        ty = max(y1, th + 6)
                        cv2.rectangle(img, (x1, ty - th - 6), (x1 + tw + 4, ty), (0, 255, 0), -1)
                        cv2.putText(img, label, (x1 + 2, ty - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1, cv2.LINE_AA)

                ai_state["person_count"] = person_count
                now = time.time()
                if person_count > 0 and (now - ai_state["last_log_time"]) > 10.0:
                    ai_state["last_log_time"] = now
                    add_log(f"AI DETECTED: {person_count} PERSON(S)")

                ok, enc = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 80])
                out_bytes = enc.tobytes() if ok else raw_data
            except Exception as e:
                print(f"YOLO inference error: {e}")
                out_bytes = raw_data

            with frame_condition:
                latest_jpeg_frame = out_bytes
                latest_frame_time = time.time()
                latest_frame_seq += 1
                frame_condition.notify_all()

    t = threading.Thread(target=yolo_worker_loop, daemon=True)
    t.start()

init_yolo_worker()

# =========================================================================
# API DÀNH CHO ESP32-S3
# =========================================================================

@app.route('/api/device/status', methods=['POST'])
def device_status():
    global device_state
    data = request.get_json(silent=True) or {}
    pir_now = bool(data.get("pir", False))
    if pir_now != device_state["pir"]:
        add_log(f"PIR: {'PHÁT HIỆN CHUYỂN ĐỘNG' if pir_now else 'KHÔNG CÒN CHUYỂN ĐỘNG'}")
    device_state["pir"] = pir_now
    device_state["gas"] = bool(data.get("gas", False))
    device_state["rain"] = bool(data.get("rain", False))

    door_now = bool(data.get("door", False))
    if device_state.get("door_unlocked") and not door_now:
        add_log("ESP32: DOOR LOCKED (RELAY 2 OFF)")
    elif not device_state.get("door_unlocked") and door_now:
        add_log("ESP32: DOOR UNLOCKED (RELAY 2 ON)")

    device_state["door_unlocked"] = door_now
    device_state["fan"] = bool(data.get("fan", False))
    device_state["lamp"] = bool(data.get("lamp", False))
    device_state["temp"] = float(data.get("temp", 0.0))
    device_state["hum"] = float(data.get("hum", 0.0))
    device_state["uptime"] = int(data.get("uptime", 0))
    device_state["last_seen"] = time.time()
    device_state["online"] = True
    return jsonify({"status": "OK"})

@app.route('/api/device/command', methods=['GET'])
def device_command():
    snapshot = dict(device_commands)
    # Consume a one-shot door command. Returning 0 here used to make the ESP32
    # interpret an idle poll as an explicit lock command, closing the relay
    # about one sync interval after RFID or web unlock.
    device_commands["door"] = None
    return jsonify(snapshot)

@app.route('/api/device/camera/upload', methods=['POST'])
def camera_upload():
    global raw_jpeg_frame, raw_frame_seq
    global latest_jpeg_frame, latest_frame_time, latest_frame_seq
    data = request.data
    with raw_condition:
        raw_jpeg_frame = data
        raw_frame_seq += 1
        raw_condition.notify_all()

    if not (ai_state["available"] and ai_state["enabled"]):
        with frame_condition:
            latest_jpeg_frame = data
            latest_frame_time = time.time()
            latest_frame_seq += 1
            frame_condition.notify_all()
    return jsonify({"status": "OK", "bytes": len(data)})

@app.route('/api/device/rfid/check', methods=['POST'])
def rfid_check():
    data = request.get_json(silent=True) or {}
    uid = data.get("uid", "").strip().upper()
    matched_card = None
    for c in rfid_whitelist:
        c_uid = (c.get("uid", "") if isinstance(c, dict) else c).strip().upper()
        if c_uid == uid and uid:
            matched_card = c
            break
    authorized = matched_card is not None
    card_name = matched_card.get("name", "") if isinstance(matched_card, dict) else ""
    if authorized:
        label = f"{card_name} ({uid})" if card_name else f"UID: {uid}"
        add_log(f"ACCESS GRANTED - {label}")
        device_commands["door"] = 1
    else:
        add_log(f"ACCESS DENIED - UNKNOWN UID: {uid}")
    return jsonify({"authorized": authorized, "name": card_name})

@app.route('/api/device/rfid/enroll', methods=['POST'])
def rfid_enroll():
    global rfid_scan_result
    data = request.get_json(silent=True) or {}
    uid = data.get("uid", "").strip().upper()
    exists = any((c.get("uid", "") if isinstance(c, dict) else c).strip().upper() == uid for c in rfid_whitelist)
    rfid_scan_result = {"uid": uid, "name": rfid_pending_name, "exists": exists}
    add_log(f"RFID SCAN: {uid} ({'EXISTS' if exists else 'NEW'})")
    return jsonify({"status": "RECEIVED", "exists": exists})

@app.route('/api/web/rfid/scan', methods=['POST'])
def web_rfid_scan():
    global rfid_pending_name, rfid_scan_result, rfid_scan_seq
    name = (request.get_json(silent=True) or {}).get("name", "").strip()
    if not name:
        return jsonify({"status": "INVALID_NAME"}), 400
    rfid_pending_name = name
    rfid_scan_result = None
    rfid_scan_seq += 1
    device_commands["rfid_scan"] = rfid_scan_seq
    add_log(f"RFID REGISTER MODE: {name} (seq={rfid_scan_seq})")
    return jsonify({"status": "OK", "seq": rfid_scan_seq})

@app.route('/api/web/rfid/result', methods=['GET'])
def web_rfid_result():
    return jsonify(rfid_scan_result or {"status": "WAITING"})

@app.route('/api/web/rfid/confirm', methods=['POST'])
def web_rfid_confirm():
    global rfid_pending_name, rfid_scan_result
    data = request.get_json(silent=True) or {}
    uid = data.get("uid", "").strip().upper()
    save = bool(data.get("save"))
    if save and uid and rfid_pending_name:
        if any((c.get("uid", "") if isinstance(c, dict) else c).strip().upper() == uid for c in rfid_whitelist):
            return jsonify({"status": "EXISTS"})
        rfid_whitelist.append({"uid": uid, "name": rfid_pending_name})
        save_rfid_cards(rfid_whitelist)
        add_log(f"RFID ADDED: {rfid_pending_name} ({uid})")
    else:
        add_log("RFID REGISTER CANCELLED - DEFAULT MODE")
    rfid_pending_name = None
    rfid_scan_result = None
    device_commands["rfid_scan"] = 0
    return jsonify({"status": "OK"})

# =========================================================================
# API DÀNH CHO WEB DASHBOARD
# =========================================================================

@app.route('/api/web/state', methods=['GET'])
def web_state():
    is_online = (time.time() - device_state["last_seen"]) < 6
    device_state["online"] = is_online
    return jsonify({
        "device": device_state,
        "commands": device_commands,
        "pir_action": pir_action,
        "rfid_cards": [({"uid":c,"name":""} if isinstance(c,str) else c) for c in rfid_whitelist],
        "logs": event_logs[:20],
        "has_camera": (latest_jpeg_frame is not None and (time.time() - latest_frame_time) < 15),
        "frame_age": round(time.time() - latest_frame_time, 1) if latest_frame_time > 0 else -1,
        "ai": {
            "available": ai_state["available"],
            "enabled": ai_state["enabled"],
            "person_count": ai_state["person_count"]
        }
    })

@app.route('/api/web/pir-config', methods=['POST'])
def web_pir_config():
    global pir_action
    data = request.get_json(silent=True) or {}
    try:
        action = int(data.get("action", 0))
    except (ValueError, TypeError):
        return jsonify({"status": "INVALID_ACTION"}), 400
    if action not in (0, 1, 2, 3):
        return jsonify({"status": "INVALID_ACTION"}), 400
    try:
        save_pir_action(action)
    except OSError:
        return jsonify({"status": "SAVE_FAILED"}), 500
    pir_action = action
    device_commands["pir_action"] = action
    labels = {0: "TẮT", 1: "ĐÈN", 2: "QUẠT", 3: "CÒI"}
    add_log(f"PIR ACTION SET: {labels[action]}")
    return jsonify({"status": "OK", "action": action})

@app.route('/api/web/ai/toggle', methods=['POST'])
def web_ai_toggle():
    ai_state["enabled"] = not ai_state["enabled"]
    if not ai_state["enabled"]:
        ai_state["person_count"] = 0
    add_log(f"AI YOLO: {'ON' if ai_state['enabled'] else 'OFF'}")
    return jsonify({"status": "OK", "enabled": ai_state["enabled"]})

@app.route('/api/web/command', methods=['POST'])
def web_command():
    data = request.get_json(silent=True) or {}
    for key in ["fan", "lamp", "door", "buzzer", "rfid_enroll"]:
        if key in data:
            val = int(data[key])
            device_commands[key] = val
            add_log(f"COMMAND SET: {key.upper()} = {val}")
    return jsonify({"status": "OK", "commands": device_commands})

@app.route('/api/web/rfid/add', methods=['POST'])
def web_rfid_add():
    data = request.get_json(silent=True) or {}
    uid = data.get("uid", "").strip().upper()
    if uid and uid not in [c.upper() for c in rfid_whitelist]:
        rfid_whitelist.append(uid)
        save_rfid_cards(rfid_whitelist)
        add_log(f"MANUAL RFID ADDED: {uid}")
        return jsonify({"status": "OK"})
    return jsonify({"status": "EXISTS_OR_INVALID"}), 400

@app.route('/api/web/rfid/delete', methods=['POST'])
def web_rfid_delete():
    data = request.get_json(silent=True) or {}
    uid = data.get("uid", "").strip().upper()
    cards_upper = [(c.get("uid","") if isinstance(c,dict) else c).upper() for c in rfid_whitelist]
    if uid in cards_upper:
        idx = cards_upper.index(uid)
        removed = rfid_whitelist.pop(idx)
        save_rfid_cards(rfid_whitelist)
        add_log(f"RFID DELETED: {removed}")
        return jsonify({"status": "OK"})
    return jsonify({"status": "NOT_FOUND"}), 404

# =========================================================================
# LUỒNG VIDEO & SNAPSHOT
# =========================================================================

def generate_mjpeg_stream():
    last_seq = -1
    while True:
        with frame_condition:
            frame_condition.wait_for(lambda: latest_frame_seq != last_seq, timeout=2.0)
            frame = latest_jpeg_frame
            last_seq = latest_frame_seq
        if frame:
            header = (
                b'--frame\r\n'
                b'Content-Type: image/jpeg\r\n'
                b'Content-Length: ' + str(len(frame)).encode() + b'\r\n\r\n'
            )
            yield header + frame + b'\r\n'

@app.route('/stream')
def video_stream():
    resp = Response(generate_mjpeg_stream(), mimetype='multipart/x-mixed-replace; boundary=frame')
    resp.headers['Cache-Control'] = 'no-cache, no-store, must-revalidate'
    resp.headers['Pragma'] = 'no-cache'
    resp.headers['Expires'] = '0'
    resp.headers['X-Accel-Buffering'] = 'no'
    return resp

@app.route('/snapshot')
def video_snapshot():
    if latest_jpeg_frame:
        return Response(latest_jpeg_frame, mimetype='image/jpeg')
    return Response(b'', status=404)

# =========================================================================
# GIAO DIỆN NỀN TRẮNG - ĐƠN GIẢN - PHẲNG - KHÔNG ĐỔ BÓNG - KHÔNG DÙNG ICON
# =========================================================================

HTML_DASHBOARD = """<!DOCTYPE html>
<html lang="en">
<head>
    <meta charset="utf-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>ESP32-S3 System</title>
    <link rel="icon" type="image/png" href="/favicon.ico?v=1">
    <style>
        * {
            box-sizing: border-box;
            margin: 0;
            padding: 0;
        }
        body {
            background-color: #ffffff;
            color: #000000;
            font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Helvetica, Arial, sans-serif;
            font-size: 13px;
            line-height: 1.5;
            padding: 24px 20px;
        }
        .container {
            max-width: 960px;
            margin: 0 auto;
        }
        header {
            border-bottom: 1px solid #000000;
            padding-bottom: 12px;
            margin-bottom: 24px;
            display: flex;
            justify-content: space-between;
            align-items: flex-end;
            flex-wrap: wrap;
            gap: 12px;
        }
        .title {
            font-size: 16px;
            font-weight: 700;
            letter-spacing: 0.5px;
            text-transform: uppercase;
        }
        .meta {
            font-size: 12px;
            color: #555555;
            text-align: right;
        }
        .status-badge {
            display: inline-block;
            padding: 2px 6px;
            border: 1px solid #000000;
            font-size: 11px;
            font-weight: 600;
            text-transform: uppercase;
        }
        .status-badge.online {
            background-color: #000000;
            color: #ffffff;
        }
        .status-badge.offline {
            background-color: #ffffff;
            color: #777777;
            border-color: #cccccc;
        }

        .grid {
            display: grid;
            grid-template-columns: 1fr;
            gap: 24px;
        }
        @media (min-width: 768px) {
            .grid {
                grid-template-columns: 1.15fr 1fr;
            }
        }

        .panel {
            border: 1px solid #e0e0e0;
            background-color: #ffffff;
            padding: 16px;
        }
        .panel-header {
            font-size: 12px;
            font-weight: 700;
            letter-spacing: 0.5px;
            text-transform: uppercase;
            border-bottom: 1px solid #eeeeee;
            padding-bottom: 8px;
            margin-bottom: 14px;
            display: flex;
            justify-content: space-between;
            color: #222222;
        }
        .pir-config-row { display: flex; align-items: center; gap: 8px; margin-top: 12px; font-size: 12px; }
        .pir-config-row select { font: inherit; padding: 6px 8px; border: 1px solid #cccccc; background: #ffffff; }

        /* CAMERA */
        .camera-container {
            width: 100%;
            aspect-ratio: 4 / 3;
            background-color: #fafafa;
            border: 1px solid #e0e0e0;
            display: flex;
            align-items: center;
            justify-content: center;
            overflow: hidden;
            position: relative;
        }
        .camera-stream {
            width: 100%;
            height: 100%;
            object-fit: contain;
            display: block;
        }
        .camera-placeholder {
            color: #888888;
            font-size: 12px;
            text-align: center;
        }
        .camera-overlay {
            position: absolute;
            top: 6px;
            left: 6px;
            background: #ffffff;
            border: 1px solid #cccccc;
            padding: 2px 6px;
            font-size: 10px;
            font-weight: 600;
        }

        /* SENSORS */
        .sensor-table {
            width: 100%;
            border-collapse: collapse;
        }
        .sensor-table tr {
            border-bottom: 1px solid #f0f0f0;
        }
        .sensor-table tr:last-child {
            border-bottom: none;
        }
        .sensor-table td {
            padding: 8px 0;
        }
        .sensor-label {
            color: #555555;
            font-size: 12px;
        }
        .sensor-value {
            text-align: right;
            font-weight: 600;
            font-size: 13px;
        }
        .tag {
            display: inline-block;
            padding: 2px 6px;
            font-size: 11px;
            font-weight: 600;
            border: 1px solid #000000;
        }
        .tag.active {
            background-color: #000000;
            color: #ffffff;
            border-color: #000000;
        }
        .tag.idle {
            background-color: #ffffff;
            color: #777777;
            border-color: #cccccc;
        }

        /* CONTROLS */
        .controls-grid {
            display: grid;
            grid-template-columns: 1fr 1fr;
            gap: 8px;
        }
        .btn {
            background-color: #ffffff;
            color: #000000;
            border: 1px solid #cccccc;
            padding: 10px 12px;
            font-family: inherit;
            font-size: 11px;
            font-weight: 600;
            cursor: pointer;
            text-align: left;
            display: flex;
            justify-content: space-between;
            align-items: center;
            transition: background 0.15s, border-color 0.15s;
        }
        .btn:hover {
            border-color: #000000;
            background-color: #f7f7f7;
        }
        .btn.active {
            background-color: #000000;
            color: #ffffff;
            border-color: #000000;
        }

        /* RFID */
        .rfid-input-group {
            display: flex;
            gap: 6px;
            margin-bottom: 10px;
        }
        .text-input {
            flex: 1;
            background: #ffffff;
            border: 1px solid #cccccc;
            color: #000000;
            font-family: inherit;
            font-size: 12px;
            padding: 7px 10px;
            text-transform: uppercase;
        }
        .text-input:focus {
            outline: none;
            border-color: #000000;
        }
        .btn-action {
            background: #ffffff;
            color: #000000;
            border: 1px solid #cccccc;
            padding: 7px 12px;
            font-family: inherit;
            font-size: 11px;
            font-weight: 600;
            text-transform: uppercase;
            cursor: pointer;
            transition: all 0.15s;
        }
        .btn-action:hover {
            border-color: #000000;
            background-color: #f7f7f7;
        }
        .btn-action.active {
            background: #000000;
            color: #ffffff;
            border-color: #000000;
        }

        .rfid-list {
            list-style: none;
            max-height: 120px;
            overflow-y: auto;
            border: 1px solid #eeeeee;
        }
        .rfid-item {
            padding: 6px 10px;
            border-bottom: 1px solid #f5f5f5;
            display: flex;
            justify-content: space-between;
            align-items: center;
            font-size: 12px;
        }
        .rfid-item:last-child {
            border-bottom: none;
        }
        .btn-del {
            background: none;
            border: none;
            color: #888888;
            cursor: pointer;
            font-family: inherit;
            font-size: 11px;
            padding: 0 4px;
        }
        .btn-del:hover {
            color: #000000;
            text-decoration: underline;
        }

        /* LOGS */
        .log-box {
            font-size: 11px;
            color: #555555;
            max-height: 150px;
            overflow-y: auto;
            border: 1px solid #eeeeee;
            padding: 8px 10px;
            background: #fafafa;
        }
        .log-line {
            padding: 2px 0;
            border-bottom: 1px solid #f0f0f0;
            white-space: nowrap;
            overflow: hidden;
            text-overflow: ellipsis;
        }
        body { background: #effdff; color: #164653; padding: clamp(14px, 3vw, 36px); font-size: 14px; }
        .container { max-width: 1240px; }
        header { border: 0; margin-bottom: 20px; padding: 0; }
        .title { font-size: clamp(18px, 2.5vw, 28px); letter-spacing: 0; text-transform: none; }
        .meta, .sensor-label, .log-box, .camera-placeholder { color: #397080; }
        .grid { gap: 20px; align-items: start; }
        @media (min-width: 850px) { .grid { grid-template-columns: minmax(0, 1.2fr) minmax(0, 1fr); } }
        .grid > div { min-width: 0; }
        .panel { background: #d7f5fa; border: 0; border-radius: 18px; padding: clamp(14px, 2vw, 24px); }
        .panel-header { color: #175568; border: 0; padding: 0; margin-bottom: 16px; font-size: 13px; }
        .camera-container { border: 0; border-radius: 12px; background: #bceaf2; }
        .camera-overlay, .status-badge, .tag, .btn, .btn-action, .text-input,
        .pir-config-row select, .rfid-list, .log-box { border: 0; border-radius: 9px; }
        .camera-overlay, .status-badge.offline, .tag.idle, .btn, .btn-action,
        .text-input, .pir-config-row select { background: #edfcff; color: #245768; }
        .status-badge.online, .tag.active, .btn.active, .btn-action.active { background: #087e98; color: white; }
        .sensor-table tr, .rfid-item, .log-line { border-color: #bee9f0; }
        .sensor-table td { padding: 10px 0; }
        .controls-grid { gap: 10px; }
        .btn, .btn-action { padding: 12px; font-size: 13px; }
        .btn:hover, .btn-action:hover { background: #b6eaf3; color: #164653; }
        .log-box, .rfid-list { background: #e9fbfe; }
        .log-box { max-height: 220px; padding: 12px; }
        .text-input:focus, button:focus-visible, select:focus-visible { outline: 2px solid #087e98; outline-offset: 2px; }
        @media (max-width: 480px) {
            .controls-grid { grid-template-columns: 1fr; }
            .meta { text-align: left; }
            .panel-header, .pir-config-row { flex-wrap: wrap; }
        }
        * { border-radius: 0 !important; }
        .sensor-tiles { display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 10px; width: 66.667%; margin: 0 auto 12px; }
        @media (max-width: 600px) { .sensor-tiles { width: 100%; } }
        .sensor-tile { aspect-ratio: 1; display: flex; flex-direction: column; align-items: center; justify-content: center; gap: 8px; background: #edfcff; color: #164653; text-align: center; padding: 8px; min-width: 0; }
        .sensor-tile > span { font-size: 13px; font-weight: 600; }
        .sensor-tile strong { font-size: clamp(16px, 2.5vw, 28px); }
        .sensor-tile strong.active, .sensor-tile strong.idle { background: transparent; color: inherit; border: 0; }
        #humidity-drop { width: 34px; height: 41px; transform-origin: center; }
        @media (min-width: 850px) {
            .grid { grid-template-columns: minmax(0, 1fr) minmax(0, 1.2fr); }
            .grid > div:first-child { grid-column: 2; grid-row: 1; }
            .grid > div:nth-child(2) { grid-column: 1; grid-row: 1; }
        }
    </style>
</head>
<body>
    <div class="container">
        <header>
            <div>
                <div class="title">ESP32-S3 Camera & Control</div>
            </div>
            <div class="meta">
                <div>Trạng thái: <span id="conn-badge" class="status-badge offline">Đang kết nối...</span></div>
                <div id="last-seen-text" style="margin-top: 2px;">--</div>
            </div>
        </header>

        <div class="grid">
            <!-- CỘT TRÁI: CAMERA STREAM & NHẬT KÝ -->
            <div>
                <div class="panel">
                    <div class="panel-header">
                        <span>Hình ảnh Camera</span>
                        <span>
                            <span id="ai-badge" style="margin-right: 8px;">AI: --</span>
                            <button id="btn-ai-toggle" class="btn-del" onclick="toggleAI()" style="border: 1px solid #cccccc; padding: 1px 6px; margin-right: 8px; text-decoration: none; color: #000000;">[AI: Bật]</button>
                            <span id="cam-info">Chờ tín hiệu</span>
                        </span>
                    </div>
                    <div class="camera-container">
                        <img id="stream-img" class="camera-stream" alt="" onerror="handleImgError()" onload="handleImgLoad()" style="display: none;">
                        <div id="cam-placeholder" class="camera-placeholder">Chưa có luồng video</div>
                        <div id="cam-age" class="camera-overlay">Chờ tín hiệu</div>
                    </div>
                </div>

                <div class="panel" style="margin-top: 24px;">
                    <div class="panel-header">
                        <span>Nhật ký sự kiện</span>
                        <span id="log-count">0 sự kiện</span>
                    </div>
                    <div id="log-box" class="log-box">
                        <div class="log-line">Khởi động hệ thống...</div>
                    </div>
                </div>
            </div>

            <!-- CỘT PHẢI: CẢM BIẾN & ĐIỀU KHIỂN & RFID -->
            <div>
                <!-- CẢM BIẾN -->
                <div class="panel">
                    <div class="panel-header">
                        <span>Cảm biến</span>
                        <span>Trực tiếp</span>
                    </div>
                    <div class="sensor-tiles">
                        <div id="temp-tile" class="sensor-tile"><span>Nhiệt độ</span><strong><span id="val-temp">--</span> °C</strong></div>
                        <div class="sensor-tile"><span>Độ ẩm</span><svg id="humidity-drop" viewBox="0 0 40 48" aria-hidden="true"><path d="M20 2 C15 12 3 24 3 32 A17 15 0 0 0 37 32 C37 24 25 12 20 2Z" fill="#168cbb"/></svg><strong><span id="val-hum">--</span> %</strong></div>
                        <div id="gas-tile" class="sensor-tile"><span>Khí gas (MQ-2)</span><strong id="val-gas">An toàn</strong></div>
                        <div class="sensor-tile"><span>Cảm biến mưa</span><strong id="val-rain">Khô</strong></div>
                    </div>
                    <table class="sensor-table">
                        <tr>
                            <td class="sensor-label">Chuyển động (PIR)</td>
                            <td class="sensor-value"><span id="val-pir" class="tag idle">Không phát hiện</span></td>
                        </tr>
                        <tr>
                            <td class="sensor-label">Thời gian hoạt động</td>
                            <td class="sensor-value"><span id="val-uptime">--</span> s</td>
                        </tr>
                    </table>
                    <div class="pir-config-row">
                        <label for="pir-action">Khi PIR phát hiện:</label>
                        <select id="pir-action" onchange="savePirAction(this.value)">
                            <option value="0">Không làm gì</option>
                            <option value="1">Bật đèn</option>
                            <option value="2">Bật quạt</option>
                            <option value="3">Bật còi</option>
                        </select>
                    </div>
                    <div style="font-size:11px;color:#666;margin-top:6px">Thiết bị tự tắt khi PIR không còn phát hiện chuyển động.</div>
                </div>

                <!-- ĐIỀU KHIỂN CÔNG TẮC -->
                <div class="panel" style="margin-top: 24px;">
                    <div class="panel-header">
                        <span>Điều khiển thiết bị</span>
                    </div>
                    <div class="controls-grid">
                        <button id="btn-lamp" class="btn" onclick="toggleActuator('lamp')">
                            <span>Đèn (Relay 1 - LE1)</span>
                            <span id="txt-lamp">[Tắt]</span>
                        </button>
                        <button id="btn-door" class="btn" onclick="triggerDoor()">
                            <span>Cửa (Relay 2 - LE2)</span>
                            <span id="txt-door">[Đang khóa]</span>
                        </button>
                        <button id="btn-fan" class="btn" onclick="toggleActuator('fan')">
                            <span>Quạt (Relay 3 - LE3)</span>
                            <span id="txt-fan">[Tắt]</span>
                        </button>
                        <button id="btn-buzzer" class="btn" onclick="toggleActuator('buzzer')">
                            <span>Còi (Buzzer & LED)</span>
                            <span id="txt-buzzer">[Tắt]</span>
                        </button>
                    </div>
                </div>

                <!-- QUẢN LÝ THẺ RFID -->
                <div class="panel" style="margin-top: 24px;">
                    <div class="panel-header">
                        <span>Thẻ RFID</span>
                        <span id="rfid-count">0 thẻ</span>
                    </div>
                    <div class="rfid-input-group">
                        <input id="input-uid" type="text" class="text-input" placeholder="Nhập tên người dùng">
                        <button id="btn-rfid-add" class="btn-action" onclick="addRfidCard()">Thêm thẻ</button>
                    </div>
                    <ul id="rfid-list" class="rfid-list">
                        <li class="rfid-item"><span>Đang tải...</span></li>
                    </ul>
                </div>
            </div>
        </div>
    </div>

    <script>
        let currentCommands = {};

        function handleImgError() {
            document.getElementById('stream-img').style.display = 'none';
            document.getElementById('cam-placeholder').style.display = 'block';
            document.getElementById('cam-info').innerText = 'Mất tín hiệu';
        }

        function handleImgLoad() {
            document.getElementById('stream-img').style.display = 'block';
            document.getElementById('cam-placeholder').style.display = 'none';
            document.getElementById('cam-info').innerText = 'Đang nhận tín hiệu';
        }

        async function fetchSystemState() {
            try {
                const res = await fetch('/api/web/state');
                if (!res.ok) throw new Error('Network error');
                const data = await res.json();
                renderUI(data);
            } catch (err) {
                const badge = document.getElementById('conn-badge');
                badge.className = 'status-badge offline';
                badge.innerText = 'Mất kết nối';
            }
        }

        function renderUI(data) {
            const dev = data.device;
            currentCommands = data.commands;

            // Header status
            const badge = document.getElementById('conn-badge');
            if (dev.online) {
                badge.className = 'status-badge online';
                badge.innerText = 'Online';
                document.getElementById('last-seen-text').innerText = 'Đang hoạt động';
            } else {
                badge.className = 'status-badge offline';
                badge.innerText = 'Offline';
                document.getElementById('last-seen-text').innerText = 'Không có phản hồi';
            }

            // Sensors
            document.getElementById('val-temp').innerText = dev.temp > 0 ? dev.temp.toFixed(1) : '--';
            document.getElementById('val-hum').innerText = dev.hum > 0 ? dev.hum.toFixed(1) : '--';
            const tempLevel = Math.max(0, Math.min(1, (dev.temp - 20) / 20));
            document.getElementById('temp-tile').style.background = dev.temp > 0 ? `hsl(${120 * (1 - tempLevel)} 65% 75%)` : '#edfcff';
            const humidity = Math.max(0, Math.min(100, dev.hum || 0));
            document.getElementById('humidity-drop').style.transform = `scale(${0.45 + humidity / 100 * 0.85})`;
            document.getElementById('gas-tile').style.background = dev.gas ? '#ef7777' : '#a9e8b2';
            document.getElementById('val-uptime').innerText = dev.uptime ? dev.uptime : '--';

            updateTag('val-gas', dev.gas, 'Nguy hiểm', 'An toàn');
            updateTag('val-rain', dev.rain, 'Có mưa', 'Khô');
            updateTag('val-pir', dev.pir, 'Có chuyển động', 'Không phát hiện');
            const pirSelect = document.getElementById('pir-action');
            if (document.activeElement !== pirSelect) pirSelect.value = String(data.pir_action ?? 0);

            // Controls
            currentDevState = dev;
            if (doorRemaining <= 0) {
                updateDoorUI();
            }
            updateBtn('btn-fan', 'txt-fan', currentCommands.fan, '[Bật]', '[Tắt]');
            updateBtn('btn-lamp', 'txt-lamp', currentCommands.lamp, '[Bật]', '[Tắt]');
            updateBtn('btn-buzzer', 'txt-buzzer', currentCommands.buzzer, '[Bật]', '[Tắt]');
            

            // AI YOLO status
            if (data.ai) {
                const aiBadge = document.getElementById('ai-badge');
                const btnAi = document.getElementById('btn-ai-toggle');
                if (!data.ai.available) {
                    aiBadge.innerText = 'AI: Chưa cài';
                    btnAi.style.display = 'none';
                } else {
                    btnAi.style.display = 'inline-block';
                    btnAi.innerText = data.ai.enabled ? '[AI: Bật]' : '[AI: Tắt]';
                    aiBadge.innerText = data.ai.enabled ? `Người: ${data.ai.person_count}` : 'AI: Đang tắt';
                }
            }

            // Camera age & dynamic stream attach
            const img = document.getElementById('stream-img');
            const placeholder = document.getElementById('cam-placeholder');
            if (data.has_camera) {
                document.getElementById('cam-age').innerText = 'Độ trễ: ' + data.frame_age + 's';
                if (!img.dataset.live) {
                    img.dataset.live = '1';
                    img.src = '/stream?t=' + Date.now();
                }
            } else {
                document.getElementById('cam-age').innerText = 'Chờ khung hình';
                delete img.dataset.live;
                img.removeAttribute('src');
                img.style.display = 'none';
                placeholder.style.display = 'block';
                document.getElementById('cam-info').innerText = 'Chờ tín hiệu';
            }

            // RFID List
            const listEl = document.getElementById('rfid-list');
            document.getElementById('rfid-count').innerText = data.rfid_cards.length + ' thẻ';
            listEl.innerHTML = data.rfid_cards.map(c => {
                const uid = (typeof c === 'string') ? c : (c.uid || '');
                const name = (typeof c === 'object' && c.name) ? c.name : '';
                const label = name ? `${name} (${uid})` : uid;
                return `
                    <li class="rfid-item">
                        <span>${label}</span>
                        <button class="btn-del" onclick="deleteRfidCard('${uid}')">[Xóa]</button>
                    </li>
                `;
            }).join('');

            // Logs
            const logBox = document.getElementById('log-box');
            document.getElementById('log-count').innerText = data.logs.length + ' sự kiện';
            logBox.innerHTML = data.logs.map(l => `<div class="log-line">${l}</div>`).join('');
        }

        function updateTag(elId, isActive, textActive, textIdle) {
            const el = document.getElementById(elId);
            if (isActive) {
                el.className = 'tag active';
                el.innerText = textActive;
            } else {
                el.className = 'tag idle';
                el.innerText = textIdle;
            }
        }

        function updateBtn(btnId, txtId, state, onText, offText) {
            const btn = document.getElementById(btnId);
            const txt = document.getElementById(txtId);
            if (state) {
                btn.className = 'btn active';
                txt.innerText = onText;
            } else {
                btn.className = 'btn';
                txt.innerText = offText;
            }
        }

        async function postCommand(payload) {
            await fetch('/api/web/command', {
                method: 'POST',
                headers: {'Content-Type': 'application/json'},
                body: JSON.stringify(payload)
            });
            fetchSystemState();
        }

        async function savePirAction(action) {
            const response = await fetch('/api/web/pir-config', {
                method: 'POST',
                headers: {'Content-Type': 'application/json'},
                body: JSON.stringify({action: Number(action)})
            });
            if (!response.ok) {
                alert('Không lưu được cấu hình PIR.');
                fetchSystemState();
                return;
            }
            fetchSystemState();
        }

        function toggleActuator(name) {
            const current = currentCommands[name] || 0;
            postCommand({ [name]: current ? 0 : 1 });
        }

        let doorTimer = null;
        let doorRemaining = 0;
        let currentDevState = null;

        function triggerDoor() {
            if (doorRemaining > 0) {
                // Nếu đang mở mà người dùng bấm lần nữa -> Khóa ngay lập tức
                if (doorTimer) clearInterval(doorTimer);
                doorTimer = null;
                doorRemaining = 0;
                postCommand({ door: 0 });
                updateDoorUI();
                return;
            }
            postCommand({ door: 1 });
            doorRemaining = 20;
            updateDoorUI();
            if (doorTimer) clearInterval(doorTimer);
            doorTimer = setInterval(() => {
                doorRemaining--;
                if (doorRemaining <= 0) {
                    clearInterval(doorTimer);
                    doorTimer = null;
                    postCommand({ door: 0 }); // Tự động phát lệnh khóa sau đúng 20s
                }
                updateDoorUI();
            }, 1000);
        }

        function updateDoorUI() {
            const btn = document.getElementById('btn-door');
            const txt = document.getElementById('txt-door');
            const isUnlocked = (doorRemaining > 0) || (currentDevState && currentDevState.door_unlocked);
            if (isUnlocked) {
                btn.className = 'btn active';
                txt.innerText = doorRemaining > 0 ? `[Mở: ${doorRemaining}s]` : '[Đang mở]';
            } else {
                btn.className = 'btn';
                txt.innerText = '[Đang khóa]';
            }
        }

        let rfidScanning = false;

        async function addRfidCard() {
            if (rfidScanning) return;
            const input = document.getElementById('input-uid');
            const btn = document.getElementById('btn-rfid-add');
            const name = input.value.trim();
            if (!name) return alert('Vui lòng nhập tên người dùng.');

            rfidScanning = true;
            btn.disabled = true;
            btn.innerText = 'Đang chờ quét thẻ...';

            const finishScan = () => {
                rfidScanning = false;
                btn.disabled = false;
                btn.innerText = 'Thêm thẻ';
                input.value = '';
                fetchSystemState();
            };

            try {
                await fetch('/api/web/rfid/scan', {
                    method: 'POST',
                    headers: {'Content-Type': 'application/json'},
                    body: JSON.stringify({ name })
                });

                const poll = async () => {
                    if (!rfidScanning) return;
                    const result = await (await fetch('/api/web/rfid/result')).json();
                    if (!result.uid) return setTimeout(poll, 700);

                    if (result.exists) {
                        const again = confirm('Thẻ đã tồn tại!\\n\\nBấm OK để quét lại thẻ khác.\\nBấm Cancel để hủy và quay về chế độ mặc định.');
                        if (again) {
                            await fetch('/api/web/rfid/scan', {
                                method: 'POST',
                                headers: {'Content-Type': 'application/json'},
                                body: JSON.stringify({ name })
                            });
                            return setTimeout(poll, 700);
                        } else {
                            await fetch('/api/web/rfid/confirm', {
                                method: 'POST',
                                headers: {'Content-Type': 'application/json'},
                                body: JSON.stringify({ uid: result.uid, save: false })
                            });
                            finishScan();
                            return;
                        }
                    }

                    const save = confirm(`Bạn có muốn lưu ${name} vào mã thẻ ${result.uid} này không?`);
                    await fetch('/api/web/rfid/confirm', {
                        method: 'POST',
                        headers: {'Content-Type': 'application/json'},
                        body: JSON.stringify({ uid: result.uid, save })
                    });
                    finishScan();
                };
                poll();
            } catch (e) {
                finishScan();
            }
        }

        async function toggleAI() {
            await fetch('/api/web/ai/toggle', { method: 'POST' });
            fetchSystemState();
        }

        async function deleteRfidCard(uid) {
            if (!confirm('Xóa mã thẻ ' + uid + '?')) return;
            await fetch('/api/web/rfid/delete', {
                method: 'POST',
                headers: {'Content-Type': 'application/json'},
                body: JSON.stringify({ uid: uid })
            });
            fetchSystemState();
        }

        setInterval(fetchSystemState, 1500);
        fetchSystemState();
    </script>
</body>
</html>
"""

@app.route('/')
def dashboard():
    return render_template_string(HTML_DASHBOARD)

@app.route('/favicon.ico')
def favicon():
    return send_from_directory(
        os.path.dirname(os.path.abspath(__file__)),
        'icon.png',
        mimetype='image/png'
    )

if __name__ == '__main__':
    port = int(os.environ.get("PORT", 5555))
    app.run(host='0.0.0.0', port=port, threaded=True)
