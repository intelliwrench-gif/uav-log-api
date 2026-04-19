from fastapi import FastAPI, UploadFile, File, HTTPException
from fastapi.responses import HTMLResponse
from fastapi.middleware.cors import CORSMiddleware
from pymavlink import mavutil
from collections import Counter
from uuid import uuid4
import tempfile
import os
import math

app = FastAPI(title="UAV Flight Log Parser API", version="1.0.0")

app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)

LOGS = {}
JOBS = {}


def to_float(value):
    try:
        if value is None:
            return None
        v = float(value)
        if math.isnan(v) or math.isinf(v):
            return None
        return v
    except Exception:
        return None


def get_first_existing(dct, keys):
    for key in keys:
        if key in dct and dct[key] is not None:
            return dct[key]
    return None


def compute_health_score(flags):
    score = 100
    penalties = {
        "battery_voltage_low": 15,
        "battery_sag_detected": 10,
        "high_vibration": 15,
        "gps_weak": 15,
        "aggressive_attitude": 5,
    }
    for flag in flags:
        score -= penalties.get(flag, 0)
    return max(score, 0)


def parse_bin_file(file_path):
    mlog = mavutil.mavlink_connection(file_path)

    msg_counts = Counter()

    first_time_us = None
    last_time_us = None

    max_roll = None
    max_pitch = None

    min_voltage = None
    max_current = None
    first_voltage = None
    last_voltage = None

    max_sats = None
    min_sats = None
    min_hdop = None
    gps_fix_types = set()

    max_vibe = None

    modes = []
    seen_modes = set()

    total_messages = 0

    while True:
        msg = mlog.recv_match(blocking=False)
        if msg is None:
            break

        total_messages += 1
        msg_type = msg.get_type()
        msg_counts[msg_type] += 1

        d = msg.to_dict()

        time_us = get_first_existing(d, ["TimeUS"])
        if time_us is not None:
            try:
                time_us = int(time_us)
                if first_time_us is None:
                    first_time_us = time_us
                last_time_us = time_us
            except Exception:
                pass

        if msg_type == "ATT":
            roll = to_float(get_first_existing(d, ["Roll"]))
            pitch = to_float(get_first_existing(d, ["Pitch"]))

            if roll is not None:
                roll_abs = abs(roll)
                if max_roll is None or roll_abs > max_roll:
                    max_roll = roll_abs

            if pitch is not None:
                pitch_abs = abs(pitch)
                if max_pitch is None or pitch_abs > max_pitch:
                    max_pitch = pitch_abs

        elif msg_type in ["BAT", "BATT", "CURR"]:
            voltage = to_float(get_first_existing(d, ["Volt", "Voltage", "V"]))
            current = to_float(get_first_existing(d, ["Curr", "Current", "A"]))

            if voltage is not None:
                if first_voltage is None:
                    first_voltage = voltage
                last_voltage = voltage
                if min_voltage is None or voltage < min_voltage:
                    min_voltage = voltage

            if current is not None:
                if max_current is None or current > max_current:
                    max_current = current

        elif msg_type == "GPS":
            sats = to_float(get_first_existing(d, ["NSats", "Sats"]))
            hdop = to_float(get_first_existing(d, ["HDop", "Hdop"]))
            fix_type = get_first_existing(d, ["Status", "FixType"])

            if sats is not None:
                sats = int(sats)
                if max_sats is None or sats > max_sats:
                    max_sats = sats
                if min_sats is None or sats < min_sats:
                    min_sats = sats

            if hdop is not None:
                if min_hdop is None or hdop < min_hdop:
                    min_hdop = hdop

            if fix_type is not None:
                gps_fix_types.add(str(fix_type))

        elif msg_type == "VIBE":
            vx = to_float(get_first_existing(d, ["VibeX"]))
            vy = to_float(get_first_existing(d, ["VibeY"]))
            vz = to_float(get_first_existing(d, ["VibeZ"]))
            vals = [v for v in [vx, vy, vz] if v is not None]
            if vals:
                local_max = max(vals)
                if max_vibe is None or local_max > max_vibe:
                    max_vibe = local_max

        elif msg_type == "MODE":
            mode_name = get_first_existing(d, ["Mode", "ModeNum"])
            if mode_name is not None:
                mode_name = str(mode_name)
                if mode_name not in seen_modes:
                    seen_modes.add(mode_name)
                    modes.append(mode_name)

    flags = []

    if min_voltage is not None and min_voltage < 20.0:
        flags.append("battery_voltage_low")

    if first_voltage is not None and min_voltage is not None:
        if (first_voltage - min_voltage) > 1.5:
            flags.append("battery_sag_detected")

    if max_vibe is not None and max_vibe > 30:
        flags.append("high_vibration")

    if min_sats is not None and min_sats < 10:
        flags.append("gps_weak")

    if (max_roll is not None and max_roll > 45) or (max_pitch is not None and max_pitch > 30):
        flags.append("aggressive_attitude")

    duration_s = None
    if first_time_us is not None and last_time_us is not None and last_time_us >= first_time_us:
        duration_s = round((last_time_us - first_time_us) / 1_000_000, 2)

    summary = {
        "vehicle_type": "Unknown",
        "firmware_version": "Unknown",
        "duration_s": duration_s,
        "health_score": compute_health_score(flags),
        "flags": flags,
        "message_count": total_messages,
        "message_types": dict(msg_counts),
        "modes_seen": modes,
        "gps": {
            "max_sats": max_sats,
            "min_sats": min_sats,
            "min_hdop": min_hdop,
            "fix_types_seen": sorted(list(gps_fix_types)),
        },
        "battery": {
            "first_voltage_v": first_voltage,
            "last_voltage_v": last_voltage,
            "min_voltage_v": min_voltage,
            "max_current_a": max_current,
        },
        "attitude": {
            "max_roll_deg": max_roll,
            "max_pitch_deg": max_pitch,
        },
        "vibration": {
            "max_vibe": max_vibe,
        },
    }

    return summary


@app.get("/health")
def health():
    return {"status": "ok"}


@app.get("/privacy", response_class=HTMLResponse)
def privacy():
    return """
    <html>
      <head><title>Privacy Policy</title></head>
      <body>
        <h1>Privacy Policy</h1>
        <p>This API is for private testing of UAV BIN log parsing.</p>
        <p>Uploaded files are processed for analysis only.</p>
      </body>
    </html>
    """


@app.post("/v1/logs")
async def upload_log(file: UploadFile = File(...)):
    if not file.filename.lower().endswith(".bin"):
        raise HTTPException(status_code=400, detail="Only .BIN files are supported")

    log_id = f"log_{uuid4().hex}"
    job_id = f"job_{uuid4().hex}"

    suffix = os.path.splitext(file.filename)[1]
    with tempfile.NamedTemporaryFile(delete=False, suffix=suffix) as tmp:
        contents = await file.read()
        tmp.write(contents)
        tmp_path = tmp.name

    JOBS[job_id] = {
        "job_id": job_id,
        "log_id": log_id,
        "status": "processing",
        "progress": 10,
    }

    try:
        summary = parse_bin_file(tmp_path)

        LOGS[log_id] = {
            "log_id": log_id,
            "file_name": file.filename,
            "file_path": tmp_path,
            "summary": {
                "log_id": log_id,
                "file_name": file.filename,
                **summary,
            },
        }

        JOBS[job_id] = {
            "job_id": job_id,
            "log_id": log_id,
            "status": "completed",
            "progress": 100,
        }

        return {
            "log_id": log_id,
            "job_id": job_id,
            "status": "completed",
        }

    except Exception as e:
        JOBS[job_id] = {
            "job_id": job_id,
            "log_id": log_id,
            "status": "failed",
            "progress": 100,
            "error": str(e),
        }
        raise HTTPException(status_code=500, detail=f"Parsing failed: {str(e)}")


@app.get("/v1/jobs/{job_id}")
def get_job_status(job_id: str):
    if job_id not in JOBS:
        raise HTTPException(status_code=404, detail="Job not found")
    return JOBS[job_id]


@app.get("/v1/logs/{log_id}/summary")
def get_flight_summary(log_id: str):
    if log_id not in LOGS:
        raise HTTPException(status_code=404, detail="Log not found")
    return LOGS[log_id]["summary"]