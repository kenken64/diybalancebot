#!/usr/bin/env python3
"""
Collect telemetry and parameters from the BalanceBot firmware and optionally
send a concise, structured prompt to an LLM for tuning advice.

Works without third-party deps. If `requests` or `openai` are installed, the
script will use them; otherwise it falls back to stdlib HTTP and prints the
prompt (dry-run).
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
import math
import statistics
from typing import Any, Dict, List, Optional, Tuple

# --- Optional dotenv for .env support ---
HAVE_DOTENV = False
try:
    from dotenv import load_dotenv  # type: ignore
    HAVE_DOTENV = True
except Exception:
    pass

# --- Lightweight HTTP helpers (requests optional) ---
try:
    import requests  # type: ignore
    HAVE_REQUESTS = True
except Exception:
    import urllib.request
    import urllib.error
    HAVE_REQUESTS = False


def http_get_json(url: str, timeout: float = 5.0) -> Any:
    if HAVE_REQUESTS:
        r = requests.get(url, timeout=timeout)
        r.raise_for_status()
        return r.json()
    else:
        req = urllib.request.Request(url, headers={"Accept": "application/json"})
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            data = resp.read()
            return json.loads(data.decode("utf-8"))


def http_post_json(url: str, body: Dict[str, Any], timeout: float = 5.0) -> Any:
    payload = json.dumps(body).encode("utf-8")
    if HAVE_REQUESTS:
        r = requests.post(url, data=payload, headers={"Content-Type": "application/json"}, timeout=timeout)
        r.raise_for_status()
        return r.json()
    else:
        import urllib.request
        req = urllib.request.Request(url, data=payload, method="POST", headers={"Content-Type": "application/json"})
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            data = resp.read()
            return json.loads(data.decode("utf-8"))


# --- Data collection ---

def collect_snapshot(base: str) -> Dict[str, Any]:
    params = http_get_json(f"{base}/api/parameters")
    status = http_get_json(f"{base}/api/status")
    logs = http_get_json(f"{base}/api/logs")
    return {"parameters": params, "status": status, "logs": logs}


def sample_status_stream(base: str, duration_s: float, rate_hz: float) -> List[Dict[str, Any]]:
    if duration_s <= 0 or rate_hz <= 0:
        return []
    interval = 1.0 / rate_hz
    samples: List[Dict[str, Any]] = []
    t0 = time.time()
    while True:
        now = time.time()
        if now - t0 >= duration_s:
            break
        try:
            s = http_get_json(f"{base}/api/status")
            s["_captured_at"] = time.time()
            samples.append(s)
        except Exception as e:
            # keep going; intermittent failures are okay
            samples.append({"error": str(e), "_captured_at": time.time()})
        # sleep to maintain approximate rate
        elapsed = time.time() - now
        to_sleep = max(0.0, interval - elapsed)
        time.sleep(to_sleep)
    return samples


# --- Metrics & analysis ---

def compute_metrics(snapshot: Dict[str, Any], stream: List[Dict[str, Any]]) -> Dict[str, Any]:
    # Prefer longer stream data; fall back to logs; else single status
    time_series: List[Tuple[float, float, float, float, float, bool]] = []
    # Structure: (t, angle, ang_vel, motor, pos, is_balancing)

    if stream:
        t0 = stream[0].get("timestamp", 0.0)
        for e in stream:
            if "angle" in e and "motor_speed" in e:
                t = float(e.get("timestamp", 0.0) - t0)
                time_series.append((t, float(e["angle"]), float(e.get("angular_velocity", 0.0)), float(e["motor_speed"]), float(e.get("position", 0.0)), bool(e.get("is_balancing", False))))
    elif snapshot.get("logs", {}).get("logs"):
        # Logs array from device (limited to ~100 entries)
        logs = snapshot["logs"]["logs"]
        t0 = logs[0].get("timestamp", 0.0) if logs else 0.0
        for e in logs:
            time_series.append((float(e.get("timestamp", 0.0) - t0), float(e.get("angle", 0.0)), float(e.get("angular_velocity", 0.0)), float(e.get("motor_speed", 0.0)), float(e.get("position", 0.0)), bool(e.get("is_balancing", False))))
    else:
        # Single-point metrics from status
        s = snapshot.get("status", {})
        time_series.append((0.0, float(s.get("angle", 0.0)), float(s.get("angular_velocity", 0.0)), float(s.get("motor_speed", 0.0)), float(s.get("position", 0.0)), bool(s.get("is_balancing", False))))

    angles = [x[1] for x in time_series]
    ang_vel = [x[2] for x in time_series]
    motors = [x[3] for x in time_series]
    is_bal = [x[5] for x in time_series]

    def safe_stats(arr: List[float]) -> Dict[str, float]:
        if not arr:
            return {"mean": 0.0, "std": 0.0, "rms": 0.0, "min": 0.0, "max": 0.0}
        mean = statistics.fmean(arr)
        std = statistics.pstdev(arr) if len(arr) > 1 else 0.0
        rms = math.sqrt(statistics.fmean([a*a for a in arr]))
        return {"mean": mean, "std": std, "rms": rms, "min": min(arr), "max": max(arr)}

    motor_sat = 0.0
    if motors:
        near_limit = sum(1 for m in motors if abs(m) >= 240.0)
        motor_sat = near_limit / len(motors)

    zero_crossings = 0
    for i in range(1, len(angles)):
        if angles[i-1] == 0:
            continue
        if (angles[i-1] < 0 and angles[i] > 0) or (angles[i-1] > 0 and angles[i] < 0):
            zero_crossings += 1
    osc_rate_hz = 0.0
    if time_series and zero_crossings >= 2:
        duration = time_series[-1][0] - time_series[0][0]
        osc_rate_hz = (zero_crossings / 2.0) / max(duration, 1e-6)

    metrics = {
        "series_points": len(time_series),
        "angle": safe_stats(angles),
        "angular_velocity": safe_stats(ang_vel),
        "motor": safe_stats(motors),
        "balance_ratio": sum(1 for b in is_bal if b) / len(is_bal) if is_bal else 0.0,
        "motor_saturation_ratio": motor_sat,
        "oscillation_hz_estimate": osc_rate_hz,
    }
    return metrics


# --- Prompt construction ---

def build_prompt(snapshot: Dict[str, Any], metrics: Dict[str, Any], stream_len: int, context: Dict[str, Any]) -> str:
    params = snapshot.get("parameters", {})
    status = snapshot.get("status", {})

    prompt = f"""
You are helping tune a two-wheeled self-balancing robot (Arduino Uno R4 WiFi) using a 1D Kalman filter and an LQR controller.
Hardware:
- IMU: MPU6050 (I2C)
- Motor driver: L298N, PWM 0..255, symmetric both sides
- Safety: stop if |angle| > max_angle

Estimator (Kalman) parameters:
- Q_angle: {params.get('kf_Q_angle')}
- Q_bias: {params.get('kf_Q_bias')}
- R_measure: {params.get('kf_R_measure')}

Controller (LQR + integral) gains:
- K1: {params.get('lqr_K1')}  (angle)
- K2: {params.get('lqr_K2')}  (angular velocity)
- K3: {params.get('lqr_K3')}  (position)
- K4: {params.get('lqr_K4')}  (velocity)
- Ki: {params.get('lqr_Ki')}  (integral)
- Max motor speed: {params.get('max_motor_speed')}  Max angle: {params.get('max_angle')}

Recent runtime status:
- angle: {status.get('angle')} deg, ang_vel: {status.get('angular_velocity')} deg/s, motor: {status.get('motor_speed')}, pos: {status.get('position')}, is_balancing: {status.get('is_balancing')}
- WiFi RSSI: {status.get('wifi_rssi')}

Observed metrics over the latest {'stream' if stream_len else 'device logs'}:
{json.dumps(metrics, indent=2)}

Goal: Provide concrete tuning advice. Adjust Kalman parameters (Q_angle, Q_bias, R_measure) and LQR gains (K1..K4, Ki) to improve stability. Explain symptoms (e.g., under/over-damped, noise, lag), propose 2-3 specific change sets with rationale, and include a cautious step-by-step test plan.

Constraints:
- Keep output under ~300 words.
- Keep changes realistic for a 100 Hz loop and 8-bit PWM limits.
- If the data is insufficient, say exactly what additional runs are needed (duration, rates, motions) and why.
""".strip()
    return prompt


# --- Optional LLM call (OpenAI) ---

def maybe_call_openai(prompt: str, model: str = "gpt-4o-mini") -> Optional[str]:
    api_key = os.environ.get("OPENAI_API_KEY")
    if not api_key:
        return None
    try:
        # Deferred import so script works without these deps
        from openai import OpenAI  # type: ignore
        # The SDK reads the key from env, but we also pass explicitly to be robust
        client = OpenAI(api_key=api_key)
        resp = client.chat.completions.create(
            model=model,
            messages=[
                {"role": "system", "content": "You are an expert in control systems and embedded robotics."},
                {"role": "user", "content": prompt},
            ],
            temperature=0.2,
        )
        return resp.choices[0].message.content
    except Exception as e:
        return f"LLM call failed: {e}"


# --- CLI ---

def main(argv: Optional[List[str]] = None) -> int:
    p = argparse.ArgumentParser(description="Collect BalanceBot telemetry and request tuning advice from an LLM")
    p.add_argument("--host", default="192.168.0.242", help="Device host or IP (default: 192.168.0.242)")
    p.add_argument("--port", type=int, default=80, help="HTTP port (default: 80)")
    p.add_argument("--sample-duration", type=float, default=10.0, help="Seconds to sample /api/status (default: 10)")
    p.add_argument("--sample-rate", type=float, default=10.0, help="Hz for status sampling (default: 10)")
    p.add_argument("--model", default="gpt-4o-mini", help="OpenAI model (default: gpt-4o-mini)")
    p.add_argument("--no-llm", action="store_true", help="Do not call an LLM; print the prompt instead")
    p.add_argument("--out", default="tools/out", help="Output directory for JSON and advice")
    p.add_argument("--env-file", default=".env", help="Path to .env file with secrets (default: .env)")
    args = p.parse_args(argv)

    # Load env file if present and dotenv available
    if args.env_file and os.path.isfile(args.env_file):
        if HAVE_DOTENV:
            load_dotenv(args.env_file)
        else:
            print(f"[WARN] {args.env_file} found but python-dotenv is not installed. Install it or export env vars.")

    base = f"http://{args.host}:{args.port}"
    os.makedirs(args.out, exist_ok=True)

    print(f"[INFO] Collecting snapshot from {base}")
    snapshot = collect_snapshot(base)
    print(f"[INFO] Sampling status: {args.sample_duration}s @ {args.sample_rate} Hz")
    stream = sample_status_stream(base, args.sample_duration, args.sample_rate)

    metrics = compute_metrics(snapshot, stream)

    meta = {
        "base": base,
        "captured_at": time.time(),
        "stream_points": len(stream),
        "settings": {
            "sample_duration": args.sample_duration,
            "sample_rate": args.sample_rate,
        },
    }

    # Save raw artifacts for reproducibility
    with open(os.path.join(args.out, "snapshot.json"), "w") as f:
        json.dump(snapshot, f, indent=2)
    with open(os.path.join(args.out, "stream.json"), "w") as f:
        json.dump(stream, f, indent=2)
    with open(os.path.join(args.out, "metrics.json"), "w") as f:
        json.dump(metrics, f, indent=2)
    with open(os.path.join(args.out, "meta.json"), "w") as f:
        json.dump(meta, f, indent=2)

    prompt = build_prompt(snapshot, metrics, len(stream), context={})
    with open(os.path.join(args.out, "prompt.txt"), "w") as f:
        f.write(prompt)

    print("[INFO] Data saved to:")
    print(" -", os.path.join(args.out, "snapshot.json"))
    print(" -", os.path.join(args.out, "stream.json"))
    print(" -", os.path.join(args.out, "metrics.json"))
    print(" -", os.path.join(args.out, "prompt.txt"))

    if args.no_llm:
        print("\n[DRY-RUN] Prompt preview:\n\n" + prompt[:1200] + ("..." if len(prompt) > 1200 else ""))
        return 0

    advice = maybe_call_openai(prompt, model=args.model)
    if advice is None:
        print("[WARN] No OPENAI_API_KEY found. Printing prompt instead. Use --no-llm to suppress this warning.")
        print("\n[DRY-RUN] Prompt preview:\n\n" + prompt[:1200] + ("..." if len(prompt) > 1200 else ""))
        return 0

    out_md = os.path.join(args.out, "advice.md")
    with open(out_md, "w") as f:
        f.write("# Tuning Advice\n\n")
        f.write(advice or "(no content)")
    print("[OK] Advice written to:", out_md)
    return 0


if __name__ == "__main__":
    sys.exit(main())
