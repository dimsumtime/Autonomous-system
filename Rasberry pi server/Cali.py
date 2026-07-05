"""
measure.py

Measures everything you need to properly calibrate the bot + the continuous
controller in algorithm.py:
  PHASE A  Data rate    : actual update frequency (Hz) and jitter of the
                          position topics (robot / cube / arena).
  PHASE B  Noise        : how much x/y/angle jump around while the bot is
                          STANDING STILL.
  PHASE C  Forward test : command->reaction latency, driving speed (cm/s)
                          and the correct MARKER_HEADING_OFFSET.
  PHASE D  Turn test    : latency, turn rate (degrees/s) and the correct
                          TURN_SIGN (+1 or -1).

At the end: concrete recommended settings for algorithm.py.
Usage:
  1) Run mv.py so positions start coming in.
  2) Place the robot in the middle with FREE SPACE to drive ~15 cm and
     turn around. Marker 0 (arena) must be in view.
  3) python3 measure.py
"""

import time
import json
import math
import statistics
import paho.mqtt.client as mqtt

# MQTT (same broker as algorithm.py / mv.py)
MQTT_HOST = "192.168.11.253"
MQTT_PORT = 1883
MQTT_USER = ""
MQTT_PASS = ""

ROBOT_ID = 1                 # the physical bot you are measuring

# Measurement settings
RATE_SECONDS   = 8.0         # duration of passive data-rate measurement
NOISE_SECONDS  = 4.0         # duration of noise measurement
FWD_SECONDS    = 1.2         # duration of forward test
TURN_SECONDS   = 1.2         # duration of turn test

MEASURE_FWD    = 45          # % power during the forward test
MEASURE_TURN   = 40          # % power during the turn test (left=+, right=-)

RESEND_S       = 0.25        # resend command to beat the firmware failsafe (1s)
SAMPLE_DT      = 0.005       # poll interval during active tests
SETTLE_S       = 0.6         # settle time after a stop, for a clean baseline

# Math helpers
def parse_decimal(s):
    return float(str(s).replace(",", "."))

def normalize_angle(a):
    while a > 180:  a -= 360
    while a < -180: a += 360
    return a

def circular_mean(degs):
    s = sum(math.sin(math.radians(d)) for d in degs)
    c = sum(math.cos(math.radians(d)) for d in degs)
    return math.degrees(math.atan2(s, c))

def dist(x1, y1, x2, y2):
    return math.hypot(x2 - x1, y2 - y1)


# Shared state
import threading
lock = threading.Lock()

robot_state  = None   # (x, y, angle, arrival_t)
target_state = None   # (x, y, arrival_t)
arena_state  = None   # (x, y, arrival_t)

# arrival times per topic, for the rate measurement
arrivals = {"robot": [], "target": [], "arena": []}
record_arrivals = False

R_TOPIC = f"swarm/robot/{ROBOT_ID}/position"
T_TOPIC = "swarm/robot/target/position"
A_TOPIC = "swarm/robot/arena/position"


def on_connect(client, userdata, flags, rc):
    if rc == 0:
        client.subscribe(R_TOPIC)
        client.subscribe(T_TOPIC)
        client.subscribe(A_TOPIC)
        print(f"[MQTT] Connected, listening on robot {ROBOT_ID}, cube and arena")
    else:
        print(f"[MQTT] Connection failed, code {rc}")


def on_message(client, userdata, msg):
    global robot_state, target_state, arena_state
    now = time.time()
    try:
        data = json.loads(msg.payload.decode())
    except Exception:
        return

    if msg.topic == R_TOPIC:
        try:
            st = (parse_decimal(data["posx"]), parse_decimal(data["posy"]),
                  parse_decimal(data["angle"]), now)
        except (KeyError, ValueError):
            return
        with lock:
            robot_state = st
            if record_arrivals:
                arrivals["robot"].append(now)

    elif msg.topic == T_TOPIC:
        try:
            st = (parse_decimal(data["posx"]), parse_decimal(data["posy"]), now)
        except (KeyError, ValueError):
            return
        with lock:
            target_state = st
            if record_arrivals:
                arrivals["target"].append(now)

    elif msg.topic == A_TOPIC:
        try:
            st = (parse_decimal(data["posx"]), parse_decimal(data["posy"]), now)
        except (KeyError, ValueError):
            return
        with lock:
            arena_state = st
            if record_arrivals:
                arrivals["arena"].append(now)


def snapshot():
    with lock:
        return robot_state


def send_cmd(client, left, right):
    payload = {"left": round(float(left), 1), "right": round(float(right), 1)}
    client.publish(f"swarm/robot/{ROBOT_ID}/cmd", json.dumps(payload))


def stop(client):
    for _ in range(3):
        send_cmd(client, 0, 0)
        time.sleep(0.05)


# Sample during an active movement
def drive_and_sample(client, left, right, duration):
    """Drive (left,right) for 'duration' s, resending against the failsafe,
       and collect ONLY new tracker samples: [(t_rel, x, y, angle), ...]
       with t0 = start."""
    samples = []
    t0 = time.time()
    last_send = 0.0
    last_t = None
    while time.time() - t0 < duration:
        now = time.time()
        if now - last_send > RESEND_S:
            send_cmd(client, left, right)
            last_send = now
        st = snapshot()
        if st is not None and st[3] != last_t:
            last_t = st[3]
            samples.append((now - t0, st[0], st[1], st[2]))
        time.sleep(SAMPLE_DT)
    send_cmd(client, 0, 0)
    return samples


def capture_baseline(seconds=SETTLE_S):
    """Average (x, y, angle) over a short standstill period."""
    end = time.time() + seconds
    xs, ys, angs = [], [], []
    last_t = None
    while time.time() < end:
        st = snapshot()
        if st is not None and st[3] != last_t:
            last_t = st[3]
            xs.append(st[0]); ys.append(st[1]); angs.append(st[2])
        time.sleep(SAMPLE_DT)
    if not xs:
        return None
    return (sum(xs) / len(xs), sum(ys) / len(ys), circular_mean(angs))


def wait_for_robot(timeout=10):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if snapshot() is not None:
            return True
        time.sleep(0.1)
    return False


# PHASE A: data rate
def measure_rates():
    global record_arrivals
    print("\n--- PHASE A: data rate (passive) ---")
    print(f"Measuring for {RATE_SECONDS:.0f} s how often the topics arrive...")
    with lock:
        arrivals["robot"].clear(); arrivals["target"].clear(); arrivals["arena"].clear()
        record_arrivals = True
    time.sleep(RATE_SECONDS)
    with lock:
        record_arrivals = False
        data = {k: list(v) for k, v in arrivals.items()}

    results = {}
    for name, ts in data.items():
        if len(ts) < 2:
            print(f"  {name:7s}: too little data ({len(ts)} messages)")
            results[name] = None
            continue
        dur = ts[-1] - ts[0]
        hz = (len(ts) - 1) / dur if dur > 0 else 0.0
        gaps = [ts[i + 1] - ts[i] for i in range(len(ts) - 1)]
        results[name] = {
            "hz": hz,
            "n": len(ts),
            "gap_mean_ms": statistics.mean(gaps) * 1000,
            "gap_min_ms": min(gaps) * 1000,
            "gap_max_ms": max(gaps) * 1000,
            "gap_std_ms": (statistics.pstdev(gaps) * 1000) if len(gaps) > 1 else 0.0,
        }
        r = results[name]
        print(f"  {name:7s}: {r['hz']:5.1f} Hz  ({r['n']} messages)  "
              f"interval avg={r['gap_mean_ms']:.0f} min={r['gap_min_ms']:.0f} "
              f"max={r['gap_max_ms']:.0f} jitter(std)={r['gap_std_ms']:.0f} ms")
    return results


# PHASE B: noise (bot standing still)
def measure_noise():
    print("\n--- PHASE B: noise (bot STANDING STILL) ---")
    print(f"Measuring the spread of x/y/angle for {NOISE_SECONDS:.0f} s...")
    end = time.time() + NOISE_SECONDS
    xs, ys, angs = [], [], []
    last_t = None
    while time.time() < end:
        st = snapshot()
        if st is not None and st[3] != last_t:
            last_t = st[3]
            xs.append(st[0]); ys.append(st[1]); angs.append(st[2])
        time.sleep(SAMPLE_DT)
    if len(xs) < 3:
        print("  Too little data for a noise measurement.")
        return None
    mx, my = sum(xs) / len(xs), sum(ys) / len(ys)
    ma = circular_mean(angs)
    std_x = (sum((x - mx) ** 2 for x in xs) / len(xs)) ** 0.5
    std_y = (sum((y - my) ** 2 for y in ys) / len(ys)) ** 0.5
    std_a = (sum(normalize_angle(a - ma) ** 2 for a in angs) / len(angs)) ** 0.5
    res = {"std_x": std_x, "std_y": std_y, "std_a": std_a, "n": len(xs)}
    print(f"  position noise: std_x={std_x:.2f} cm  std_y={std_y:.2f} cm  "
          f"(pos-jitter ~{math.hypot(std_x, std_y):.2f} cm)")
    print(f"  angle noise   : std={std_a:.2f} degrees   ({len(xs)} samples)")
    return res


# PHASE C: forward test
def measure_forward(client, pos_noise):
    print("\n--- PHASE C: forward test (latency + speed + offset) ---")
    stop(client)
    time.sleep(SETTLE_S)
    base = capture_baseline()
    if base is None:
        print("  No data. Skipping.")
        return None
    x0, y0, a0 = base
    print(f"  start: x={x0:.1f} y={y0:.1f} marker-angle={a0:.1f}")

    print(f"  driving forward for {FWD_SECONDS:.1f}s (L={MEASURE_FWD} R={MEASURE_FWD})...")
    samples = drive_and_sample(client, MEASURE_FWD, MEASURE_FWD, FWD_SECONDS)
    stop(client)
    if len(samples) < 2:
        print("  Too few samples. Did the robot receive the command?")
        return None

    pos_thr = max(1.5, 3.0 * math.hypot(pos_noise["std_x"], pos_noise["std_y"])) if pos_noise else 1.5
    latency = None
    for (t, x, y, _a) in samples:
        if dist(x0, y0, x, y) > pos_thr:
            latency = t
            break

    t_end, xe, ye, _ = samples[-1]
    total = dist(x0, y0, xe, ye)
    move_time = (t_end - latency) if (latency is not None and t_end > latency) else t_end
    speed = total / move_time if move_time > 0 else 0.0
    travel_dir = math.degrees(math.atan2(ye - y0, xe - x0))
    offset = normalize_angle(travel_dir - a0)

    if latency is not None:
        print(f"  reaction latency (command->movement): {latency * 1000:.0f} ms")
    else:
        print(f"  reaction latency: not detected (moved < {pos_thr:.1f} cm)")
    print(f"  distance covered: {total:.1f} cm  ->  speed ~{speed:.1f} cm/s")
    if total >= 3.0:
        print(f"  travel direction={travel_dir:.1f} degrees -> "
              f">>> MARKER_HEADING_OFFSET = {offset:.1f}")
    else:
        print("  Moved too little for a reliable offset (increase MEASURE_FWD).")
        offset = None
    return {"latency": latency, "speed": speed, "offset": offset, "moved": total}


# PHASE D - turn test
def measure_turn(client, ang_noise):
    print("\n--- PHASE D: turn test (latency + turn rate + TURN_SIGN) ---")
    stop(client)
    time.sleep(SETTLE_S)
    base = capture_baseline()
    if base is None:
        print("  No data. Skipping.")
        return None
    _x0, _y0, a0 = base
    print(f"  start marker-angle={a0:.1f}")

    print(f"  turning for {TURN_SECONDS:.1f}s (L=+{MEASURE_TURN} R=-{MEASURE_TURN})...")
    samples = drive_and_sample(client, MEASURE_TURN, -MEASURE_TURN, TURN_SECONDS)
    stop(client)
    if len(samples) < 2:
        print("  Too few samples. Did the robot receive the command?")
        return None

    # build an unwrapped angle series starting from a0
    cum = a0
    prev = a0
    unwrapped = []
    for (t, _x, _y, a) in samples:
        cum += normalize_angle(a - prev)
        prev = a
        unwrapped.append((t, cum))

    ang_thr = max(3.0, 3.0 * ang_noise["std_a"]) if ang_noise else 3.0
    latency = None
    for (t, c) in unwrapped:
        if abs(c - a0) > ang_thr:
            latency = t
            break

    t_end, c_end = unwrapped[-1]
    change = c_end - a0
    turn_time = (t_end - latency) if (latency is not None and t_end > latency) else t_end
    rate = abs(change) / turn_time if turn_time > 0 else 0.0
    turn_sign = +1 if change > 0 else -1

    if latency is not None:
        print(f"  reaction latency (command->turning): {latency * 1000:.0f} ms")
    else:
        print(f"  reaction latency: not detected (turned < {ang_thr:.1f} degrees)")
    print(f"  turned: {change:+.1f} degrees in {turn_time:.2f}s -> "
          f"turn rate ~{rate:.0f} degrees/s (at {MEASURE_TURN}%)")
    if abs(change) >= 3.0:
        print(f"  command L=+ R=- gave {'increasing' if change > 0 else 'decreasing'} "
              f"angle -> >>> TURN_SIGN = {turn_sign:+d}")
    else:
        print("  Turned too little for a reliable TURN_SIGN (increase MEASURE_TURN).")
        turn_sign = None
    return {"latency": latency, "rate": rate, "turn_sign": turn_sign, "changed": abs(change)}


# Recommendations
def recommend(rates, noise, fwd, turn):
    print("\nRECOMMENDED SETTINGS (algorithm.py) ")

    robot_hz = rates.get("robot")["hz"] if rates.get("robot") else None
    if robot_hz:
        rec_hz = max(5, min(12, int(round(robot_hz))))
        print(f"CONTROL_HZ = {rec_hz}      # don't loop faster than the data "
              f"(~{robot_hz:.1f} Hz)")
    else:
        print("CONTROL_HZ : no robot data received - check ROBOT_ID / mv.py")

    if fwd and fwd.get("offset") is not None:
        print(f"MARKER_HEADING_OFFSET = {fwd['offset']:.1f}")
    if turn and turn.get("turn_sign") is not None:
        print(f"TURN_SIGN = {turn['turn_sign']:+d}")

    # latency verdict determines how aggressively you may steer
    lats = [v["latency"] for v in (fwd, turn) if v and v.get("latency") is not None]
    if lats:
        lat = max(lats)
        print(f"\nMeasured reaction latency: ~{lat * 1000:.0f} ms")
        if lat > 0.30:
            print("  -> HIGH. Keep it calm: MAX_TURN=20, TURN_GAIN=0.35, CONTROL_HZ 8.")
            print("     Consider making mv.py/MQTT faster or more stable.")
        elif lat > 0.15:
            print("  -> Moderate. MAX_TURN=25, TURN_GAIN=0.4 is a good start.")
        else:
            print("  -> Low/good. You can be more aggressive: MAX_TURN 30-35, TURN_GAIN 0.6.")

    if noise:
        pos_j = math.hypot(noise["std_x"], noise["std_y"])
        print(f"\nNoise: position ~{pos_j:.2f} cm, angle ~{noise['std_a']:.2f} degrees.")
        print(f"  Set STOP/GRAB margins wider than {pos_j:.1f} cm so noise "
              "doesn't trigger a false 'arrived'.")
    print("---------------------")


def main():
    client = mqtt.Client()
    client.username_pw_set(MQTT_USER, MQTT_PASS)
    client.on_connect = on_connect
    client.on_message = on_message
    try:
        client.connect(MQTT_HOST, MQTT_PORT)
    except Exception as e:
        print(f"[MQTT] Could not connect: {e}")
        return
    client.loop_start()

    try:
        print("Waiting for tracker data (mv.py must be running, marker in view)...")
        if not wait_for_robot():
            print("No robot position received. Is mv.py running and is ROBOT_ID correct?")
            return

        rates = measure_rates()
        noise = measure_noise()
        fwd = measure_forward(client, noise)
        turn = measure_turn(client, noise)
        recommend(rates, noise, fwd, turn)

    except KeyboardInterrupt:
        print("\nInterrupted.")
    finally:
        stop(client)
        time.sleep(0.2)
        client.loop_stop()
        client.disconnect()
        print("\nDone. Motors stopped.")


if __name__ == "__main__":
    main()