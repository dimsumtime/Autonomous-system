"""
Works together with:
  - mv.py: (publishes positions of robots, cube, arena on the broker)
  - botCode: robot_mqtt_dc.py, listens on swarm/robot/<id>/cmd

Topics:
  IN   swarm/robot/<id>/position     {"posx": "12,2", "posy": "5,3", "angle": "90,0"}
  IN   swarm/robot/target/position   {"posx": "...", "posy": "...", "size": "..."}
  IN   swarm/robot/arena/size        {"x": "...", "y": "..."}   (for sim boundaries)
  OUT  swarm/robot/<id>/cmd          {"left": <-100..100>, "right": <-100..100>}
"""
import sys
import json
import time
import math
import threading
import paho.mqtt.client as mqtt

#  MQTT configuration
MQTT_HOST = "192.168.11.253"   # local broker on the Pi
MQTT_PORT = 1883
MQTT_USER = ""                 # empty = anonymous broker
MQTT_PASS = ""

#  Which physical robot goes to the target
ROBOT_ID = 1                # physical robots = 1, 2 ; sims = 3, 4
#  Calibration
MARKER_HEADING_OFFSET = -3.9  # degrees - measured with measure.py
TURN_SIGN = +1

#  Control parameters PHYSICAL bot - CONTINUOUS control (-100..100)
CONTROL_HZ      = 8      # data arrives at 10 Hz; a bit lower due to high latency
FORWARD_SPEED   = 20     # % power cruise - as slow as possible (while still driving)
TURN_GAIN       = 0.25   # gentle due to high latency
MAX_TURN        = 10     # as low as possible, but still enough torque to pivot
PIVOT_SPEED     = 12     # speed of the ONE wheel during a pivot (halves the turn)

# Tick-pivoting:
ALIGN_DEG  = 20    # |error| <= this -> drive forward; above this -> tick-pivot
TICK_S     = 0.15  # duration of one pivot tick (small = minimal turn per step)
SETTLE_S   = 0.55  # wait time after a tick - MUST be > measured latency (~0.45s)

# Blending forward vs turning based on the heading error:
HEADING_FULL_DEG = 12
HEADING_ZERO_DEG = 35

SLOWDOWN_CM       = 25   # drive slower within this distance
MIN_SPEED_FACTOR  = 0.4

STOP_MARGIN_CM       = 8 # space we leave in front of the cube
ARRIVE_HYSTERESIS_CM = 8 # start driving again once the cube is this much further away

# Picking up the cube and dragging it to the arena marker (id 0):
GRAB_MARGIN_CM    = 2
GRAB_NUDGE_S      = 0.25 # small nudge so the magnet grabs on
GRAB_NUDGE_SPEED  = 25
DELIVER_MARGIN_CM = 6

# Out of frame
RECOVER_SPEED   = 18     # % reverse to get back into view
RECOVER_S       = 0.4    # duration per reverse attempt
RECOVER_MAX     = 8
EDGE_MARGIN_CM  = 12     # within this distance of the arena edge, drive more gently

POS_TIMEOUT_S   = 1.5    # if no fresh data within this time, stop/wait
# Only for --calibrate (the continuous controller does not use these):
TURN_SPEED    = 45       # % power during the calibration turn
LOOP_MARGIN_S = 0.15     # settle time during calibration
#  Parameters for SIM robots
ACTIVE_TIMEOUT   = 2.0
SIM_TICK_HZ      = 20
ARENA_DEFAULT    = (150.0, 150.0)  # cm - fallback if arena/size hasn't arrived yet

SIM_STEER_GAIN       = 1.3
SIM_HEADING_DEADZONE = 0.03
SAFETY_DISTANCE          = 28.0
HARD_STOP_DISTANCE       = 16.0
REPULSION_STRENGTH       = 70.0
BOUNDARY_MARGIN          = 12.0
PHYSICAL_REPULSION_EXTRA = 3.0
ORBIT_RADIUS      = 55.0
ORBIT_SPEED       = 0.4
ORBIT_DRIVE_SPEED = 40.0

#  Math helpers
def parse_decimal(s):
    """'12,2' or '12.2' -> 12.2."""
    return float(str(s).replace(",", "."))

def normalize_angle(a):
    """Fold an angle back into [-180, 180]."""
    while a > 180:
        a -= 360
    while a < -180:
        a += 360
    return a

def angle_diff_rad(a, b):
    d = a - b
    while d > math.pi: d -= 2 * math.pi
    while d < -math.pi: d += 2 * math.pi
    return d

def dist(x1, y1, x2, y2):
    return math.hypot(x2 - x1, y2 - y1)

def clamp(v, lo, hi):
    return max(lo, min(hi, v))

#  Shared state (updated by the MQTT thread)
state_lock = threading.Lock()
robots     = {}      # id -> (x, y, angle, timestamp)
target_pos = None    # (x, y, size)
target_ts  = 0.0
arena_size = None    # (width, height) in cm
arena_origin = None      # (x, y) of the arena marker id 0 = drop-off point
arena_origin_ts = 0.0

stop_event = threading.Event()


def get_active_robots():
    now = time.time()
    with state_lock:
        return {idx: (x, y, a)
                for idx, (x, y, a, t) in robots.items()
                if now - t < ACTIVE_TIMEOUT}

def get_robot(robot_id):
    now = time.time()
    with state_lock:
        rec = robots.get(robot_id)
    if rec is None:
        return None
    x, y, a, t = rec
    if now - t > POS_TIMEOUT_S:
        return None
    return (x, y, a)

def get_target():
    now = time.time()
    with state_lock:
        t, tt = target_pos, target_ts
    if t is None or now - tt > POS_TIMEOUT_S:
        return None
    return t

def get_arena():
    with state_lock:
        return arena_size

def get_arena_origin():
    """Position of the arena marker (id 0). Static, so age doesn't matter."""
    with state_lock:
        return arena_origin

def get_fresh():
    r = get_robot(ROBOT_ID)
    t = get_target()
    if r is None or t is None:
        return None
    return r, t

#  MQTT callbacks
def on_connect(client, userdata, flags, rc):
    if rc == 0:
        print(f"[MQTT] Connected to {MQTT_HOST}:{MQTT_PORT}")
        client.subscribe("swarm/robot/+/position")
        client.subscribe("swarm/robot/target/position")
        client.subscribe("swarm/robot/arena/size")
        client.subscribe("swarm/robot/arena/position")
        print("[MQTT] Subscribed to all robot positions, cube and arena")
    else:
        print(f"[MQTT] Connection failed, code {rc}")


def on_message(client, userdata, msg):
    global target_pos, target_ts, arena_size, arena_origin, arena_origin_ts
    try:
        data = json.loads(msg.payload.decode())
    except Exception:
        return

    topic = msg.topic
    parts = topic.split("/")

    if topic == "swarm/robot/target/position":
        with state_lock:
            target_pos = (parse_decimal(data["posx"]),
                          parse_decimal(data["posy"]),
                          parse_decimal(data.get("size", 0)))
            target_ts = time.time()

    elif topic == "swarm/robot/arena/size":
        try:
            if "x" in data and "y" in data:
                w, h = parse_decimal(data["x"]), parse_decimal(data["y"])
            elif "posx" in data and "posy" in data:
                w, h = parse_decimal(data["posx"]), parse_decimal(data["posy"])
            elif "width" in data and "height" in data:
                w, h = parse_decimal(data["width"]), parse_decimal(data["height"])
            else:
                return
            with state_lock:
                arena_size = (w, h)
        except (KeyError, ValueError):
            pass

    elif topic == "swarm/robot/arena/position":
        try:
            with state_lock:
                arena_origin = (parse_decimal(data["posx"]),
                                parse_decimal(data["posy"]))
                arena_origin_ts = time.time()
        except (KeyError, ValueError):
            pass

    elif len(parts) == 4 and parts[3] == "position" and parts[2].isdigit():
        idx = int(parts[2])
        try:
            with state_lock:
                robots[idx] = (parse_decimal(data["posx"]),
                               parse_decimal(data["posy"]),
                               parse_decimal(data["angle"]),
                               time.time())
        except (KeyError, ValueError):
            pass

#  Sending commands
def send_cmd(client, robot_id, left, right):
    """One wheel command (-100..100), continuous. Firmware failsafe stops after 1s of silence."""
    payload = {"left": round(float(left), 1), "right": round(float(right), 1)}
    client.publish(f"swarm/robot/{robot_id}/cmd", json.dumps(payload))

def pulse(client, robot_id, left, right, duration):
    """Send, let it run for 'duration' s, then stop it yourself (only for --calibrate)."""
    send_cmd(client, robot_id, left, right)
    time.sleep(duration)
    send_cmd(client, robot_id, 0, 0)

def stop(client, robot_id=ROBOT_ID):
    for _ in range(2):
        send_cmd(client, robot_id, 0, 0)
        time.sleep(0.05)

def send_sim_cmd(client, index, left, right):
    """Sim bots (Unity) expect 0-100 as a string."""
    client.publish(f"swarm/robot/{index}/cmd",
                   json.dumps({"left": f"{left:.0f}", "right": f"{right:.0f}"}))

def stop_sim_bots(client, sim_ids):
    for bid in sim_ids:
        send_sim_cmd(client, bid, 0, 0)


def wait_for_data(timeout=10):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if get_fresh() is not None:
            return True
        time.sleep(0.1)
    return False

#  SIM-ROBOT ALGORITHM (from swarm_algo.py)
def compute_avoidance(my_x, my_y, all_positions, my_id, arena_x, arena_y,
                      physical_ids=None):
    fx, fy = 0.0, 0.0
    if physical_ids is None:
        physical_ids = set()

    for other_id, (ox, oy, _) in all_positions.items():
        if other_id == my_id:
            continue
        d = dist(my_x, my_y, ox, oy)
        if 0.01 < d < SAFETY_DISTANCE:
            strength = REPULSION_STRENGTH * math.exp(-d / (SAFETY_DISTANCE * 0.3))
            if other_id in physical_ids:
                strength *= PHYSICAL_REPULSION_EXTRA
            dx, dy = my_x - ox, my_y - oy
            mag = math.hypot(dx, dy)
            fx += (dx / mag) * strength
            fy += (dy / mag) * strength

    if my_x < BOUNDARY_MARGIN:
        fx += REPULSION_STRENGTH * 0.5 * max(0, 1 - my_x / BOUNDARY_MARGIN)
    if my_x > arena_x - BOUNDARY_MARGIN:
        fx -= REPULSION_STRENGTH * 0.5 * max(0, 1 - (arena_x - my_x) / BOUNDARY_MARGIN)
    if my_y < BOUNDARY_MARGIN:
        fy += REPULSION_STRENGTH * 0.5 * max(0, 1 - my_y / BOUNDARY_MARGIN)
    if my_y > arena_y - BOUNDARY_MARGIN:
        fy -= REPULSION_STRENGTH * 0.5 * max(0, 1 - (arena_y - my_y) / BOUNDARY_MARGIN)

    return fx, fy
def steer_sim_bot(my_x, my_y, my_heading_rad, target_x, target_y,
                  all_positions, my_id, arena_x, arena_y,
                  speed, physical_ids=None):
    dx, dy = target_x - my_x, target_y - my_y
    target_dist = math.hypot(dx, dy)
    if target_dist < 1:
        return 0, 0

    attract_x, attract_y = dx / target_dist, dy / target_dist
    move_speed = speed
    if target_dist < 40:
        move_speed = 15 + (speed - 15) * (target_dist / 40)

    avoid_fx, avoid_fy = compute_avoidance(
        my_x, my_y, all_positions, my_id, arena_x, arena_y, physical_ids)

    min_dist = float('inf')
    for oid, (ox, oy, _) in all_positions.items():
        if oid == my_id:
            continue
        min_dist = min(min_dist, dist(my_x, my_y, ox, oy))

    if min_dist < HARD_STOP_DISTANCE:
        mag = math.hypot(avoid_fx, avoid_fy)
        if mag < 0.1:
            return 0, 0
        desired = math.atan2(avoid_fy, avoid_fx)
    else:
        avoid_scale = 1.0
        if min_dist < SAFETY_DISTANCE:
            avoid_scale = 2.0 * (1 - min_dist / SAFETY_DISTANCE) + 1.0
        combined_x = attract_x * move_speed + avoid_fx * avoid_scale
        combined_y = attract_y * move_speed + avoid_fy * avoid_scale
        mag = math.hypot(combined_x, combined_y)
        if mag < 0.1:
            return 0, 0
        desired = math.atan2(combined_y, combined_x)

    error = angle_diff_rad(desired, my_heading_rad)
    if abs(error) < SIM_HEADING_DEADZONE:
        error = 0

    steer = clamp(error / (math.pi / 2), -1.0, 1.0)
    final_speed = move_speed
    if min_dist < SAFETY_DISTANCE:
        final_speed *= clamp(min_dist / SAFETY_DISTANCE, 0.3, 1.0)

    left  = clamp(final_speed * (1.0 - steer * SIM_STEER_GAIN), 0, 100)
    right = clamp(final_speed * (1.0 + steer * SIM_STEER_GAIN), 0, 100)
    return left, right


def compute_orbit_waypoint(target_x, target_y, sim_slot, n_sim, t):
    phase = (2 * math.pi * sim_slot) / max(n_sim, 1)
    angle = ORBIT_SPEED * t + phase
    return (target_x + ORBIT_RADIUS * math.cos(angle),
            target_y + ORBIT_RADIUS * math.sin(angle))


def run_sim_bots(client):
    """Continuously (20Hz) drives all active sim robots (id >= 3) around the target."""
    dt = 1.0 / SIM_TICK_HZ
    orbit_t = 0.0
    print("[sim] Sim robot thread started")

    while not stop_event.is_set():
        active = get_active_robots()
        target = get_target()
        ax, ay = get_arena() or ARENA_DEFAULT

        sim_ids  = sorted(i for i in active if i >= 3)
        phys_ids = set(i for i in active if i <= 2)

        orbit_t += dt

        if target is None or not sim_ids:
            stop_sim_bots(client, sim_ids)
            time.sleep(dt)
            continue

        tx, ty = target[0], target[1]
        n = len(sim_ids)
        for slot, bid in enumerate(sim_ids):
            bx, by, ba = active[bid]
            wx, wy = compute_orbit_waypoint(tx, ty, slot, n, orbit_t)
            wx = clamp(wx, BOUNDARY_MARGIN, ax - BOUNDARY_MARGIN)
            wy = clamp(wy, BOUNDARY_MARGIN, ay - BOUNDARY_MARGIN)
            heading = math.radians(-ba)
            left, right = steer_sim_bot(
                bx, by, heading, wx, wy,
                active, bid, ax, ay,
                speed=ORBIT_DRIVE_SPEED, physical_ids=phys_ids)
            send_sim_cmd(client, bid, left, right)

        time.sleep(dt)

    stop_sim_bots(client, sorted(i for i in get_active_robots() if i >= 3))
    print("[sim] Sim robot thread stopped")

#  CALIBRATION - offset between marker angle and driving direction
def calibrate(client):
    print("\n=== CALIBRATION ===")
    print("Make sure the robot has free space to drive ~10 cm and turn.")
    if not wait_for_data():
        print("No position data. Is mv.py running and is the marker in view?")
        return

    r0, _ = get_fresh()
    x0, y0, ang0 = r0
    print(f"Start: x={x0:.1f} y={y0:.1f} marker-angle={ang0:.1f}")

    print("Driving forward...")
    pulse(client, ROBOT_ID, FORWARD_SPEED, FORWARD_SPEED, 0.8)
    time.sleep(LOOP_MARGIN_S + 0.3)

    fresh = get_fresh()
    if fresh is None:
        print("No fresh position after the movement. Try again.")
        return
    r1, _ = fresh
    x1, y1, _ = r1

    dx, dy = x1 - x0, y1 - y0
    d = math.hypot(dx, dy)
    if d < 2:
        print(f"Robot barely moved ({d:.1f} cm). Increase FORWARD_SPEED or "
              "check whether the robot is receiving the command.")
        return

    travel_angle = math.degrees(math.atan2(dy, dx))
    offset = normalize_angle(travel_angle - ang0)
    print(f"\nRobot moved {d:.1f} cm, travel direction={travel_angle:.1f} degrees")
    print(f">>> Set at the top of the file:  MARKER_HEADING_OFFSET = {offset:.1f}")
    print("=== DONE ===\n")
    stop(client)

#  PHYSICAL go-to-goal - CONTINUOUS proportional control
def nav_decision(rx, ry, marker_ang, gx, gy):
    """Decide how to steer towards (gx, gy). Returns (mode, left, right, err):
         'pivot'   -> turn with ONE wheel for a small tick (chase handles the timing)
         'forward' -> drive forward with fine heading correction (continuous, latency-ok)."""
    desired = math.degrees(math.atan2(gy - ry, gx - rx))
    heading = normalize_angle(marker_ang + MARKER_HEADING_OFFSET)
    err = normalize_angle(desired - heading)

    if abs(err) > ALIGN_DEG:
        # tick-pivot with one wheel, direction determined by the error
        if err * TURN_SIGN > 0:
            return "pivot", PIVOT_SPEED, 0.0, err
        else:
            return "pivot", 0.0, PIVOT_SPEED, err

    # aligned enough: forward with a small heading correction (both wheels)
    distance = dist(rx, ry, gx, gy)
    dist_factor = clamp(distance / SLOWDOWN_CM, MIN_SPEED_FACTOR, 1.0)

    # careful near the arena edge: slow down when the bot gets close to an edge,
    # so it doesn't drive out of the camera view
    edge_factor = 1.0
    arena = get_arena()
    if arena is not None:
        ax, ay = arena
        edge = min(rx, ax - rx, ry, ay - ry)
        if edge < EDGE_MARGIN_CM:
            edge_factor = clamp(edge / EDGE_MARGIN_CM, 0.3, 1.0)

    forward = FORWARD_SPEED * dist_factor * edge_factor
    steer = clamp(TURN_GAIN * err * TURN_SIGN, -MAX_TURN, MAX_TURN)
    left  = clamp(forward + steer, -100, 100)
    right = clamp(forward - steer, -100, 100)
    return "forward", left, right, err


def recover_backward(client):
    """Bot out of frame -> probably drove forward out of frame; drive briefly
       backward and then wait for a fresh frame."""
    send_cmd(client, ROBOT_ID, -RECOVER_SPEED, -RECOVER_SPEED)
    time.sleep(RECOVER_S)
    send_cmd(client, ROBOT_ID, 0, 0)
    time.sleep(SETTLE_S)


def apply_move(client, mode, left, right):
    """Execute a movement with the correct timing.
       pivot   -> turn a tick, stop, wait (> latency) for a fresh reading.
       forward -> just continue driving for one control cycle."""
    send_cmd(client, ROBOT_ID, left, right)
    if mode == "pivot":
        time.sleep(TICK_S)
        send_cmd(client, ROBOT_ID, 0, 0)
        time.sleep(SETTLE_S)          # let the camera update before the next decision
    else:
        time.sleep(1.0 / CONTROL_HZ)


def chase(client):
    """Phase machine: drive to the cube -> grab it (magnet) -> drag it to the
       arena marker (id 0) -> done."""
    print("\n=== PICKING UP THE CUBE AND DRAGGING IT TO THE ARENA MARKER ===")
    if not wait_for_data():
        print("No position data. Is mv.py running and are the robot + cube in view?")
        return

    dt = 1.0 / CONTROL_HZ
    phase = "approach"
    last_log = 0.0
    lost_count = 0

    while not stop_event.is_set():
        robot = get_robot(ROBOT_ID)
        if robot is None:
            # bot out of frame -> almost always drove forward out of frame.
            # Drive briefly backward to get back into view.
            lost_count += 1
            if lost_count <= RECOVER_MAX:
                print(f"[recover] bot out of frame -> reversing ({lost_count})")
                recover_backward(client)
            else:
                send_cmd(client, ROBOT_ID, 0, 0)
                time.sleep(dt)
            continue
        lost_count = 0

        cube = get_target()
        if cube is None:
            send_cmd(client, ROBOT_ID, 0, 0)
            time.sleep(dt)
            continue
        rx, ry, marker_ang = robot
        tx, ty, size = cube

        # PHASE 1: conduce hasta el cubo
        if phase == "approach":
            if dist(rx, ry, tx, ty) <= GRAB_MARGIN_CM + size / 2.0:
                print("[grab] cube reached -> letting the magnet grab it")
                send_cmd(client, ROBOT_ID, GRAB_NUDGE_SPEED, GRAB_NUDGE_SPEED)
                time.sleep(GRAB_NUDGE_S)        # brief forward nudge so the magnet grabs on
                phase = "deliver"
                continue
            mode, left, right, err = nav_decision(rx, ry, marker_ang, tx, ty)
            tag, show = "approach", dist(rx, ry, tx, ty)

        # PHASE 2: drag the cube to the arena marker
        elif phase == "deliver":
            goal = get_arena_origin()
            if goal is None:
                send_cmd(client, ROBOT_ID, 0, 0)
                if time.time() - last_log > 1.0:
                    last_log = time.time()
                    print("[deliver] waiting for the arena marker (id 0) position...")
                time.sleep(dt)
                continue
            gx, gy = goal
            # delivered once the CUBE (not the robot) is at the marker
            if dist(tx, ty, gx, gy) <= DELIVER_MARGIN_CM + size / 2.0:
                print(f"[done] cube delivered at the arena marker "
                      f"({dist(tx, ty, gx, gy):.1f} cm)")
                stop(client, ROBOT_ID)
                phase = "done"
                continue
            mode, left, right, err = nav_decision(rx, ry, marker_ang, gx, gy)
            tag, show = "deliver", dist(tx, ty, gx, gy)

        # PHASE 3: done (robot idle, sim bots keep going)
        else:
            send_cmd(client, ROBOT_ID, 0, 0)
            time.sleep(0.2)
            continue

        if time.time() - last_log > 0.3:
            last_log = time.time()
            print(f"[{tag}/{mode}] target-distance={show:5.1f} cm  error={err:+6.1f} degrees  "
                  f"L={left:+6.1f} R={right:+6.1f}")

        apply_move(client, mode, left, right)

    print("=== DONE ===\n")

#  Main
def main():
    client = mqtt.Client()
    if MQTT_USER:
        client.username_pw_set(MQTT_USER, MQTT_PASS)
    client.on_connect = on_connect
    client.on_message = on_message
    client.connect(MQTT_HOST, MQTT_PORT)
    client.loop_start()

    time.sleep(1)

    sim_thread = threading.Thread(target=run_sim_bots, args=(client,), daemon=True)

    try:
        if "--calibrate" in sys.argv:
            calibrate(client)
        else:
            sim_thread.start()
            chase(client)
    except KeyboardInterrupt:
        print("\nInterrupted - stopping everything.")
    finally:
        stop_event.set()
        time.sleep(0.3)
        stop(client, ROBOT_ID)
        stop_sim_bots(client, sorted(i for i in get_active_robots() if i >= 3))
        time.sleep(0.3)
        client.loop_stop()
        client.disconnect()
        print("Connection closed.")


if __name__ == "__main__":
    main()