# Drone-Based Search and Rescue Swarm

A swarm of small robots that work together to search an arena and find a target object.
A fixed top-down camera plays the role of a drone: it looks down on the whole arena,
tracks every robot and the target, and a central server sends driving commands back over MQTT.
Physical robots and simulated robots use the exact same message format, so you can run the
system fully in simulation, fully physical, or a mix of both.

Built for the TINLab Autonomous Systems module (TINLAS03) at Hogeschool Rotterdam.

**Team:** Erik Wansink Manglano, Neelesh Parran, Long Vo, Jason Le

---

## How it works

```
Top-down camera ──▶ mv.py (vision) ──▶ [ MQTT broker ] ◀──▶ algorithm.py (swarm controller)
                                         [ MQTT broker ] ──▶ Physical robots (Pico W)
                                         [ MQTT broker ] ──▶ Unity simulation
```

- **mv.py** detects ArUco markers and the red target cube from the camera and publishes positions in cm.
- **algorithm.py** reads all positions, decides where each robot should go, and publishes motor commands.
- **botCode.py** runs on each physical robot (Pico W) and turns motor commands into wheel movement.
- **Unity** simulates extra robots on the same MQTT topics and gives a 3D view of everything.

One physical robot drives to the cube, grabs it with a magnet and drags it to the drop-off point
(the arena reference marker). The simulated robots orbit the cube as a swarm while avoiding each other
and the real robot.

---

## Hardware

| Part | Detail |
|---|---|
| Server | Raspberry Pi 4B (runs the camera, the vision, the algorithm and the broker) |
| Camera | USB webcam mounted top-down over the arena |
| Robots | Raspberry Pi Pico W + L298N motor driver + 2 DC gear motors |
| Power | 4 AA batteries per robot (into the L298N, which regulates 5 V to the Pico) |
| Markers | 4x4 ArUco markers, 8 cm. ID 0 = arena reference, IDs 1–2 = physical robots |
| Target | A red/pink cube |
| Arena | Flat indoor surface of at least 1 m × 1 m, fully in the camera view, steady diffuse lighting |

### Robot wiring (L298N ↔ Pico W)

```
ENA -> GP6    IN1 -> GP7    IN2 -> GP8     (left motor)
ENB -> GP9    IN3 -> GP12   IN4 -> GP13    (right motor)
Encoders: left -> GP11,  right -> GP14
GND -> Pico GND (common ground, REQUIRED)
```
Remove the ENA/ENB jumpers from the L298N module.

---

## Software and dependencies

**On the Raspberry Pi (server):**
- Python 3
- `opencv-python` (with the ArUco module)
- `numpy`
- `paho-mqtt`
- A running MQTT broker — we use **Mosquitto** on the Pi

```bash
pip install opencv-python numpy paho-mqtt
sudo apt install mosquitto mosquitto-clients
```

**On each robot (Pico W):**
- MicroPython
- `umqtt.simple` (comes with most MicroPython builds, or copy it to the Pico)

**For the simulation:**
- Unity (project in the `Unity simulatie` folder)
- The M2MqttUnity library (already in the project)

---

## Network setup

Everything talks to one MQTT broker on the local lab network. Make sure every device is on the
same Wi-Fi.

| Thing | Address |
|---|---|
| MQTT broker | `192.168.11.253:1883` (anonymous, no username/password) |
| Pi server | `192.168.11.252` |
| Robot Wi-Fi SSID | `Groep7` |

These are set at the top of each script. If your network is different, change:
- `MQTT_HOST` in `mv.py`, `algorithm.py` and `Cali.py`
- `BROKER`, `ssid` and `pwd` in `botCode.py`
- the broker address in the Unity `SwarmMqttClient`

---

## Running the system

Start these in order. The broker must be up first, then the camera, then the algorithm.

**1. Start the broker** (on the Pi, if it is not already running as a service):
```bash
mosquitto -p 1883
```

**2. Start the vision** (on the Pi, camera plugged in, marker 0 in view):
```bash
python3 mv.py
```
A window opens showing the camera with overlays. Wait for `Reference marker found - scale set.`
in the terminal. Press `Q` to quit.

**3. Flash and power the robots.** Put `botCode.py` on each Pico W as `main.py`. Set `ROBOT_ID`
(1, 2, 3 or 4) near the top of the file — it must match the ArUco marker on that robot.
The built-in LED turns on once Wi-Fi connects.

**4. Start the algorithm** (on the Pi):
```bash
python3 algorithm.py
```
The physical robot (ID 1 by default) will approach the cube, grab it and deliver it. The simulated
robots orbit the cube.

To only find the heading offset without running the full task:
```bash
python3 algorithm.py --calibrate
```

**5. (Optional) Start the Unity simulation** for extra sim robots and the 3D view. Open the Unity
project and press Play. Sim robots use IDs 3 and 4.

---

## Calibrating a physical robot

Every robot drives a little differently, so measure each one before a demo. With `mv.py` running and
the robot placed in the middle with free space (marker 0 in view):

```bash
python3 Cali.py
```

It measures the data rate, the position/angle noise, the driving speed and latency, and the turn
direction, then prints recommended values. Copy these into the top of `algorithm.py`:

- `MARKER_HEADING_OFFSET` — the difference between the marker's angle and the real driving direction
- `TURN_SIGN` — `+1` or `-1`, which way the robot turns for a given command
- `CONTROL_HZ` — how fast the control loop runs (keep it at or below the data rate)

Set `ROBOT_ID` in `Cali.py` to the robot you are measuring.

---

## MQTT topics

All topics live under `swarm/robot/`. Positions are in cm; the vision node uses a **comma** decimal
separator (e.g. `"12,2"`). The cube's `size` field uses a **dot**. Both are parsed on the receiving side.

| Topic | Published by | Payload |
|---|---|---|
| `swarm/robot/<id>/position` | vision, sim | `{"posx":"72,5","posy":"48,3","angle":"135,0"}` |
| `swarm/robot/target/position` | vision | `{"posx":"95,2","posy":"62,8","size":"4.0"}` |
| `swarm/robot/arena/size` | vision | `{"x":"152,3","y":"101,8"}` |
| `swarm/robot/arena/position` | vision | `{"posx":"120,0","posy":"80,5"}` |
| `swarm/robot/<id>/cmd` | algorithm | `{"left":20,"right":-20}` |
| `swarm/robot/<id>/status` | robot | `{"state":"alive"}` |
| `swarm/robot/<id>/encoders` | robot | `{"left":123,"right":118}` |

**Command range:** physical robots accept `-100..100` (negative = reverse, so the robot can pivot on
the spot). Simulated robots accept `0..100` (forward only). The algorithm uses two send functions
(`send_cmd` for physical, `send_sim_cmd` for sim) to handle this.

**Failsafe:** if a robot gets no command for 1 second, its motors stop automatically. That is why the
controller re-sends commands during pivots.

---

## File overview

| File | What it is |
|---|---|
| `mv.py` | Machine vision. ArUco + cube tracking, publishes positions over MQTT. |
| `algorithm.py` | Swarm controller. Drives the physical robot (approach → grab → deliver) and orbits the sim bots. |
| `Cali.py` | Calibration tool. Measures speed, latency, noise and turn direction per robot. |
| `botCode.py` | Robot firmware (MicroPython on the Pico W). |
| `Unity simulatie/` | Unity project for the simulated robots and 3D view. |

---

## Tuning tips (in `algorithm.py`)

The physical control is deliberately gentle because the camera-to-motor latency is high (~450–500 ms).
If the robot wobbles or overshoots, keep these calm:

- `FORWARD_SPEED` — cruise speed, keep low
- `MAX_TURN`, `TURN_GAIN` — steering strength, lower = calmer
- `ALIGN_DEG` — above this heading error the robot tick-pivots instead of driving forward
- `TICK_S`, `SETTLE_S` — how long a pivot tick lasts and how long it waits for a fresh frame
  (`SETTLE_S` must be longer than the measured latency)

---

## Troubleshooting

| Problem | Check |
|---|---|
| No positions published | Is marker 0 in view? `mv.py` needs it to set the scale. Is the broker up? |
| Robot does not move | Right `ROBOT_ID`? On Wi-Fi (LED on)? Battery charged? Failsafe stopping it (commands arriving <1 s apart)? |
| Robot wobbles / overshoots | Re-run `Cali.py`; lower `MAX_TURN`/`TURN_GAIN`; raise `SETTLE_S`. |
| Robot drives out of frame | Known issue during the grab-nudge; keep the robot away from the arena edge, or shorten the nudge. |
| Cube not detected | Re-tune the HSV range in `mv.py` for your lighting; check the light is diffuse and steady. |
| High latency | Use a local broker (not a cloud one) and keep everything on the same Wi-Fi. |
| Marker 0 leaves the frame | `mv.py` keeps the last known scale and shows a warning; re-seat the camera and recalibrate. |

---

## Notes

- The system only runs in a controlled indoor space with steady lighting — marker and colour
  detection depend on it.
- The broker uses anonymous access because everything stays on the local lab network.
- All code (variable names, class names, comments) is in English, as required by the module.
