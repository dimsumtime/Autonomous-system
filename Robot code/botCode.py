'''
MQTT control for Pico W Chariot with DC motors + L298N driver.
Connects to the broker and listens on:
    swarm/robot/<ROBOT_ID>/cmd
Expects JSON:
    {"left": <-100..100>, "right": <-100..100>}
  - 0           -> stop (standstill)
  - 1..100      -> forward, speed scales to PWM 32000..65535
  - -1..-100    -> reverse, speed scales to PWM 32000..65535
  - strings ("55") are also accepted
  {"action": "stop"}            -> stops immediately
  {"action": "reset_encoders"}  -> resets encoder counters

Failsafe: if no command arrives for >1s, the motors stop automatically.

L298N wiring:
  ENA -> GP6   IN1 -> GP7   IN2 -> GP8    (left motor)
  ENB -> GP9   IN3 -> GP12  IN4 -> GP13   (right motor)
  GND -> Pico GND (common ground, REQUIRED)
  Remove the ENA/ENB jumpers from the module.
'''
import json
import time
import network
from machine import Pin, PWM
from umqtt.simple import MQTTClient

# WiFi credentials
ssid = b'Groep7'
pwd  = b'Juanmoment'

# LED pins
FLED = 20
BLED = 21

# L298N pin definitions
in1 = Pin(7,  Pin.OUT)   # left direction
in2 = Pin(8,  Pin.OUT)
in3 = Pin(12, Pin.OUT)   # right direction
in4 = Pin(13, Pin.OUT)

pwm_a = PWM(Pin(6)); pwm_a.freq(1000)   # left speed  (ENA)
pwm_b = PWM(Pin(9)); pwm_b.freq(1000)   # right speed (ENB)

# Speed mapping
# Input -100..100 -> PWM. 0 = stop, magnitude scales to MIN_DUTY..MAX_DUTY.
MIN_DUTY = 35000        # measured starting point
MAX_DUTY = 60000

# Direction correction
INVERT_LEFT  = True
INVERT_RIGHT = True

# Left and right physically swapped? Then it drives the wrong way.
# True = swap the left/right commands (forward still stays forward).
SWAP_SIDES = True

# Per-wheel balance (robot left/right)
#
LEFT_FACTOR  = 1.0
RIGHT_FACTOR = 0.93

# Failsafe
CMD_TIMEOUT_MS = 1000

# Hardware setup
built_in_led = Pin("LED", Pin.OUT)
fled = Pin(FLED, Pin.OUT)
bled = Pin(BLED, Pin.OUT)
fled.value(False)
bled.value(False)
built_in_led.value(False)

# Encoder setup
count_left  = 0
count_right = 0

enc_left_pin  = Pin(11, Pin.IN)
enc_right_pin = Pin(14, Pin.IN)

def left_tick(pin):
    global count_left
    count_left += 1

def right_tick(pin):
    global count_right
    count_right += 1

enc_left_pin.irq(trigger=Pin.IRQ_RISING, handler=left_tick)
enc_right_pin.irq(trigger=Pin.IRQ_RISING, handler=right_tick)

# MQTT configuration
BROKER    = b"192.168.11.253"
ROBOT_ID  = 2               # Change per robot: 1, 2, 3, or 4
USERNAME  = b""
PASSWORD  = b""

CLIENT_ID     = f"pico-robot-{ROBOT_ID}".encode()
CMD_TOPIC     = f"swarm/robot/{ROBOT_ID}/cmd".encode()
STATUS_TOPIC  = f"swarm/robot/{ROBOT_ID}/status".encode()
ENCODER_TOPIC = f"swarm/robot/{ROBOT_ID}/encoders".encode()

# Motor control
_last_cmd_ms = 0
_running     = False

def _drive(fwd, rev, pwm, value, invert, factor):
    '''value: -100..100. 0 = stop. Magnitude scales to MIN_DUTY..MAX_DUTY.
       factor (~1.0) balances the motor by scaling the duty cycle.'''
    value = max(-100.0, min(100.0, float(value)))

    if value == 0:
        fwd.value(0); rev.value(0)
        pwm.duty_u16(0)
        return

    forward = value > 0
    if invert:
        forward = not forward

    magnitude = abs(value)                       # 0..100
    duty = MIN_DUTY + (magnitude / 100.0) * (MAX_DUTY - MIN_DUTY)
    duty = int(duty * factor)                    # balance correction on the duty cycle
    duty = max(0, min(MAX_DUTY, duty))

    if forward:
        fwd.value(1); rev.value(0)
    else:
        fwd.value(0); rev.value(1)
    pwm.duty_u16(duty)

def set_motors(left, right):
    '''Sets both motors. left/right in -100..100 (robot-perspective).'''
    global _last_cmd_ms, _running
    left  = float(left)
    right = float(right)
    lf, rf = LEFT_FACTOR, RIGHT_FACTOR
    # Route to the correct hardware if left/right are physically swapped.
    # The balance factor travels with its wheel, so RIGHT_FACTOR always
    # weakens the physical right motor.
    if SWAP_SIDES:
        left, right = right, left
        lf, rf = rf, lf
    _drive(in1, in2, pwm_a, left,  INVERT_LEFT,  lf)
    _drive(in3, in4, pwm_b, right, INVERT_RIGHT, rf)
    _last_cmd_ms = time.ticks_ms()
    _running = True

def stop_motors():
    global _running
    in1.value(0); in2.value(0)
    in3.value(0); in4.value(0)
    pwm_a.duty_u16(0)
    pwm_b.duty_u16(0)
    _running = False

def check_failsafe():
    '''Stops the motors if no command has come in for too long.'''
    if _running and time.ticks_diff(time.ticks_ms(), _last_cmd_ms) > CMD_TIMEOUT_MS:
        stop_motors()

# WiFi connection

def wifi_connect():
    wlan = network.WLAN(network.STA_IF)
    wlan.active(True)
    if not wlan.isconnected():
        print("Connecting to WiFi...")
        wlan.connect(ssid, pwd)
        for _ in range(20):
            if wlan.isconnected():
                break
            print(".")
            time.sleep(0.5)
    if wlan.isconnected():
        print("WiFi connected! IP:", wlan.ifconfig()[0])
        built_in_led.value(True)
    else:
        print("WiFi connection failed!")
    return wlan

# MQTT client setup

def make_client():
    client = MQTTClient(CLIENT_ID, BROKER, port=1883, keepalive=60,
                        user=USERNAME, password=PASSWORD)
    client.set_callback(on_message)
    try:
        client.connect()
    except Exception as e:
        try:
            client.sock.close()
        except:
            pass
        raise e
    client.subscribe(CMD_TOPIC)
    client.publish(STATUS_TOPIC, b'{"state":"online"}')
    print("Connected and listening on", CMD_TOPIC)
    return client

# MQTT message handler

def on_message(topic, msg):
    if topic == CMD_TOPIC:
        try:
            cmd = json.loads(msg)

            if "left" in cmd and "right" in cmd:
                set_motors(cmd["left"], cmd["right"])
                return

            action = cmd.get("action", "")
            if action == "stop":
                stop_motors()
            elif action == "reset_encoders":
                global count_left, count_right
                count_left  = 0
                count_right = 0
                print("Encoders reset")
            elif action == "front_led_on":
                fled.value(True)
            elif action == "front_led_off":
                fled.value(False)
            elif action == "back_led_on":
                bled.value(True)
            elif action == "back_led_off":
                bled.value(False)

        except Exception as e:
            print("Bad command:", e)
            stop_motors()

# Main MQTT loop

def serve_mqtt():
    wifi_connect()

    client = None
    last_beat    = time.time()
    last_encoder = time.time()

    while True:
        if client is None:
            try:
                print("Connecting to broker...")
                client = make_client()
            except Exception as e:
                print("Connection failed:", e)
                stop_motors()
                try:
                    client.sock.close()
                except:
                    pass
                client = None
                time.sleep(5)
                continue

        try:
            client.check_msg()
            check_failsafe()

            now = time.time()

            if now - last_beat > 5:
                client.publish(STATUS_TOPIC, b'{"state":"alive"}')
                last_beat = now

            if now - last_encoder > 2:
                encoder_data = json.dumps({
                    "left":  count_left,
                    "right": count_right
                })
                client.publish(ENCODER_TOPIC, encoder_data)
                last_encoder = now

            time.sleep_ms(50)

        except OSError as e:
            print("Connection lost:", e)
            stop_motors()
            try:
                client.disconnect()
            except:
                pass
            client = None
            time.sleep(3)

serve_mqtt()