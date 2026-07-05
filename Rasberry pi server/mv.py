"""
mv.py - Machine Vision
Drone-Based Search and Rescue Swarm - Hogeschool Rotterdam
- Detects ArUco markers via a USB webcam (mounted top-down)
- Uses a reference marker (ID 0, 8x8 cm) to automatically compute the
  pixel->cm scale and the arena dimensions
- Gives (x, y) position in cm and orientation angle per robot
- Detects the red/pink cube (target) via an HSV color filter
- Publishes everything over MQTT (10x per second, F-04)
Robot marker IDs : 1, 2 (physical), 3, 4 (sim)
Reference marker : 0

Topics:
  swarm/robot/<id>/position   {"posx": "12,2", "posy": "5,3", "angle": "90,0"}
  swarm/robot/arena/size      {"x": "...", "y": "..."}
  swarm/robot/target/position {"posx": "...", "posy": "...", "size": "4.0"}
"""
import cv2
import json
import time
import numpy as np
import paho.mqtt.client as mqtt

# Camera / ArUco configuration
CAMERA_INDEX = '/dev/video0'   # V4L2 device path (the only reliable way on this Pi)
REFERENCE_MARKER_ID = 0        # marker that determines the scale
REFERENCE_SIZE_CM = 8.0        # physical size of the reference marker in cm
ROBOT_IDS = [1, 2, 3, 4]       # expected robot marker IDs
PHYSICAL_IDS = [1, 2]          # only used for the color in ARUCO_DICT = cv2.aruco.DICT_4X4_50

# Cube (target) detection: HSV
H_LO, H_HI = 165, 180
S_MIN, S_MAX = 0, 255
V_MIN, V_MAX = 5, 255
CUBE_MIN_AREA_PX = 80
SHOW_MASK = False

# MQTT configuration
MQTT_HOST = "192.168.11.253"
MQTT_PORT = 1883
MQTT_USER = ""
MQTT_PASS = ""
MQTT_TOPIC_BASE = "swarm/robot"
PUBLISH_INTERVAL_S = 0.0       # 0 = publish every processed frame
                               # e.g. set to 0.05 for a max of 20 Hz if you want to throttle
CAMERA_FPS = 30                # ask the camera for this frame rate

def fmt(v):
    """Format as a comma-decimal string, e.g. 12.2 -> '12,2' (project spec)."""
    return f"{float(v):.1f}".replace(".", ",")


def fmt_dot(v):
    """Like fmt() but with a dot - for the cube's 'size' field."""
    return f"{float(v):.1f}"


def get_marker_center(corners):
    """(x, y) pixel center point of a marker."""
    pts = corners[0]
    cx = int(np.mean(pts[:, 0]))
    cy = int(np.mean(pts[:, 1]))
    return cx, cy


def get_marker_angle(corners):
    """
    Orientation angle in degrees (0-360), measured along the top edge of the marker.
    Image coordinates: x to the right, y downward.
    """
    pts = corners[0]
    dx = pts[1][0] - pts[0][0]
    dy = pts[1][1] - pts[0][1]
    angle = np.degrees(np.arctan2(dy, dx))
    return round(angle % 360, 1)


def get_marker_size_pixels(corners):
    """Side length of a marker in pixels (average of the 4 sides)."""
    pts = corners[0]
    sides = [
        np.linalg.norm(pts[1] - pts[0]),
        np.linalg.norm(pts[2] - pts[1]),
        np.linalg.norm(pts[3] - pts[2]),
        np.linalg.norm(pts[0] - pts[3]),
    ]
    return np.mean(sides)


def pixels_to_cm(pixels, scale):
    """Pixel distance -> cm via the computed scale."""
    return round(float(pixels) * float(scale), 1)


def detect_red_cube(frame, scale_cm_per_pixel):
    """
    Detect the red/pink cube via HSV (a single tuned range).
    Returns ((cx_px, cy_px, x, y, w, h, size_cm), mask) or (None, mask).
    """
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

    lower = np.array([H_LO, S_MIN, V_MIN])
    upper = np.array([H_HI, S_MAX, V_MAX])
    mask = cv2.inRange(hsv, lower, upper)

    # clean up noise, but gently so the cube is still detected
    kernel = np.ones((3, 3), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=1)   # remove stray noise pixels
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)  # fill small holes in the cube

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None, mask

    largest = max(contours, key=cv2.contourArea)
    if cv2.contourArea(largest) < CUBE_MIN_AREA_PX:
        return None, mask

    x, y, w, h = cv2.boundingRect(largest)
    cx_px = x + w // 2
    cy_px = y + h // 2

    size_cm = None
    if scale_cm_per_pixel is not None:
        avg_side_px = (w + h) / 2
        size_cm = round(float(avg_side_px) * float(scale_cm_per_pixel), 1)

    return (cx_px, cy_px, x, y, w, h, size_cm), mask


def draw_robot_info(frame, corners, marker_id, pos_cm, angle, is_physical):
    """Draw an overlay for a robot marker."""
    cx, cy = get_marker_center(corners)
    color = (0, 255, 0) if is_physical else (255, 165, 0)
    pts = corners[0].astype(int)
    cv2.polylines(frame, [pts], True, color, 2)
    cv2.circle(frame, (cx, cy), 5, color, -1)

    angle_rad = np.radians(angle)
    arrow_len = 40
    end_x = int(cx + arrow_len * np.cos(angle_rad))
    end_y = int(cy + arrow_len * np.sin(angle_rad))
    cv2.arrowedLine(frame, (cx, cy), (end_x, end_y), (0, 0, 255), 2, tipLength=0.3)

    label_type = "PHY" if is_physical else "SIM"
    label = f"[{label_type}] ID:{marker_id} ({pos_cm[0]},{pos_cm[1]}) cm  {angle}deg"
    cv2.putText(frame, label, (cx - 60, cy - 15),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)


def draw_reference_info(frame, corners, marker_id, pos_cm):
    """Blue marking for the reference/arena marker (ID 0)."""
    cx, cy = get_marker_center(corners)
    pts = corners[0].astype(int)
    cv2.polylines(frame, [pts], True, (255, 0, 0), 2)   # blue (BGR)
    cv2.circle(frame, (cx, cy), 5, (255, 0, 0), -1)
    label = f"[REF/ARENA] ID:{marker_id} ({pos_cm[0]},{pos_cm[1]}) cm"
    cv2.putText(frame, label, (cx - 60, cy - 15),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 2)


def draw_cube_info(frame, cube_data, pos_cm):
    """Draw an overlay for the cube."""
    cx_px, cy_px, x, y, w, h, size_cm = cube_data
    cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 0, 255), 2)
    cv2.circle(frame, (cx_px, cy_px), 5, (0, 0, 255), -1)
    size_label = f"{size_cm}cm" if size_cm is not None else "?"
    cv2.putText(frame, f"TARGET ({pos_cm[0]},{pos_cm[1]}) {size_label}",
                (x, y - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)


def tune_params(params):
    """Make detection more tolerant (smaller/skewed markers, better corners)."""
    params.minMarkerPerimeterRate = 0.02      # also pick up smaller markers
    params.maxMarkerPerimeterRate = 4.0
    params.adaptiveThreshWinSizeMin = 3        # more robust under changing light
    params.adaptiveThreshWinSizeMax = 23
    params.adaptiveThreshWinSizeStep = 10
    params.polygonalApproxAccuracyRate = 0.06  # slightly more lenient on shape
    try:
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    except AttributeError:
        pass
    return params


def make_detector():
    """Create the ArUco detector, with a fallback for older OpenCV versions."""
    aruco_dict = cv2.aruco.getPredefinedDictionary(ARUCO_DICT)
    try:
        # OpenCV >= 4.7
        params = tune_params(cv2.aruco.DetectorParameters())
        detector = cv2.aruco.ArucoDetector(aruco_dict, params)
        return ("new", detector, aruco_dict, params)
    except AttributeError:
        # Older OpenCV
        params = tune_params(cv2.aruco.DetectorParameters_create())
        return ("old", None, aruco_dict, params)


def detect_markers(detector_bundle, frame):
    kind, detector, aruco_dict, params = detector_bundle
    if kind == "new":
        corners, ids, _ = detector.detectMarkers(frame)
    else:
        corners, ids, _ = cv2.aruco.detectMarkers(frame, aruco_dict, parameters=params)
    return corners, ids


def main():
    # MQTT
    mqtt_client = mqtt.Client()
    mqtt_client.username_pw_set(MQTT_USER, MQTT_PASS)
    try:
        mqtt_client.connect(MQTT_HOST, MQTT_PORT)
        mqtt_client.loop_start()
        print(f"Connected to MQTT broker at {MQTT_HOST}:{MQTT_PORT}")
    except Exception as e:
        print(f"[MQTT] Could not connect ({e}). Tracker will keep running without publishing.")
        mqtt_client = None

    # Camera (V4L2 backend, skipping GStreamer)
    cap = cv2.VideoCapture(CAMERA_INDEX, cv2.CAP_V4L2)
    if not cap.isOpened():
        print(f"ERROR: could not open camera {CAMERA_INDEX}.")
        return
    cap.set(cv2.CAP_PROP_FPS, CAMERA_FPS)              # request a higher frame rate
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)               # no stale frames in the buffer
    print(f"[CAM] requested FPS: {CAMERA_FPS}, actual FPS: {cap.get(cv2.CAP_PROP_FPS)}")
    print("ArUco + Cube Tracker running. Press Q to quit.")
    print(f"Waiting for reference marker (ID {REFERENCE_MARKER_ID}, "
          f"{REFERENCE_SIZE_CM}x{REFERENCE_SIZE_CM} cm)...")

    detector_bundle = make_detector()
    last_publish_time = 0.0
    ref_seen = False
    last_ref_warn = 0.0

    # REMEMBER the last known scale/arena: missing one frame shouldn't break everything
    scale_cm_per_pixel = None
    arena_size_cm = None
    arena_origin_cm = None

    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                print("[CAM] failed to read frame")
                break

            frame_h, frame_w = frame.shape[:2]
            corners_list, ids = detect_markers(detector_bundle, frame)

            robot_data = {}
            detected_ids = [int(i) for i in ids.flatten()] if ids is not None else []
            ref_in_frame = REFERENCE_MARKER_ID in detected_ids

            if ids is not None:
                # look for the reference marker for the scale
                # (if we don't see it for a moment, the LAST known scale stays in use)
                for corners, marker_id in zip(corners_list, ids.flatten()):
                    if marker_id == REFERENCE_MARKER_ID:
                        size_px = get_marker_size_pixels(corners)
                        if size_px > 0:
                            scale_cm_per_pixel = REFERENCE_SIZE_CM / size_px
                            arena_size_cm = (pixels_to_cm(frame_w, scale_cm_per_pixel),
                                             pixels_to_cm(frame_h, scale_cm_per_pixel))
                            ocx, ocy = get_marker_center(corners)
                            arena_origin_cm = (pixels_to_cm(ocx, scale_cm_per_pixel),
                                               pixels_to_cm(ocy, scale_cm_per_pixel))
                            draw_reference_info(frame, corners, int(marker_id),
                                                arena_origin_cm)
                            if not ref_seen:
                                print("Reference marker found - scale set.")
                                ref_seen = True

                # then the robots
                for corners, marker_id in zip(corners_list, ids.flatten()):
                    marker_id = int(marker_id)
                    if marker_id in ROBOT_IDS and scale_cm_per_pixel is not None:
                        cx_px, cy_px = get_marker_center(corners)
                        pos_cm = (pixels_to_cm(cx_px, scale_cm_per_pixel),
                                  pixels_to_cm(cy_px, scale_cm_per_pixel))
                        angle = get_marker_angle(corners)
                        robot_data[marker_id] = {"pos_cm": pos_cm, "angle": angle}
                        draw_robot_info(frame, corners, marker_id, pos_cm, angle,
                                        marker_id in PHYSICAL_IDS)

            # detect the cube
            cube_payload = None
            cube_result, cube_mask = detect_red_cube(frame, scale_cm_per_pixel)
            if SHOW_MASK:
                cv2.imshow("Cube mask", cube_mask)
            if cube_result is not None and scale_cm_per_pixel is not None:
                cx_px, cy_px, x, y, w, h, size_cm = cube_result
                pos_cm = (pixels_to_cm(cx_px, scale_cm_per_pixel),
                          pixels_to_cm(cy_px, scale_cm_per_pixel))
                draw_cube_info(frame, cube_result, pos_cm)
                cube_payload = {"pos_cm": list(pos_cm), "size_cm": size_cm}

            # -- publish at a fixed interval --
            now = time.time()
            if mqtt_client is not None and (now - last_publish_time) >= PUBLISH_INTERVAL_S:
                last_publish_time = now

                for marker_id, info in robot_data.items():
                    posx, posy = info["pos_cm"]
                    payload = {
                        "posx": fmt(posx),
                        "posy": fmt(posy),
                        "angle": fmt(info["angle"]),
                    }
                    mqtt_client.publish(f"{MQTT_TOPIC_BASE}/{marker_id}/position",
                                        json.dumps(payload))

                if arena_size_cm is not None:
                    ax, ay = arena_size_cm
                    mqtt_client.publish(
                        f"{MQTT_TOPIC_BASE}/arena/size",
                        json.dumps({"x": fmt(ax), "y": fmt(ay)}))

                # arena position: x/y of the arena marker, same format as the bots
                if arena_origin_cm is not None:
                    mqtt_client.publish(
                        f"{MQTT_TOPIC_BASE}/arena/position",
                        json.dumps({"posx": fmt(arena_origin_cm[0]),
                                    "posy": fmt(arena_origin_cm[1])}))

                if cube_payload is not None:
                    posx, posy = cube_payload["pos_cm"]
                    size_cm = cube_payload["size_cm"]
                    target_payload = {
                        "posx": fmt(posx),
                        "posy": fmt(posy),
                        # note: 'size' uses a DOT, per the spec
                        "size": fmt_dot(size_cm) if size_cm is not None else "0.0",
                    }
                    mqtt_client.publish(f"{MQTT_TOPIC_BASE}/target/position",
                                        json.dumps(target_payload))

            # status overlay + warning if the arena marker is missing
            cv2.putText(frame, f"IDs: {detected_ids}", (10, 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)
            if not ref_in_frame:
                cv2.putText(frame, "ARENA MARKER 0 NOT VISIBLE", (10, 45),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
                if scale_cm_per_pixel is not None:
                    cv2.putText(frame, "(using last known scale)", (10, 65),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1)
                tnow = time.time()
                if tnow - last_ref_warn > 2.0:
                    print(f"[WARNING] marker {REFERENCE_MARKER_ID} not in view. "
                          f"Visible IDs: {detected_ids}")
                    last_ref_warn = tnow

            cv2.imshow("ArUco + Cube Tracker", frame)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break

    finally:
        cap.release()
        cv2.destroyAllWindows()
        if mqtt_client is not None:
            mqtt_client.loop_stop()
            mqtt_client.disconnect()
        print("Stopped.")


if __name__ == "__main__":
    main()