"""Store the latest posture result in memory only, on the Mac."""

import base64
import math
import threading
import time


class PostureStore:
    def __init__(self):
        self._lock = threading.Lock()
        self._packet = None
        self._received = 0
        self._camera_view_requested = 0
        self._calibration = None
        self._lidar_overlay = None
        self._lidar_overlay_at = 0.0

    def request_camera_view(self):
        with self._lock:
            self._camera_view_requested = time.monotonic()

    def camera_view_requested(self):
        with self._lock:
            return self._camera_view_requested != 0 and time.monotonic() - self._camera_view_requested < 10

    def update(self, packet):
        if not isinstance(packet, dict):
            raise ValueError("Expected a JSON object.")
        if packet.get("stopped") is True:
            with self._lock:
                self._packet = None
                self._calibration = None
            return
        timestamp = packet.get("timestamp_ms")
        if type(timestamp) is not int or timestamp < 0:
            raise ValueError("Invalid timestamp.")
        image = packet.get("image")
        if not isinstance(image, str) or len(image) > 700_000:
            raise ValueError("JPEG image is missing or too large.")
        try:
            jpeg = base64.b64decode(image, validate=True)
        except ValueError as error:
            raise ValueError("Invalid base64-encoded JPEG.") from error
        if not jpeg.startswith(b"\xff\xd8") or not jpeg.endswith(b"\xff\xd9"):
            raise ValueError("Invalid JPEG.")
        poses = packet.get("poses")
        if not isinstance(poses, list) or len(poses) > 1:
            raise ValueError("At most one pose is accepted.")
        for pose in poses:
            if not isinstance(pose, list) or len(pose) != 33:
                raise ValueError("A pose must contain 33 landmarks.")
            for point in pose:
                if not isinstance(point, dict) or any(
                    type(point.get(key)) not in (float, int) or not math.isfinite(point[key])
                    for key in ("x", "y", "visibility")
                ):
                    raise ValueError("Invalid pose landmark.")
        with self._lock:
            self._packet = {"timestamp_ms": timestamp, "image": image, "poses": poses}
            self._received = time.monotonic()

    def snapshot(self):
        with self._lock:
            age = time.monotonic() - self._received
            # timestamp_ms also uses the Mac monotonic clock.
            if self._packet is not None:
                age = max(age, time.monotonic() - self._packet["timestamp_ms"] / 1000)
            if self._packet is None or age >= 3:
                self._packet = None
                return {"active": False, "poses": [], "image": None}
            return {**self._packet, "active": True, "age_ms": round(age * 1000)}

    def update_calibration(self, packet):
        def number(value):
            return type(value) in (float, int) and math.isfinite(value)

        if not isinstance(packet, dict) or packet.get("phase") not in (
                "repositioning", "reference_capture", "laser_zeroing", "posture_checking"):
            raise ValueError("Invalid calibration phase.")
        if packet.get("waiting") not in ("framing", "standstill", "new_frame", "stand_upright",
                                          "lidar", "laser_feedback", "laser_home_setup",
                                          "laser_center", "laser_error", "tracking"):
            raise ValueError("Invalid calibration status.")
        stamp = packet.get("timestamp")
        if packet.get("camera_error") is not None and not isinstance(packet["camera_error"], str):
            raise ValueError("Invalid camera error.")
        if not number(stamp) or stamp > time.monotonic():
            raise ValueError("Invalid calibration timestamp.")
        distance = packet.get("distance_m")
        if distance is not None and (not number(distance) or distance <= 0):
            raise ValueError("Invalid reference distance.")
        reference = packet.get("reference")
        if reference is not None and not (
            isinstance(reference, list) and len(reference) == 2 and all(
                isinstance(segment, list) and len(segment) == 2 and all(
                    isinstance(p, list) and len(p) == 2 and all(number(v) and 0 <= v <= 1 for v in p)
                    for p in segment) for segment in reference)
        ):
            raise ValueError("Invalid reference segments.")
        target = packet.get("laser_target")
        if target is not None and not (isinstance(target, list) and len(target) == 2
                                       and all(number(angle) for angle in target)
                                       and abs(target[0]) <= 90 and target[1] == 0):
            raise ValueError("Invalid level laser reference.")
        if type(packet.get("simulated_zero")) is not bool or type(packet.get("servo_home_reached", False)) is not bool:
            raise ValueError("Invalid laser zero status.")
        score = packet.get("score")
        if score is not None and (type(score) is not int or not 0 <= score <= 100
                                  or not number(packet.get("score_time")) or packet["score_time"] > stamp):
            raise ValueError("Invalid calibrated score.")
        with self._lock:
            self._calibration = packet

    def calibration_snapshot(self):
        now = time.monotonic()
        with self._lock:
            packet = self._calibration
            if packet is None or now - packet["timestamp"] >= 3:
                self._calibration = None
                return None
            if packet.get("score") is not None and now - packet["score_time"] > 0.5:
                return {**packet, "score": None}
            return packet

    def update_lidar_overlay(self, packet):
        def valid_xy(value):
            return (isinstance(value, list) and len(value) == 2
                    and all(type(v) in (float, int) and math.isfinite(v) for v in value))

        if not isinstance(packet, dict):
            raise ValueError("Expected a JSON object.")
        if packet.get("active") is False:
            with self._lock:
                self._lidar_overlay = None
                self._lidar_overlay_at = 0.0
            return
        axes = packet.get("axes")
        if axes is not None and not (isinstance(axes, dict) and valid_xy(axes.get("x")) and valid_xy(axes.get("z"))):
            raise ValueError("Invalid LiDAR axes.")
        midpoint = packet.get("midpoint")
        if midpoint is not None and not valid_xy(midpoint):
            raise ValueError("Invalid midpoint.")
        legs = packet.get("legs")
        if legs is not None and not (isinstance(legs, dict) and valid_xy(legs.get("left")) and valid_xy(legs.get("right"))):
            raise ValueError("Invalid leg reference points.")
        target = packet.get("target")
        if target is not None and not valid_xy(target):
            raise ValueError("Invalid planned target.")
        zone = packet.get("zone")
        if zone is not None and not (valid_xy(zone) and zone[0] > 0 and zone[1] > 0):
            raise ValueError("Invalid detection zone radii.")
        live = packet.get("live")
        clean_live = None
        if live is not None:
            if not isinstance(live, dict):
                raise ValueError("Invalid live projection payload.")
            clean_live = {}
            for key in ("leg_xz", "leg_xy", "raycast_xz", "target_xz", "delta_xz_cm"):
                value = live.get(key)
                if value is not None:
                    if not valid_xy(value):
                        raise ValueError(f"Invalid live.{key}.")
                    clean_live[key] = value
        clean = {
            "active": True,
            "axes": axes,
            "midpoint": midpoint,
            "legs": legs,
            "target": target,
            "zone": zone,
            "foot": packet.get("foot") if packet.get("foot") in ("left", "right") else None,
            "step": packet.get("step") if type(packet.get("step")) is int else None,
            "gather": bool(packet.get("gather", False)),
            "live": clean_live,
        }
        with self._lock:
            self._lidar_overlay = clean
            self._lidar_overlay_at = time.monotonic()

    def lidar_overlay_snapshot(self):
        with self._lock:
            if self._lidar_overlay is None or time.monotonic() - self._lidar_overlay_at >= 60:
                self._lidar_overlay = None
                return {"active": False}
            return dict(self._lidar_overlay)
