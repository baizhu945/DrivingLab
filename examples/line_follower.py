"""Pure-pursuit example using geometry and observations supplied by the simulator."""

import math


def control(t, state):
    steering_limit = float(state["steer_lock_deg"])
    wheelbase = float(state["wheelbase_m"])
    steering_ratio = float(state["steering_ratio"])
    if min(steering_limit, wheelbase, steering_ratio) <= 0:
        raise ValueError("Expected positive steering and wheelbase parameters")
    distance = max(0.01, float(state["target_distance_m"]))
    curvature = 2 * math.sin(state["target_bearing_left_rad"]) / distance
    road_angle = math.atan(wheelbase * curvature)
    wheel_angle = math.degrees(road_angle) * steering_ratio
    # Slow down on curves. These demonstration targets can be supplied per run.
    cruise = float(state.get("target_speed_kmh", 18))
    lateral_limit = float(state.get("target_lateral_accel_mps2", 1))
    target = min(cruise, 3.6 * math.sqrt(lateral_limit / max(abs(curvature), 1e-6)))
    error = (target - state["speed_kmh"]) / max(cruise, 1)
    return {
        "steer_deg": max(-steering_limit, min(steering_limit, wheel_angle)),
        "throttle": max(0, min(1, error)),
        "brake": max(0, min(1, -error)),
        "gear": 1,
    }
