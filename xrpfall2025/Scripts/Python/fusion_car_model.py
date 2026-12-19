"""
fusion_car_model.py

The kart's dynamics model: the one place it's written down. Both use it:
    - ackermann_simple_ekf.predict()  (the EKF's prediction step)
    - Scripts/Python/Tools/twin_replay.py           (the digital twin: the recorded inputs
                                        run through this model on their own)
so whatever you change here, and whatever the twin's tuning shows, carries
straight over to the EKF.

State  [x, y, theta, v]
    x, y   position of the middle of the rear axle, metres
    theta  heading, radians, counter-clockwise
    v      forward speed, m/s
Input
    u      throttle command, -1..1 (the XRP turns it into a wheel speed)
    gamma  steering servo angle, radians (servo_center = straight ahead, nominally 90 deg)

Kinematic bicycle model, with the speed following the throttle:
    x'     = v cos(theta)
    y'     = v sin(theta)
    theta' = v k                       k = steer_sign tan(r (gamma - servo_center)) / L
             r = steer_ratio_left when that turns the kart left (counter-clockwise),
                 steer_ratio_right when it turns it right
    v'     = -beta v + alpha u / f     steady speed = alpha / beta * u / f
             f = 1 + turn_slip * track / 2 * |k|   (wheel_speed_factor)

Turn slip: both rear wheels are driven at the same speed, with no differential,
but in a turn the inner one should turn slower than the outer one. The outer
wheel (with the weight on it) grips and the inner one slips, so the kart moves
slower than its wheels: the wheels (and so the encoders) turn f times faster
than the middle of the rear axle moves. turn_slip = 0: no such slip (f = 1);
1: the outer wheel grips completely; in between: both slip partly.

Parameters (a dict, see params()):
    L            wheelbase, m
    steer_ratio  front-wheel angle per servo angle (the steering linkage)
    steer_ratio_left / steer_ratio_right
                 the same, separately for left and right turns (a linkage often
                 turns the wheels further one way); both default to steer_ratio
    steer_sign   +1 if a servo angle below the centre turns the kart clockwise, -1 if counter-clockwise
    servo_center the servo angle at which the kart actually drives straight, radians
                 (90 deg nominally; trim in the linkage moves it)
    beta         how quickly the speed follows the throttle, 1/s
    alpha        throttle -> acceleration, (m/s^2) per unit throttle; alpha / beta = top speed
    track        distance between the rear wheels, m
    turn_slip    0..1, see above
    diff_gain    the XRP's electronic differential (DIFF_GAIN in xrp_raw_sensors.py):
                 it drives the outer rear wheel faster than the throttle's speed,
                 capped at full speed, so in a sharp turn near full throttle the
                 kart goes slower than the throttle asks. 0 = no differential
"""

import math

# steer_ratio * (gamma - servo_center) is cut off short of +-90 deg, where tan() blows up
MAX_STEER_RAD = math.radians(80)


def params(L, steer_ratio, steer_sign, beta, alpha, servo_center_deg=90.0, track=0.0, turn_slip=0.0,
           steer_ratio_left=None, steer_ratio_right=None, diff_gain=0.0):
    return {"L": float(L), "steer_ratio": float(steer_ratio), "steer_sign": float(steer_sign),
            "steer_ratio_left": float(steer_ratio if steer_ratio_left is None else steer_ratio_left),
            "steer_ratio_right": float(steer_ratio if steer_ratio_right is None else steer_ratio_right),
            "beta": float(beta), "alpha": float(alpha),
            "servo_center": math.radians(float(servo_center_deg)),
            "track": float(track), "turn_slip": float(turn_slip), "diff_gain": float(diff_gain)}


def wheel_speed_factor(k, P):
    """How much faster the rear wheels (and encoders) turn than the middle of the
    rear axle moves, at turn per metre k (see turn slip above). 1 when straight."""
    return 1.0 + P.get("turn_slip", 0.0) * P.get("track", 0.0) / 2 * abs(k)


def turn_per_metre(gamma, P):
    """theta' / v for servo angle gamma (radians)."""
    off = gamma - P.get("servo_center", math.pi / 2)
    # left (counter-clockwise) when steer_sign * off > 0
    ratio = P.get("steer_ratio_left", P["steer_ratio"]) if P["steer_sign"] * off > 0 \
        else P.get("steer_ratio_right", P["steer_ratio"])
    steer = ratio * off
    steer = max(-MAX_STEER_RAD, min(MAX_STEER_RAD, steer))
    return P["steer_sign"] * math.tan(steer) / P["L"]


def wrap_pi(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def step(x, y, th, v, u, k, P, dt):
    """One Euler step of length dt, with throttle u and turn per metre k
    (turn_per_metre(gamma, P)). Returns the new (x, y, theta, v)."""
    c, s = math.cos(th), math.sin(th)
    f = wheel_speed_factor(k, P)
    g = P.get("diff_gain", 0.0)
    if g > 0:
        # the differential's outer wheel is capped at full speed (as on the XRP)
        lim = 1.0 / (1.0 + min(0.9, g * P.get("track", 0.0) / 2 * abs(k)))
        u = max(-lim, min(lim, u))
    return (x + v * c * dt,
            y + v * s * dt,
            wrap_pi(th + v * k * dt),
            v + (-P["beta"] * v + P["alpha"] * u / f) * dt)

def jacobian(th, v, k, P, dt):
    """d(new state) / d(state) of step(), at the state before it, as rows.
    (The turn slip factor depends only on the steering input, not the state.)"""
    c, s = math.cos(th), math.sin(th)
    return [[1.0, 0.0, -v * s * dt, c * dt],
            [0.0, 1.0,  v * c * dt, s * dt],
            [0.0, 0.0,  1.0,        k * dt],
            [0.0, 0.0,  0.0,        1.0 - P["beta"] * dt]]
