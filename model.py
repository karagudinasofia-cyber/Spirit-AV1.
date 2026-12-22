import math

import numpy as np

G = 9.81
RHO0 = 1.225
H = 9400.0
M0 = 115000.0
M_EMPTY = 71700.0
S = 478.0
T0 = 307800.0
C = 1.84*10**(-5)
CD0 = 0.0065
K = 0.102
CL0 = 0.0
CL_ALPHA = 4.0
CD_GEAR = 0.015
MU = 0.02
H0 = 775.0
DT = 0.05

def density(h):
    return RHO0 * math.exp(-h / H)

def thrust_max(h):
    return T0 * (density(h) / RHO0) ** 0.7

def aerodynamic_forces(v, h, alpha, gear=False):

    q = density(h) * v ** 2 / 2
    cl = CL0 + CL_ALPHA * alpha
    cd = CD0 + K * cl ** 2
    if gear:
        cd += CD_GEAR
    lift = q * S * cl
    drag = q * S * cd
    return lift, drag

def mass_rate(thrust):
    return -C * thrust

def takeoff_speed(m):

    alpha = math.radians(10)
    cl = CL0 + CL_ALPHA * alpha
    return math.sqrt(2 * (m * G - thrust_max(H0) * math.sin(alpha)) / (density(H0) * S * cl))

def ground_acceleration(v, m):

    lift, drag = aerodynamic_forces(v, H0, 0.0, True)
    normal = max(0.0, m * G - lift)
    friction = MU * normal
    return (thrust_max(H0) - drag - friction) / m

def balanced_drag(v, h, m, gear=False):

    q = density(h) * v ** 2 / 2
    cl = m * G / (q * S)
    alpha = (cl - CL0) / CL_ALPHA
    _, drag = aerodynamic_forces(v, h, alpha, gear)
    return drag

def stage_duration(h1, h2, v1, v2, m, gear=False):

    h_mean = (h1 + h2) / 2
    v_mean = (v1 + v2) / 2
    thrust = thrust_max(h_mean)
    drag = balanced_drag(v_mean, h_mean, m, gear)
    excess_power = (thrust - drag) * v_mean
    energy = m * G * (h2 - h1) + m * (v2 ** 2 - v1 ** 2) / 2
    if excess_power <= 0 or energy <= 0:
        raise ValueError("Недопустимый участок учебной модели")
    return energy / excess_power, thrust

def append_stage(rows, state, h2, v2, duration, thrust, phase):

    t, x, h1, v1, m = state
    m2 = m + mass_rate(thrust) * duration
    if duration <= 0 or m2 <= M_EMPTY:
        raise ValueError("Недопустимая длительность или масса")
    acceleration = (v2 - v1) / duration
    vertical_speed = (h2 - h1) / duration
    v_mean = (v1 + v2) / 2
    if abs(vertical_speed) > min(v1, v2) and h2 != h1:
        raise ValueError("Недопустимая вертикальная скорость участка")

    horizontal_speed = math.sqrt(max(0.0, v_mean ** 2 - vertical_speed ** 2))
    n = max(1, math.ceil(duration / DT))
    for fraction in np.linspace(0.0, 1.0, n, endpoint=False):
        tau = duration * fraction
        distance = x + horizontal_speed * tau
        if h2 == h1:
            distance = x + v1 * tau + acceleration * tau ** 2 / 2
        rows.append({
            "time": t + duration * fraction,
            "distance": distance,
            "altitude": h1 + (h2 - h1) * fraction,
            "speed": v1 + (v2 - v1) * fraction,
            "mass": m + (m2 - m) * fraction,
            "acceleration": acceleration,
            "phase": phase
        })
    return t + duration, x + horizontal_speed * duration, h2, v2, m2

def simulate(target_h):
    if target_h not in (1000, 3000):
        raise ValueError("Предусмотрены два учебных эксперимента: 1000 и 3000 м")
    rows = []
    state = (0.0, 0.0, H0, 0.0, M0)

    v_to = takeoff_speed(M0)
    a = ground_acceleration(v_to / 2, M0)
    if a <= 0:
        raise ValueError("Недопустимое ускорение разбега")
    state = append_stage(rows, state, H0, v_to, v_to / a, thrust_max(H0), "ground_roll")

    stages = [(925.0, 110.0, True)]
    if target_h == 3000:
        stages.append((2000.0, 110.0, False))
    stages.extend([(float(target_h), 110.0, False), (float(target_h), 130.0, False)])
    for h2, v2, gear in stages:
        t, x, h1, v1, m = state
        duration, thrust = stage_duration(h1, h2, v1, v2, m, gear)
        phase = "climb" if h2 > h1 else "settle"
        state = append_stage(rows, state, h2, v2, duration, thrust, phase)

    for _ in range(60):
        t, x, h, v, m = state
        thrust = balanced_drag(v, h, m)
        if thrust > thrust_max(h):
            raise ValueError("Недостаточная тяга для заданного учебного режима")
        state = append_stage(rows, state, h, v, 1.0, thrust, "cruise")
    t, x, h, v, m = state
    rows.append({"time": t, "distance": x, "altitude": h, "speed": v,
                 "mass": m, "acceleration": 0.0, "phase": "cruise"})
    return rows
