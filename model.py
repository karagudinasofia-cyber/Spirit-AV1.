import math


import numpy as np


G=9.81
RHO0=1.13
H=8100.0
M0=16425.0
M_EMPTY=12345.0
H0=71.2
T0=157900.0
C=1.13*10**(-5)
SCD0=3.57
K_DIV_S=0.00111
SCL0=-8.84
SCL_ALPHA=2463.0
SCD_GEAR=1.10
GROUND_LIFT=100.1
GROUND_DRAG=9.3
ROTATE_LIFT=63.73
MU=0.02
DT=0.1

def density(h):
    return RHO0*math.exp(-h/H)


def thrust_max(h,v=0.0):
    return T0*math.exp(-0.0001144*h-0.00000059*v**2)

def aerodynamic_forces(v,h,alpha,gear=False):

    q=density(h)*v**2/2
    cl_area=SCL0+SCL_ALPHA*alpha
    cd_area=SCD0+K_DIV_S*cl_area**2
    if gear:
        cd_area+=SCD_GEAR
    return q*cl_area,q*cd_area

def mass_rate(thrust):
    return -C*thrust

def takeoff_speed(m):
    return math.sqrt(2*m*G/(density(H0)*ROTATE_LIFT))

def ground_acceleration(v,m,t):
    q=density(H0)*v**2/2
    lift,drag=q*GROUND_LIFT,q*GROUND_DRAG
    normal=max(0.0,m*G-lift)
    thrust=thrust_max(H0,v)*min(0.84,1.37*(1-math.exp(-t/13.7)))
    return (thrust-drag-MU*normal)/m,thrust

def balanced_drag(v,h,m,gear=False):
    q=density(h)*v**2/2
    cl_area=m*G/q
    alpha=(cl_area-SCL0)/SCL_ALPHA
    _,drag=aerodynamic_forces(v,h,alpha,gear)
    return drag

def stage_duration(h1,h2,v1,v2,m,gear,gamma):
    h_mean=(h1+h2)/2
    v_mean=(v1+v2)/2
    drag=balanced_drag(v_mean,h_mean,m,gear)
    thrust=thrust_max(h_mean,v_mean)
    excess_power=(thrust-drag)*v_mean
    energy=m*G*(h2-h1)+m*(v2**2-v1**2)/2
    if excess_power<=0 or energy<=0:
        raise ValueError("Недопустимый участок учебной модели")
    duration=max(energy/excess_power,(h2-h1)/(v_mean*math.sin(gamma)))
    thrust=drag+energy/(duration*v_mean)
    return duration,thrust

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
    if target_h not in (1000,3000):
        raise ValueError("Предусмотрены два учебных эксперимента: 1000 и 3000 м")
    rows=[]
    state=(0.0,0.0,H0,0.0,M0)
    while state[0]<60:
        t,x,h,v,m=state
        if v>=takeoff_speed(m):
            break
        a,thrust=ground_acceleration(v,m,t+DT/2)
        v2=max(0.0,v+a*DT)
        state=append_stage(rows,state,H0,v2,DT,thrust,"ground_roll")
    else:
        raise RuntimeError("Отрыв не достигнут")

    v_to=state[3]
    while state[2]<target_h-30:
        t,x,h,v,m=state
        boundary=target_h-300 if h<target_h-300 else target_h-30
        h2=min(h+20,boundary)
        if h<H0+150<h2:
            h2=H0+150
        gear=h<H0+150
        h_mean=(h+h2)/2
        gamma=min(math.radians(6),0.0005*(target_h-h_mean))
        if h<target_h-300:
            v2=110.0-(110.0-v_to)*math.exp(-(h2-H0)/25)
            phase="climb"
        else:
            v2=min(130.0,v+0.9*(h2-h)/(v*math.sin(gamma)))
            phase="level_off"
        duration,thrust=stage_duration(h,h2,v,v2,m,gear,gamma)
        state=append_stage(rows,state,h2,v2,duration,thrust,phase)

    t,x,h,v,m=state
    duration=15.0
    v_mean=(v+130.0)/2
    energy=m*G*(target_h-h)+m*(130.0**2-v**2)/2
    drag=balanced_drag(v_mean,(h+target_h)/2,m)
    thrust=drag+energy/(duration*v_mean)
    if not 0<=thrust<=thrust_max((h+target_h)/2,v_mean):
        raise ValueError("Режим стабилизации недостижим")
    state=append_stage(rows,state,target_h,130.0,duration,thrust,"settle")
    for _ in range(60):
        t,x,h,v,m=state
        thrust=balanced_drag(v,h,m)
        if thrust>thrust_max(h,v):
            raise ValueError("Недостаточная тяга для заданного учебного режима")
        state=append_stage(rows,state,h,v,1.0,thrust,"cruise")
    t,x,h,v,m=state
    rows.append({
        "time": t,
        "distance": x,
        "altitude": h,
        "speed": v,
        "mass": m,
        "acceleration": 0.0,
        "phase": "cruise"
    })
    return rows
