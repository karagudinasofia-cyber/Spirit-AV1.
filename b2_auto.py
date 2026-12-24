# -*- coding: utf-8 -*-
"""Автоматический опыт B2_experiment в KSP 1.12.3, Python 3.9+, krpc 0.5.4.

Запуск в PyCharm или в терминале
  py b2_auto.py                  1000 м над уровнем моря
  py b2_auto.py --altitude 3000  3000 м над уровнем моря

Только для KSP. Начальное состояние — свежий самолёт на ВПП KSC.
Ввести LAUNCH. В конце программа сохраняет CSV и TXT, запрашивает паузу
в KSP и освобождает управление. Ctrl+C прерывает опыт. Автопосадки нет.
"""
import argparse
import csv
import math
import time
from datetime import datetime
from pathlib import Path
from statistics import fmean

VERSION = "B2_auto_2"
ALTITUDE = 1000
CLIMB_V, CRUISE_V = 110.0, 130.0
SETTLE_S, MEASURE_S = 15.0, 60.0
PERIOD = 0.1  # целевой шаг по UT, реальный шаг записывается
TOLERANCES = (30.0, 5.0, 2.0, 5.0)  # высота, скорость, Vв, крен


def clip(x, low, high):
    return min(high, max(low, x))


def slew(old, new, rate, dt):
    return old + clip(new-old, -rate*dt, rate*dt)


def smooth(old, new, tau, dt):
    return old + (new-old) * (-math.expm1(-dt/tau))


def situation_name(value):
    return str(value).lower().split(".")[-1]


class Pilot:
    """Внешние контуры высоты, тангажа и скорости. kRPC управляет рулями."""

    def __init__(self, goal, pitch, heading, runway):
        self.goal, self.heading, self.runway = goal, heading, runway
        self.pitch = self.prev_pitch = pitch
        self.rate = self.vz = self.bias = self.gas_i = 0.0
        self.gas, self.steer = 0.25, 0.0
        self.v_ref, self.gamma_ref = None, None
        self.trim, self.drag = 1.2, None
        self.liftoff = self.level = self.near = self.measure = None
        self.phase = "ground_roll"
        self.gear_up = False
        self.rotated = False
        self.problem = ""
        self.finished = False

    def update(self, t, dt, d, flying):
        v, h = d["speed_surface_m_s"], d["mean_altitude_m"]
        p, w, roll = d["pitch_deg"], d["vertical_speed_m_s"], d["roll_deg"]
        step = min(dt, 0.35)
        if dt > 1.5:
            self.problem = "Перерыв телеметрии более 1,5 с UT"
            return
        if 0.02 < dt < 0.45:
            self.rate = smooth(self.rate, clip((p-self.prev_pitch)/dt, -10, 10), 0.35, dt)
        else:
            self.rate = 0
        self.prev_pitch = p
        self.vz = smooth(self.vz, w, 1.0, step)
        if self.liftoff is None:
            err = (self.heading-d["heading_deg"]+180) % 360-180
            if not flying:
                if t > 45 or v > 75 or (v > 20 and abs(err) > 25):
                    self.problem = "Прерван разбег по времени, скорости или курсу"
                    return
                self.gas = min(0.84, self.gas+0.06*step)
                self.steer = (clip(-0.012*err, -0.18, 0.18) if v < 45
                              else clip(-0.006*err, -0.08, 0.08))
                if v >= 50:
                    self.rotated = True
                if self.rotated:
                    self.pitch = 5.0
                return
            self.liftoff, self.steer = t, 0.0
            self.phase = "climb"
            self.pitch = 5.0
            self.drag = d["drag_magnitude_N"]
        age = t-self.liftoff
        if not flying and age > 1:
            self.problem = "После отрыва потерян статус flying"
        elif abs(roll) > 50 or (age > 8 and (v < 75 or w < -25)):
            self.problem = "Выход за пределы по крену, скорости или снижению"
        elif d["available_thrust_N"] < 1:
            self.problem = "Нет доступной тяги"
        elif age > 160 + self.goal/6 and self.measure is None:
            self.problem = "Не достигнута зона измерения по высоте"
        elif self.measure is not None and abs(h-self.goal) > 180:
            self.problem = "Во время измерения отклонение высоты превысило 180 м"
        if self.problem:
            return
        if h-self.runway >= 150:
            self.gear_up = True
        dh = self.goal-h
        if self.level is None and dh <= 300:
            self.level, self.phase = t, "level_off"
        # Переход однократный. Измеряем и хорошие, и плохие отсчёты.
        if self.near is None and abs(dh) <= 30:
            self.near, self.phase = t, "settle"
        if self.near is not None and self.measure is None and t-self.near >= SETTLE_S-1e-6:
            self.measure, self.phase = t, "cruise"
        if self.measure is not None and t-self.measure >= MEASURE_S-1e-6:
            self.finished = True

        # Скорость растёт по времени, а не вслед за колебаниями высоты.
        self.v_ref = CLIMB_V if self.level is None else min(CRUISE_V, CLIMB_V+(t-self.level)*0.90)
        # За ~200 м до цели начинаем уменьшать вертикальную скорость.
        # При недоборе скорости снижаем требование к крутизне набора.
        max_angle = clip(6.0 - 0.20*max(0, 96-v), 2.5, 6.0)
        if age < 3:
            max_angle = max(max_angle, 4)
        self.gamma_ref = clip(math.degrees(0.0005*dh), -2.5, max_angle)
        w_ref = v * math.sin(math.radians(self.gamma_ref))
        # Балансировочный угол из q и измеренной разности тангажа и угла пути.
        # Медленно уточняем его только при спокойном полёте.
        estimate = clip(5500/max(1000, d["dynamic_pressure_Pa"]), 0.15, 1.8)
        if abs(self.rate) < 0.45 and abs(roll) < 6 and age > 6:
            alpha = clip(p-d["flight_path_angle_deg"], 0, 2.5)
            estimate = 0.25*estimate + 0.75*alpha
        self.trim = smooth(self.trim, estimate, 6.0, step)
        if age > 12 and abs(self.rate) < 0.6 and abs(self.vz-w_ref) < 4:
            self.bias = clip(self.bias + 0.009*(w_ref-self.vz)*step, -0.85, 0.85)
        # Демпфирование по скорости тангажа. Когда нос уже движется вверх,
        # уменьшаем задание, не дожидаясь превышения требуемого угла.
        aim = (self.gamma_ref + self.trim + self.bias
               + clip(0.070*(w_ref-self.vz), -0.8, 0.8)
               - clip(1.95*self.rate, -3.2, 3.2))
        low = 2.0 if h < self.runway+65 else -3.0
        self.pitch = slew(self.pitch, clip(aim, low, 8.0), 1.6, step)

        # Тяга на преодоление сопротивления и набор + ПИ-коррекция по V.
        # Интегратор заблокирован при насыщении и на начальном разгоне.
        self.drag = smooth(self.drag, d["drag_magnitude_N"], 3.5, step)
        m, available = d["mass_kg"], d["available_thrust_N"]
        e = self.v_ref-v
        base = (self.drag + m*9.81*math.sin(math.radians(self.gamma_ref)))/available
        raw = base + 0.021*e + self.gas_i
        if abs(e) < 8 and 0.04 < raw < 0.92 and age > 10:
            self.gas_i = clip(self.gas_i + 0.00085*e*step, -0.16, 0.16)
        floor = 0.84 if v < 85 else 0.04
        self.gas = slew(self.gas, clip(raw, floor, 0.92), 0.11, step)

    def metrics(self, t, d):
        values = (self.goal-d["mean_altitude_m"], CRUISE_V-d["speed_surface_m_s"],
                  d["vertical_speed_m_s"], d["roll_deg"])
        reasons = [key for key, x, tol in zip(("h", "v", "vz", "roll"), values, TOLERANCES)
                   if abs(x) > tol]
        measuring = self.measure is not None
        return dict(target_pitch_deg=self.pitch, target_roll_deg=0, target_heading_deg=self.heading,
                    target_altitude_m=self.goal, altitude_error_m=values[0],
                    target_speed_m_s=self.v_ref, target_flight_path_angle_deg=self.gamma_ref,
                    commanded_throttle_0_1=self.gas, wheel_steering_command=self.steer,
                    pitch_rate_filtered_deg_s=self.rate, vertical_speed_filtered_m_s=self.vz,
                    trim_deg=self.trim, pitch_correction_deg=self.bias, throttle_integral=self.gas_i,
                    measurement_s=round(t-self.measure, 5) if measuring else "",
                    in_tolerance=int(not reasons) if measuring else "",
                    outside="|".join(reasons) if measuring else "", stop_reason=self.problem)
def create_streams(conn, vessel, flight_motion, flight_attitude, control):
    """Создаёт потоки kRPC.

    ВАЖНО: flight_motion использует body.reference_frame, чтобы получать
    скорость относительно вращающейся поверхности. flight_attitude использует
    vessel.surface_reference_frame, чтобы получать pitch/heading/roll
    относительно местного горизонта. Если читать скорость в vessel.surface_reference_frame,
    она будет равна нулю, потому что эта система отсчёта движется вместе с самолётом.
    """
    fields = {
        "mission_elapsed_s": (vessel, "met"),
        "mass_kg": (vessel, "mass"),
        "dry_mass_kg": (vessel, "dry_mass"),
        "surface_altitude_m": (flight_motion, "surface_altitude"),
        "mean_altitude_m": (flight_motion, "mean_altitude"),
        "speed_surface_m_s": (flight_motion, "speed"),
        # Surface speed is taken in body.reference_frame; local vertical/horizontal
        # components are calculated below from position and velocity vectors.
        "pitch_deg": (flight_attitude, "pitch"),
        "heading_deg": (flight_attitude, "heading"),
        "roll_deg": (flight_attitude, "roll"),
        "angle_of_attack_deg": (flight_motion, "angle_of_attack"),
        "sideslip_angle_deg": (flight_motion, "sideslip_angle"),
        "throttle_0_1": (control, "throttle"),
        "thrust_N": (vessel, "thrust"),
        "available_thrust_N": (vessel, "available_thrust"),
        "max_thrust_N": (vessel, "max_thrust"),
        "air_density_kg_m3": (flight_motion, "atmosphere_density"),
        "dynamic_pressure_Pa": (flight_motion, "dynamic_pressure"),
        "lift_vector": (flight_motion, "lift"),
        "drag_vector": (flight_motion, "drag"),
        "mach": (flight_motion, "mach"),
        "latitude_deg": (flight_motion, "latitude"),
        "longitude_deg": (flight_motion, "longitude"),
    }
    streams = {
        name: conn.add_stream(getattr, obj, attribute)
        for name, (obj, attribute) in fields.items()
    }
    streams["velocity_vector"] = conn.add_stream(vessel.velocity, vessel.orbit.body.reference_frame)
    streams["position_vector"] = conn.add_stream(vessel.position, vessel.orbit.body.reference_frame)
    return streams


def snapshot(streams):
    row = {k: stream() for k, stream in streams.items()}
    pos = row.pop("position_vector")
    vel = row.pop("velocity_vector")
    vz = sum(x*y for x, y in zip(pos, vel)) / math.hypot(*pos)
    vh = math.sqrt(max(0, sum(x*x for x in vel) - vz*vz))
    row["horizontal_speed_m_s"] = vh
    row["vertical_speed_m_s"] = vz
    row["flight_path_angle_deg"] = math.degrees(math.atan2(vz, vh))
    for key in ("lift", "drag"):
        row[key + "_magnitude_N"] = math.hypot(*row.pop(key + "_vector"))
    # При нулевой скорости направление потока может быть не определено.
    for key in ("angle_of_attack_deg", "sideslip_angle_deg"):
        if not math.isfinite(row[key]):
            row[key] = ""
    if not all(math.isfinite(x) for x in row.values() if x != ""):
        raise RuntimeError("В телеметрии есть некорректное число.")
    return row


def summary(rows, goal, result):
    block = [r for r in rows if r["phase"] == "cruise"]
    lines = [f"B2_experiment / {VERSION} / KSP / {goal} м над уровнем моря", result,
             f"Строк телеметрии {len(rows)}. Время в секундах от начала опыта по UT."]
    if rows:
        lines.append(f"Запись {rows[-1]['elapsed_s']:.2f} с. Горизонтальный путь {rows[-1]['path_m']:.1f} м.")
        lines.append(f"Максимальный интервал отсчётов {max(r['dt_s'] for r in rows):.3f} с.")
    first = next((r for r in rows if situation_name(r["situation"]) == "flying"), None)
    if first:
        lines.append(f"Первый flying при t={first['elapsed_s']:.2f} с, V={first['speed_surface_m_s']:.2f} м/с, "
                     f"путь {first['path_m']:.1f} м.")
    if not block:
        return "\n".join(lines+["Измерение горизонтального участка не началось."])
    lines.append(f"Окно измерения {block[0]['elapsed_s']:.2f}…{block[-1]['elapsed_s']:.2f} с, "
                 f"{len(block)} отсчётов. Все средние арифметические по отсчётам.")
    for key, label in (("mean_altitude_m", "Высота, м"), ("speed_surface_m_s", "Скорость, м/с"),
                       ("vertical_speed_m_s", "Вертикальная скорость, м/с"), ("roll_deg", "Крен, град"),
                       ("pitch_deg", "Тангаж, град"), ("thrust_N", "Тяга, Н")):
        x = [r[key] for r in block]
        lines.append(f"{label}   среднее {fmean(x):.2f}   мин. {min(x):.2f}   макс. {max(x):.2f}")
    start = None
    longest = 0.0
    for r in block:
        if not r["in_tolerance"] or r["dt_s"] > 0.5:
            start = None
        if r["in_tolerance"]:
            if start is None:
                start = r["elapsed_s"]
            longest = max(longest, r["elapsed_s"]-start)
    lines += [f"Допуски опыта относительно {goal} м, {CRUISE_V:.0f} м/с, нулевых Vв и крена",
              "±30 м, ±5 м/с, ±2 м/с, ±5° соответственно.",
              f"В допусках одновременно {fmean(r['in_tolerance'] for r in block):.1%} отсчётов.",
              f"Самый длинный непрерывный отрезок в допусках {longest:.2f} с (разрыв при шаге >0,5 с)."]
    for key, label in (("h", "Высота"), ("v", "Скорость"), ("vz", "Вертикальная скорость"), ("roll", "Крен")):
        frac = fmean(key in r["outside"].split("|") for r in block)
        lines.append(f"{label} вне допуска в {frac:.1%} отсчётов.")
    return "\n".join(lines)


def flight(conn, goal):
    sc = conn.space_center
    vessel = sc.active_vessel
    if vessel is None or vessel.name.strip().lower() != "b2_experiment":
        raise RuntimeError("Выберите B2_experiment.")
    name = vessel.name
    motion = vessel.flight(vessel.orbit.body.reference_frame)
    frame = vessel.surface_reference_frame
    attitude = vessel.flight(frame)
    engines = vessel.parts.engines
    control, ap = vessel.control, vessel.auto_pilot

    def check_runway():
        if conn.krpc.paused or sc.physics_warp_factor or sc.rails_warp_factor:
            raise RuntimeError("Снимите паузу и включите обычную скорость 1×.")
        if sc.active_vessel != vessel or situation_name(vessel.situation) not in ("landed", "pre_launch"):
            raise RuntimeError("Поставьте B2_experiment на ВПП KSC.")
        if motion.speed > 1 or abs(attitude.pitch) > 12 or abs(attitude.roll) > 12:
            raise RuntimeError("Проверьте скорость и ориентацию на полосе.")
        if len(engines) != 2 or len(vessel.parts.wheels) < 3 or not all(e.has_fuel for e in engines):
            raise RuntimeError("Проверьте два двигателя, топливо и три стойки шасси.")
        if any(e.active for e in engines):
            raise RuntimeError("Загрузите самолёт с выключенными двигателями.")
        if motion.mean_altitude > goal-400:
            raise RuntimeError("Недостаточная разница между высотой старта и заданной высотой.")

    check_runway()
    streams = create_streams(conn, vessel, motion, attitude, control)
    ut = conn.add_stream(getattr, sc, "ut")
    situation = conn.add_stream(getattr, vessel, "situation")
    active = conn.add_stream(getattr, sc, "active_vessel")
    gear = conn.add_stream(getattr, control, "gear")
    for s in (ut, situation, active, gear):
        s()
    snapshot(streams)
    print(f"{VERSION}   {name}   курс {attitude.heading:.1f}°   высота ВПП {motion.mean_altitude:.1f} м")
    print(f"Цель {goal} м. Набор 110 м/с, горизонт 130 м/с. Окно записи {MEASURE_S:.0f} с.")
    print("Копия сохранения, ВПП KSC свободна, другие автопилоты выключены. Проверьте курс.")
    print("В конце запрашивается пауза. После паузы управление ручное. Ctrl+C прерывает опыт.")
    if input("Введите LAUNCH для разбега: ").strip().upper() != "LAUNCH":
        print("Отмена. Управление не изменено.")
        return
    check_runway()
    pilot = Pilot(goal, attitude.pitch, attitude.heading, motion.mean_altitude)
    file = Path(__file__).resolve().with_name(f"{VERSION}_{goal}m_{datetime.now():%Y%m%d_%H%M%S_%f}.csv")
    print("Телеметрия", file)
    rows = []
    engaged = False
    ready = False
    result = "Опыт прерван."
    with file.open("x", encoding="utf-8-sig", newline="") as stream:
        try:
            control.throttle = 0
            control.wheel_steering = 0
            control.brakes = control.gear = True
            control.sas = False
            for engine in engines:
                engine.active = True
            time.sleep(2.0)
            if not all(e.active and e.available_thrust > 0 for e in engines):
                raise RuntimeError("Проверьте подачу воздуха и оба двигателя.")
            if sc.active_vessel != vessel or motion.speed > 2:
                raise RuntimeError("Аппарат сменился или сдвинулся до старта.")
            ap.reference_frame = frame
            ap.auto_tune = True
            # Настройки разбега такой же модели из b2_full_autopilot.py.
            ap.time_to_peak = (5.0, 5.0, 5.0)
            ap.deceleration_time = (8.0, 8.0, 8.0)
            ap.stopping_time = (1.0, 1.0, 1.0)
            ap.roll_threshold = 15.0
            ap.attenuation_angle = (1.0, 1.0, 1.0)
            ap.target_pitch_and_heading(pilot.pitch, pilot.heading)
            ap.target_roll = 0
            ap.engage()
            engaged = True
            path = 0.0
            previous = prev_vh = prev_mass = None
            previous_phase = None
            next_print = 0.0
            gear_up = False
            pitch_sent = pilot.pitch
            gas_sent = pilot.gas
            start = next_ut = ut()
            control.throttle = pilot.gas
            ready = True
            control.brakes = False
            while True:
                now = ut()
                if previous is not None and now < previous:
                    raise RuntimeError("Сброс игрового времени, проверьте сохранение.")
                if now < next_ut - 1e-5:
                    time.sleep(0.005)
                    continue
                if active() != vessel:
                    raise RuntimeError("Смена активного аппарата.")
                dt = now-previous if previous is not None else 0
                t = now-start
                next_ut = max(next_ut+PERIOD, now+0.5*PERIOD)
                data = snapshot(streams)
                status = situation()
                flying = situation_name(status) == "flying"
                was_ground = pilot.liftoff is None
                pilot.update(t, dt, data, flying)
                if was_ground and flying:
                    control.wheel_steering = 0
                    print(f"Отрыв на {data['speed_surface_m_s']:.1f} м/с.")
                if not pilot.problem and not pilot.finished:
                    if pilot.gear_up and not gear_up:
                        control.gear = False
                        gear_up = True
                    if pilot.liftoff is None:
                        control.wheel_steering = pilot.steer
                    if abs(pilot.pitch-pitch_sent) >= 0.003:
                        ap.target_pitch = pitch_sent = pilot.pitch
                    if abs(pilot.gas-gas_sent) >= 0.0005:
                        control.throttle = gas_sent = pilot.gas
                mass, vh = data["mass_kg"], data["horizontal_speed_m_s"]
                flow = ""
                if previous is not None:
                    path += (prev_vh+vh)*dt/2
                    flow = (prev_mass-mass)/dt
                previous, prev_vh, prev_mass = now, vh, mass
                metrics = pilot.metrics(t, data)
                metrics.update(target_pitch_deg=pitch_sent, commanded_throttle_0_1=gas_sent)
                row = dict(timestamp_local_iso=datetime.now().astimezone().isoformat(timespec="milliseconds"),
                           elapsed_s=round(t, 6), ut_s=now, dt_s=round(dt, 6), vessel_name=name,
                           situation=str(status), phase=pilot.phase, **data, fuel_flow_kg_s_est=flow,
                           path_m=path, gear_down=gear(), **metrics, script_version=VERSION)
                if not rows:
                    writer = csv.DictWriter(stream, fieldnames=list(row))
                    writer.writeheader()
                writer.writerow(row)
                stream.flush()
                rows.append(row)
                if t >= next_print or pilot.phase != previous_phase:
                    label = {"ground_roll":"Разбег", "climb":"Набор", "level_off":"Выравнивание",
                             "settle":"Установление режима", "cruise":"Измерение"}[pilot.phase]
                    extra = ""
                    if pilot.measure is not None:
                        extra = f"   до конца {max(0, MEASURE_S-t+pilot.measure):.0f} с"
                    print(f"{label}   t={t:.1f}   h={data['mean_altitude_m']:.1f}   "
                          f"V={data['speed_surface_m_s']:.1f}   Vв={data['vertical_speed_m_s']:+.1f}   "
                          f"газ {gas_sent:.0%}{extra}")
                    next_print, previous_phase = t+0.99, pilot.phase
                if pilot.problem:
                    result = "Досрочная остановка. " + pilot.problem
                    break
                if pilot.finished:
                    result = "Окно измерения записано полностью. Качество режима оценено ниже."
                    break
        except KeyboardInterrupt:
            result = "Остановлено пользователем."
        except Exception as exc:
            result = f"Сбой {type(exc).__name__} — {exc}"
            raise
        finally:
            if engaged:
                try:
                    ap.disengage()
                except Exception as exc:
                    print("Проверьте отключение автопилота!", exc)
            # При потере связи остановить игру через kRPC может не получиться.
            try:
                if sc.active_vessel == vessel:
                    status = situation_name(vessel.situation)
                    if status in ("landed", "pre_launch"):
                        control.throttle = 0
                        control.wheel_steering = 0
                        control.brakes = True
                    elif ready:
                        conn.krpc.paused = True
                        print("Отправлена команда паузы KSP. Перед продолжением проверьте газ, SAS и шасси.")
            except Exception as exc:
                print("Проверьте KSP и возьмите управление!", exc)
            report = summary(rows, goal, result)
            print("\n"+report)
            file.with_suffix(".txt").write_text(report+"\n", encoding="utf-8-sig")
            print("Файлы рядом со скриптом", file.name, file.with_suffix(".txt").name)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--altitude", type=int, choices=(1000, 3000), default=ALTITUDE)
    args = parser.parse_args()
    import krpc
    with krpc.connect(name=VERSION, address="127.0.0.1", rpc_port=50000, stream_port=50001) as conn:
        flight(conn, args.altitude)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("Остановлено пользователем.")
    except ImportError as exc:
        print(exc, 'Установите библиотеку в окружении проекта: py -m pip install "krpc==0.5.4"')
    except Exception as exc:
        print(f"Ошибка {type(exc).__name__} — {exc}")
