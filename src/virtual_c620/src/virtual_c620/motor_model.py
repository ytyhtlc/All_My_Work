"""Simplified M3508 + C620 model: explainable cause and effect, not physical fidelity.

    command_raw -> current setpoint (A) -> first-order current loop -> torque = Kt * I
    -> J dw/dt = torque - b*w - coulomb (with static deadband) -> output speed -> rotor rpm
    -> integrated rotor angle (encoder counts)

Each wheel is independent: J is an equivalent inertia (wheel + share of chassis mass), so
there is no chassis coupling, slip or ground contact. Every number comes from ModelParams.
"""
import math
from dataclasses import dataclass

ENCODER_COUNTS = 8192


@dataclass
class ModelParams:
    gear_ratio: float = 3591.0 / 187.0       # M3508 reduction
    torque_constant: float = 0.3             # N*m per A at the output shaft
    current_raw_per_amp: float = 16384.0 / 20.0
    max_current_a: float = 20.0
    current_tau_s: float = 0.001
    inertia: float = 0.03                    # kg*m^2 at the output shaft
    viscous_damping: float = 0.02            # N*m per rad/s
    coulomb_friction: float = 0.05           # N*m, also the static breakaway torque
    max_rotor_rpm: float = 9000.0
    max_output_accel: float = 200.0          # rad/s^2
    ambient_c: float = 30.0
    heat_coeff: float = 0.005                # degC per (A^2 * s)
    thermal_tau_s: float = 300.0
    command_watchdog_s: float = 0.1          # zero current when 0x200 stops (assumed C620 behaviour)
    fault_overcurrent_a: float = 18.0
    fault_overtemp_c: float = 100.0
    fault_heat_rate: float = 25.0            # degC/s while overtemp is injected
    fault_cool_rate: float = 10.0            # degC/s back to the thermal model after clearing


@dataclass
class MotorState:
    motor_id: int
    mount_sign: float = 1.0
    command_raw: int = 0
    last_command_time: float = -1.0
    current_a: float = 0.0
    output_rad_s: float = 0.0
    rotor_angle_counts: float = 0.0
    temperature: float = 30.0
    fault_temp_offset: float = 0.0

    def rotor_rpm(self, gear_ratio):
        return self.output_rad_s * gear_ratio * 60.0 / (2.0 * math.pi)


class MotorModel:
    def __init__(self, motor_id, mount_sign, params):
        self.p = params
        self.s = MotorState(motor_id=motor_id, mount_sign=1.0 if mount_sign >= 0 else -1.0,
                            temperature=params.ambient_c)
        self.overcurrent = False
        self.overtemp = False
        self.command_ignore = False
        self.stalled = False        # rotor mechanically blocked: current flows, the shaft does not turn
        self.load_torque = 0.0      # extra N*m opposing motion (and static breakaway), e.g. a heavy load

    def on_command(self, raw, now):
        self.s.command_raw = int(raw)
        self.s.last_command_time = now

    def step(self, dt, now):
        p, s = self.p, self.s
        raw = s.command_raw
        if s.last_command_time < 0 or now - s.last_command_time > p.command_watchdog_s or self.command_ignore:
            raw = 0
        setpoint = max(-p.max_current_a, min(p.max_current_a, raw / p.current_raw_per_amp))
        alpha = 1.0 - math.exp(-dt / p.current_tau_s) if p.current_tau_s > 0 else 1.0
        s.current_a += (setpoint - s.current_a) * alpha

        drive = p.torque_constant * s.current_a
        w = s.output_rad_s
        friction = p.coulomb_friction + max(0.0, self.load_torque)
        if self.stalled:
            w = 0.0
        elif abs(w) < 1e-3 and abs(drive) <= friction:
            w = 0.0
        else:
            direction = math.copysign(1.0, w) if abs(w) >= 1e-3 else math.copysign(1.0, drive)
            torque = drive - p.viscous_damping * w - friction * direction
            accel = max(-p.max_output_accel, min(p.max_output_accel, torque / p.inertia))
            w_new = w + accel * dt
            if w != 0.0 and (w_new * w < 0.0) and abs(drive) <= friction:
                w_new = 0.0  # friction stops the wheel, it does not reverse it
            w = w_new
        w_max = p.max_rotor_rpm / p.gear_ratio * 2.0 * math.pi / 60.0
        s.output_rad_s = max(-w_max, min(w_max, w))
        s.rotor_angle_counts = (s.rotor_angle_counts +
                                s.output_rad_s * p.gear_ratio / (2.0 * math.pi) * ENCODER_COUNTS * dt) % ENCODER_COUNTS

        s.temperature += (p.heat_coeff * s.current_a ** 2 - (s.temperature - p.ambient_c) / p.thermal_tau_s) * dt
        target = p.fault_overtemp_c - s.temperature if self.overtemp else 0.0
        rate = p.fault_heat_rate if self.overtemp else p.fault_cool_rate
        delta = target - s.fault_temp_offset
        s.fault_temp_offset += max(-rate * dt, min(rate * dt, delta))

    def reported(self):
        """(angle_raw, rotor_rpm, current_raw, temperature) as the C620 would put on the bus."""
        p, s = self.p, self.s
        rpm = s.rotor_rpm(p.gear_ratio)
        current = s.current_a
        if self.overcurrent:
            current = math.copysign(p.fault_overcurrent_a, current if current != 0 else 1.0)
        return (int(s.rotor_angle_counts) % ENCODER_COUNTS, rpm, current * p.current_raw_per_amp,
                s.temperature + s.fault_temp_offset)
