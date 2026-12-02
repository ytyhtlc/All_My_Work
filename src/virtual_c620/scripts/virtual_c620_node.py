#!/usr/bin/env python3
"""Four virtual C620/M3508 drives on a SocketCAN interface (SIMULATION ONLY).

Consumes 0x200/0x1FF command frames from the bus, runs the motor model and sends
0x201.. feedback frames back on the bus. It never talks to chassis_can_hw_node in any
other way. Fault injection is served on /bench/fault.
"""
import errno
import random
import socket
import threading
import time

import rospy
from c620_bench_msgs.msg import VirtualBenchStatus, VirtualMotor
from c620_bench_msgs.srv import InjectFault, InjectFaultResponse

from virtual_c620 import codec
from virtual_c620.motor_model import ModelParams, MotorModel

PER_MOTOR_FAULTS = ("motor_offline", "command_ignore", "bad_frame", "overcurrent", "overtemp", "reverse_feedback",
                    "stall")
# per-motor faults carrying InjectFault.value: load_torque (N*m opposing motion), rpm_noise (+-rpm uniform)
PER_MOTOR_VALUE_FAULTS = ("load_torque", "rpm_noise")
GLOBAL_FAULTS = ("all_feedback_lost", "random_dropout", "timing_jitter")


class VirtualC620Bench:
    def __init__(self):
        self.iface = rospy.get_param("~can_interface", "vcan0")
        if not self.iface.startswith("vcan") and not rospy.get_param("~allow_non_vcan", False):
            raise RuntimeError("virtual_c620 refuses to run on non-virtual interface %s "
                               "(set ~allow_non_vcan only if you know no real drive is attached)" % self.iface)
        self.rate = float(rospy.get_param("~feedback_rate_hz", 200.0))
        self.substeps = int(rospy.get_param("~physics_substeps", 5))
        self.command_id = int(rospy.get_param("~command_id", 0x200))
        self.command_id_ext = int(rospy.get_param("~command_id_ext", 0x1FF))
        self.feedback_id_base = int(rospy.get_param("~feedback_id_base", 0x200))
        self.status_rate = float(rospy.get_param("~status_publish_rate_hz", 20.0))
        self.injection_enabled = bool(rospy.get_param("~injection_enabled", True))
        self.seed = int(rospy.get_param("~random_seed", 20261117))
        self.rng = random.Random(self.seed)

        params = ModelParams()
        for key, value in rospy.get_param("~model", {}).items():
            if not hasattr(params, key):
                raise RuntimeError("unknown model parameter: %s" % key)
            setattr(params, key, float(value))
        self.params = params

        ids = rospy.get_param("~motor_ids", [1, 2, 3, 4])
        signs = rospy.get_param("~mount_signs", [1, -1, 1, -1])
        if len(ids) != len(signs):
            raise RuntimeError("motor_ids and mount_signs must have the same length")
        self.motors = {int(i): MotorModel(int(i), float(s), params) for i, s in zip(ids, signs)}

        self.lock = threading.Lock()
        self.per_motor = {m: set() for m in self.motors}
        self.per_motor_values = {m: {} for m in self.motors}
        self.all_feedback_lost = False
        self.dropout_p = 0.0
        self.jitter_s = 0.0
        self.next_feedback = 0.0
        self.rx_commands = 0
        self.tx_feedback = 0
        self.tx_errors = 0
        self.sock = None
        self.next_reopen = 0.0

        self.status_pub = rospy.Publisher("/virtual_c620/status", VirtualBenchStatus, queue_size=2)
        rospy.Service("/bench/fault", InjectFault, self.on_fault)
        rospy.logwarn("virtual_c620: SIMULATION ONLY - %d virtual drives on %s, feedback %.0f Hz, seed %d",
                      len(self.motors), self.iface, self.rate, self.seed)

    # ---------------------------------------------------------------- CAN
    def ensure_socket(self, now):
        if self.sock is not None or now < self.next_reopen:
            return self.sock is not None
        self.next_reopen = now + 0.5
        try:
            sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
            sock.bind((self.iface,))
            sock.setblocking(False)
            self.sock = sock
            rospy.loginfo("virtual_c620: bound to %s", self.iface)
        except OSError as e:
            rospy.logwarn_throttle(5.0, "virtual_c620: cannot open %s: %s" % (self.iface, e))
        return self.sock is not None

    def drop_socket(self, err):
        rospy.logwarn_throttle(2.0, "virtual_c620: CAN error on %s: %s" % (self.iface, err))
        if err.errno in (errno.ENODEV, errno.ENXIO, errno.EBADF):
            try:
                self.sock.close()
            finally:
                self.sock = None

    def drain_commands(self, now):
        while self.sock is not None:
            try:
                raw = self.sock.recv(codec.CAN_FRAME.size)
            except BlockingIOError:
                return
            except OSError as e:
                if e.errno == errno.ENETDOWN:
                    return
                self.drop_socket(e)
                return
            can_id, dlc, payload, plain = codec.unpack_can(raw)
            if not plain or can_id not in (self.command_id, self.command_id_ext):
                continue
            slots = codec.decode_command(payload)
            if slots is None:
                continue
            self.rx_commands += 1
            first = 1 if can_id == self.command_id else 5
            for idx, value in enumerate(slots):
                motor = self.motors.get(first + idx)
                if motor is not None:
                    motor.on_command(value, now)

    def send_batch(self, frames):
        for can_id, payload in frames:
            if self.sock is None:
                return
            try:
                self.sock.send(codec.pack_can(can_id, payload))
                self.tx_feedback += 1
            except BlockingIOError:
                self.tx_errors += 1
            except OSError as e:
                self.tx_errors += 1
                if e.errno == errno.ENOBUFS:
                    continue
                if e.errno != errno.ENETDOWN:
                    self.drop_socket(e)
                return

    # ---------------------------------------------------------------- loop
    def build_feedback(self):
        frames = []
        with self.lock:
            if self.all_feedback_lost:
                return frames
            for motor_id, motor in self.motors.items():
                faults = self.per_motor[motor_id]
                if "motor_offline" in faults:
                    continue
                if self.dropout_p > 0.0 and self.rng.random() < self.dropout_p:
                    continue
                angle, rpm, current_raw, temp = motor.reported()
                noise = self.per_motor_values[motor_id].get("rpm_noise", 0.0)
                if noise > 0.0:
                    rpm += self.rng.uniform(-noise, noise)
                if "reverse_feedback" in faults:
                    rpm = -rpm
                    angle = (codec.ENCODER_COUNTS - angle) % codec.ENCODER_COUNTS
                payload = codec.encode_feedback(angle, rpm, current_raw, temp)
                if "bad_frame" in faults:
                    payload = payload[:6]
                frames.append((self.feedback_id_base + motor_id, payload))
        return frames

    def run(self):
        period = 1.0 / self.rate
        dt = period / self.substeps
        next_tick = time.monotonic()
        next_status = next_tick
        while not rospy.is_shutdown():
            next_tick += period
            delay = next_tick - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            elif delay < -period:
                next_tick = time.monotonic()
            now = time.monotonic()
            if not self.ensure_socket(now):
                continue
            self.drain_commands(now)
            for i in range(self.substeps):
                for motor in self.motors.values():
                    motor.step(dt, now + i * dt)

            # timing_jitter stalls the whole feedback stream: the gap to the next transmission is one
            # period plus U(0, jitter); frames that would have been sent during the stall are skipped.
            if now >= self.next_feedback:
                self.send_batch(self.build_feedback())
                with self.lock:
                    jitter = self.jitter_s
                self.next_feedback = now + period * 0.5 + (self.rng.uniform(0.0, jitter) if jitter > 0 else 0.0)

            if now >= next_status:
                next_status = now + 1.0 / self.status_rate
                self.publish_status(now)

    # ---------------------------------------------------------------- ROS
    def global_faults(self):
        out = []
        if self.all_feedback_lost:
            out.append("all_feedback_lost")
        if self.dropout_p > 0:
            out.append("random_dropout(%.2f)" % self.dropout_p)
        if self.jitter_s > 0:
            out.append("timing_jitter(%.0fms)" % (self.jitter_s * 1e3))
        return out

    def active_faults(self):
        out = self.global_faults()
        for motor_id in sorted(self.per_motor):
            out.extend("%s(%d)" % (f, motor_id) for f in sorted(self.per_motor[motor_id]))
            out.extend("%s=%g(%d)" % (f, v, motor_id) for f, v in sorted(self.per_motor_values[motor_id].items()))
        return out

    def motor_fault_labels(self, motor_id):
        return sorted(self.per_motor[motor_id]) + [
            "%s=%g" % kv for kv in sorted(self.per_motor_values[motor_id].items())]

    def on_fault(self, req):
        fault = req.fault.strip().lower()
        if not self.injection_enabled or rospy.get_param("/bench/mode", "simulation") != "simulation":
            return InjectFaultResponse(False, "fault injection disabled (not in SIMULATION mode)", [])
        with self.lock:
            if fault in ("none", ""):
                if req.enable:
                    return InjectFaultResponse(False, "use enable=false with fault 'none' to clear all faults",
                                               self.active_faults())
                for faults in self.per_motor.values():
                    faults.clear()
                for values in self.per_motor_values.values():
                    values.clear()
                self.all_feedback_lost = False
                self.dropout_p = 0.0
                self.jitter_s = 0.0
                self.apply_flags()
                msg = "all simulated faults cleared"
            elif fault in PER_MOTOR_FAULTS:
                if req.motor_id not in self.per_motor:
                    return InjectFaultResponse(False, "unknown motor_id %d" % req.motor_id, self.active_faults())
                (self.per_motor[req.motor_id].add if req.enable else self.per_motor[req.motor_id].discard)(fault)
                self.apply_flags()
                msg = "%s %s(%d)" % ("injected" if req.enable else "cleared", fault, req.motor_id)
            elif fault in PER_MOTOR_VALUE_FAULTS:
                if req.motor_id not in self.per_motor:
                    return InjectFaultResponse(False, "unknown motor_id %d" % req.motor_id, self.active_faults())
                limit = 20.0 if fault == "load_torque" else 2000.0
                if req.enable and not 0.0 < req.value <= limit:
                    return InjectFaultResponse(False, "%s needs 0 < value <= %g (%s)" % (
                        fault, limit, "N*m" if fault == "load_torque" else "rpm"), self.active_faults())
                if req.enable:
                    self.per_motor_values[req.motor_id][fault] = float(req.value)
                else:
                    self.per_motor_values[req.motor_id].pop(fault, None)
                self.apply_flags()
                msg = "%s %s=%g(%d)" % ("injected" if req.enable else "cleared", fault, req.value, req.motor_id)
            elif fault == "all_feedback_lost":
                self.all_feedback_lost = req.enable
                msg = "%s all_feedback_lost" % ("injected" if req.enable else "cleared")
            elif fault == "random_dropout":
                if req.enable and not 0.0 < req.value <= 1.0:
                    return InjectFaultResponse(False, "random_dropout needs 0 < value <= 1", self.active_faults())
                self.dropout_p = req.value if req.enable else 0.0
                msg = "random_dropout p=%.2f" % self.dropout_p
            elif fault == "timing_jitter":
                if req.enable and req.value <= 0.0:
                    return InjectFaultResponse(False, "timing_jitter needs value > 0 (ms)", self.active_faults())
                self.jitter_s = req.value * 1e-3 if req.enable else 0.0
                msg = "timing_jitter max %.0f ms" % (self.jitter_s * 1e3)
            else:
                return InjectFaultResponse(False, "unknown fault '%s'; known: %s" % (
                    fault, ", ".join(("none",) + PER_MOTOR_FAULTS + PER_MOTOR_VALUE_FAULTS + GLOBAL_FAULTS)),
                    self.active_faults())
            active = self.active_faults()
        rospy.logwarn("virtual_c620: [SIMULATED FAULT] %s -> active %s", msg, active)
        return InjectFaultResponse(True, msg, active)

    def apply_flags(self):
        for motor_id, motor in self.motors.items():
            faults = self.per_motor[motor_id]
            motor.overcurrent = "overcurrent" in faults
            motor.overtemp = "overtemp" in faults
            motor.command_ignore = "command_ignore" in faults
            motor.stalled = "stall" in faults
            motor.load_torque = self.per_motor_values[motor_id].get("load_torque", 0.0)

    def publish_status(self, now):
        msg = VirtualBenchStatus()
        msg.header.stamp = rospy.Time.now()
        msg.can_interface = self.iface
        msg.injection_enabled = self.injection_enabled
        msg.random_seed = self.seed
        msg.rx_command_frames = self.rx_commands
        msg.tx_feedback_frames = self.tx_feedback
        with self.lock:
            msg.global_faults = self.global_faults()
            for motor_id, motor in self.motors.items():
                s = motor.s
                angle, rpm, _, temp = motor.reported()
                vm = VirtualMotor()
                vm.motor_id = motor_id
                vm.feedback_enabled = not (self.all_feedback_lost or "motor_offline" in self.per_motor[motor_id])
                vm.command_raw_rx = s.command_raw
                vm.command_age_ms = (now - s.last_command_time) * 1e3 if s.last_command_time >= 0 else -1.0
                vm.current_a = s.current_a
                vm.rotor_rpm = rpm
                vm.output_rad_s = s.output_rad_s
                vm.wheel_forward_rad_s = s.output_rad_s * s.mount_sign
                vm.temperature = temp
                vm.angle_raw = angle
                vm.faults = self.motor_fault_labels(motor_id)
                msg.motors.append(vm)
        self.status_pub.publish(msg)


def main():
    rospy.init_node("virtual_c620")
    try:
        bench = VirtualC620Bench()
    except RuntimeError as e:
        rospy.logfatal("virtual_c620: %s", e)
        raise SystemExit(1)
    bench.run()


if __name__ == "__main__":
    main()
