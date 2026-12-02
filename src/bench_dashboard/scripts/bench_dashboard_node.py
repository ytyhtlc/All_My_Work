#!/usr/bin/env python3
"""Browser dashboard for the C620 bench and rm_hw: read-only ROS/CAN observer.

The CAN monitor opens a passive raw socket and never transmits. E-stop, reset and simulated
fault injection are forwarded as ROS service calls to nodes that own those decisions.
Serves http://127.0.0.1:<port>/ (localhost only) with Server-Sent Events at ~15 Hz.
"""
import collections
import errno
import glob
import json
import math
import os
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rosgraph
import rospkg
import rospy
from c620_bench_msgs.msg import (BenchEvent, BenchMetrics, BenchStatus, MotorStateArray, RecorderStatus,
                                 VirtualBenchStatus)
from c620_bench_msgs.srv import DumpIncident, InjectFault, SetSafetyProfile
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from std_srvs.srv import Trigger

try:
    from rm_msgs.msg import ActuatorState
except ImportError:
    # The legacy chassis_can_hw dashboard still works without rm_control on PYTHONPATH.
    ActuatorState = None

WHEELS = (("fl", "left_front_wheel_joint"), ("fr", "right_front_wheel_joint"),
          ("bl", "left_back_wheel_joint"), ("br", "right_back_wheel_joint"))
CONTROLLER_NS = "/controller/hero_chassis_controller"
ACTUATOR_TO_JOINT = {
    "left_front_wheel_motor": "left_front_wheel_joint",
    "right_front_wheel_motor": "right_front_wheel_joint",
    "left_back_wheel_motor": "left_back_wheel_joint",
    "right_back_wheel_motor": "right_back_wheel_joint",
}
JOINT_TO_ACTUATOR = {joint: actuator for actuator, joint in ACTUATOR_TO_JOINT.items()}
CAN_FRAME = struct.Struct("=IB3x8s")
CAN_COMMAND = struct.Struct(">hhhh")
CAN_FEEDBACK = struct.Struct(">Hhh")


def finite_float(value, default=None):
    try:
        value = float(value)
    except (TypeError, ValueError):
        return default
    return value if math.isfinite(value) else default


def msg_to_dict(msg):
    out = {}
    for slot, kind in zip(msg.__slots__, msg._slot_types):
        value = getattr(msg, slot)
        if slot == "header":
            continue
        if hasattr(value, "__slots__"):
            out[slot] = msg_to_dict(value)
        elif isinstance(value, (list, tuple)) and value and hasattr(value[0], "__slots__"):
            out[slot] = [msg_to_dict(v) for v in value]
        elif isinstance(value, (list, tuple)):
            out[slot] = list(value)
        elif isinstance(value, bytes):
            out[slot] = list(value)
        elif isinstance(value, float) and not math.isfinite(value):
            out[slot] = None  # JSON has no NaN; the browser must see "no value", not a parse error
        else:
            out[slot] = value
    return out


INCIDENT_DOWNLOADS = ("summary.md", "timeline.csv", "can.log", "incident.json", "plot.png", "params.yaml",
                      "raw_ros.jsonl", "bench_events.jsonl", "dashboard_events.jsonl", "checksums.sha256",
                      "incident.bag")
SCENARIO_GROUPS = ("smoke", "safety", "robustness", "dashboard", "soak", "real-preflight")


class Artifacts:
    """Read-only access to artifacts written by other processes (incidents, doctor, acceptance runs)."""

    def __init__(self, ws):
        self.ws = ws
        self.incident_cache = {}
        self.doctor_cache = (None, 0.0, None)
        self.lock = threading.Lock()

    def incidents(self, root, limit=40):
        if not root or not os.path.isdir(root):
            return []
        out = []
        for name in sorted(os.listdir(root), reverse=True):
            path = os.path.join(root, name)
            if name.startswith(".") or not os.path.isdir(path):
                continue
            meta = self.incident_cache.get(path)
            if meta is None:
                try:
                    with open(os.path.join(path, "incident.json")) as f:
                        m = json.load(f)
                except (OSError, ValueError):
                    continue  # still being written
                trig = m.get("triggers") or [{}]
                meta = {"id": name, "mode": m.get("mode"), "profile": m.get("safety_profile"),
                        "kinds": sorted({t.get("kind", "") for t in trig}), "detail": trig[0].get("detail", ""),
                        "source": trig[0].get("source", ""), "wall": trig[0].get("wall"),
                        "triggers": len(trig), "files": [f for f in INCIDENT_DOWNLOADS
                                                         if os.path.exists(os.path.join(path, f))],
                        "zero_ms": (m.get("bus_facts") or {}).get("first_all_zero_0x200_after_trigger_ms")}
                with self.lock:
                    self.incident_cache[path] = meta
            out.append(meta)
            if len(out) >= limit:
                break
        return out

    def doctor_latest(self):
        root = os.path.join(self.ws, "artifacts", "doctor")
        dirs = sorted(glob.glob(os.path.join(root, "*", "doctor.json")))
        if not dirs:
            return None
        path = dirs[-1]
        mtime = os.path.getmtime(path)
        cached_path, cached_mtime, doc = self.doctor_cache
        if cached_path != path or cached_mtime != mtime:
            try:
                with open(path) as f:
                    full = json.load(f)
            except (OSError, ValueError):
                return None
            doc = summarize_doctor(full)
            doc["artifact_dir"] = os.path.dirname(path)
            self.doctor_cache = (path, mtime, doc)
        return doc

    def acceptance_runs(self, limit=8):
        root = os.path.join(self.ws, "artifacts", "acceptance")
        latest_progress = None
        for d in sorted(glob.glob(os.path.join(root, "2*", "progress.json")), reverse=True)[:1]:
            try:
                with open(d) as f:
                    latest_progress = json.load(f)
                latest_progress["dir"] = os.path.basename(os.path.dirname(d))
            except (OSError, ValueError):
                pass
        index = []
        try:
            with open(os.path.join(root, "index.jsonl")) as f:
                for line in f:
                    try:
                        index.append(json.loads(line))
                    except ValueError:
                        pass
        except OSError:
            pass
        return latest_progress, index[-limit:][::-1]


def summarize_doctor(full):
    return {"verdict": full.get("verdict"), "counts": full.get("counts", {}),
            "iface": (full.get("options") or {}).get("iface"),
            "interface_class": full.get("interface_class"), "timestamps": full.get("timestamps", {}),
            "read_only": full.get("read_only_diagnosis"), "frames_sent": full.get("frames_sent_by_diagnosis"),
            "findings": [{k: f.get(k) for k in ("level", "check", "message", "action")}
                         for f in full.get("findings", [])],
            "online_sequence": full.get("online_sequence", [])}


class ScenarioRunner:
    """Starts acceptance_test.py on the virtual bench (SIMULATION only) and tracks the child."""

    def __init__(self, ws):
        self.ws = ws
        self.proc = None
        self.out = None
        self.lock = threading.Lock()

    def running(self):
        return self.proc is not None and self.proc.poll() is None

    def start(self, groups, soak_minutes):
        with self.lock:
            if self.running():
                return False, "a scenario run is already active (%s)" % self.out
            return False, "scenario runner is not available in the rm_hw bench workspace"

    def stop(self):
        with self.lock:
            if not self.running():
                return False, "no scenario run started by this dashboard instance"
            os.killpg(self.proc.pid, signal.SIGINT)
            return True, "SIGINT sent to %s" % self.out


class Recorder:
    """Starts rosbag + candump-compatible logger as child processes."""

    def __init__(self, record_dir, can_interface, workspace_root):
        self.record_dir = os.path.abspath(record_dir)
        self.can_interface = can_interface
        self.procs = []
        self.started = None
        self.files = []
        self.can_dump = os.path.join(workspace_root, "tools", "can_dump.py")

    def start(self):
        if self.procs:
            return "already recording"
        os.makedirs(self.record_dir, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        bag = os.path.join(self.record_dir, "dashboard_%s" % stamp)
        log = os.path.join(self.record_dir, "candump_%s.log" % stamp)
        topics = ["/cmd_vel", "/joint_states", "/bench/status", "/bench/motor_states",
                  "/virtual_c620/status", "/actuator_states"]
        topics += ["%s/%s/%s" % (CONTROLLER_NS, w, suffix)
                   for w, _ in WHEELS for suffix in ("des", "act")]
        self.procs = [
            subprocess.Popen(["rosbag", "record", "-O", bag + ".bag"] + topics,
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, preexec_fn=os.setsid),
        ]
        self.files = [bag + ".bag"]
        if os.path.isfile(self.can_dump):
            self.procs.append(
                subprocess.Popen(["python3", self.can_dump, self.can_interface, "-q", "-l", log],
                                 stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, preexec_fn=os.setsid))
            self.files.append(log)
        self.started = time.time()
        return "recording to %s" % ", ".join(self.files)

    def stop(self):
        if not self.procs:
            return "not recording"
        for p in self.procs:
            try:
                os.killpg(p.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
        for p in self.procs:
            try:
                p.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
        self.procs = []
        self.started = None
        return "saved %s" % ", ".join(self.files)

    def state(self):
        return {"active": bool(self.procs), "since": self.started, "files": self.files}


class CanMonitor:
    """Passive listener for raw 0x200/0x201.. feedback frames."""

    def __init__(self, interface):
        self.interface = interface
        self.lock = threading.Lock()
        self.sock = None
        self.error = None
        self.rx_times = collections.deque()
        self.command_times = collections.deque()
        self.rx_frames = 0
        self.command_frames = 0
        self.feedback_frames = 0
        self.bad_frames = 0
        self.unknown_id_frames = 0
        self.command = None
        self.feedback = {}
        self.last_frame = None
        self.last_rx_mono = None
        threading.Thread(target=self._run, daemon=True).start()

    def _open(self):
        if socket.if_nametoindex(self.interface) == 0:
            raise OSError(errno.ENODEV, "interface not found")
        sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        sock.bind((self.interface,))
        sock.settimeout(0.2)
        return sock

    def _run(self):
        while not rospy.is_shutdown():
            if self.sock is None:
                try:
                    self.sock = self._open()
                    with self.lock:
                        self.error = None
                except OSError as exc:
                    with self.lock:
                        self.error = str(exc)
                    time.sleep(1.0)
                    continue
            try:
                raw = self.sock.recv(CAN_FRAME.size)
            except socket.timeout:
                continue
            except OSError as exc:
                with self.lock:
                    self.error = str(exc)
                try:
                    self.sock.close()
                finally:
                    self.sock = None
                continue
            self._record(raw)

    def _record(self, raw):
        can_id, dlc, payload = CAN_FRAME.unpack(raw)
        can_id &= 0x1FFFFFFF
        data = payload[:dlc]
        now = time.monotonic()
        with self.lock:
            self.rx_times.append(now)
            self.rx_frames += 1
            self.last_rx_mono = now
            self.last_frame = "0x%03X [%d] %s" % (can_id, dlc, data.hex().upper())
            if can_id in (0x200, 0x1FF):
                if len(data) != 8:
                    self.bad_frames += 1
                else:
                    self.command_frames += 1
                    self.command_times.append(now)
                    self.command = {
                        "id": can_id,
                        "first_motor_id": 1 if can_id == 0x200 else 5,
                        "stamp": now,
                        "payload": data.hex().upper(),
                        "slots": list(CAN_COMMAND.unpack(data)),
                    }
            elif 0x201 <= can_id <= 0x208:
                if len(data) < 7:
                    self.bad_frames += 1
                else:
                    angle, rpm, current = CAN_FEEDBACK.unpack(data[:6])
                    self.feedback_frames += 1
                    self.feedback[can_id] = {
                        "id": can_id,
                        "stamp": now,
                        "payload": data.hex().upper(),
                        "angle_raw": angle,
                        "rotor_rpm": rpm,
                        "current_raw": current,
                        "temperature": data[6],
                    }
            else:
                self.unknown_id_frames += 1

    @staticmethod
    def _rate(times, now):
        while times and times[0] < now - 1.0:
            times.popleft()
        return float(len(times))

    def snapshot(self):
        now = time.monotonic()
        with self.lock:
            rx_rate = self._rate(self.rx_times, now)
            command_rate = self._rate(self.command_times, now)
            command = dict(self.command) if self.command else None
            if command:
                command["age_ms"] = (now - command["stamp"]) * 1e3
            feedback = {}
            for can_id, item in self.feedback.items():
                item = dict(item)
                item["age_ms"] = (now - item["stamp"]) * 1e3
                feedback[str(can_id)] = item
            return {
                "interface": self.interface,
                "available": self.sock is not None,
                "interface_up": socket.if_nametoindex(self.interface) != 0,
                "error": self.error,
                "rx_frames": self.rx_frames,
                "command_frames": self.command_frames,
                "feedback_frames": self.feedback_frames,
                "bad_frames": self.bad_frames,
                "unknown_id_frames": self.unknown_id_frames,
                "rx_rate_hz": rx_rate,
                "command_rate_hz": command_rate,
                "last_frame": self.last_frame,
                "last_age_ms": ((now - self.last_rx_mono) * 1e3
                                if self.last_rx_mono is not None else None),
                "command": command,
                "feedback": feedback,
            }


class DashboardState:
    def __init__(self, can_interface):
        self.lock = threading.Lock()
        self.latest = {}
        self.stamp = {}
        self.actuator_frames = collections.Counter()
        self.actuator_last_stamp = {}
        self.pid_cache = (0.0, {})
        self.targets = {w: None for w, _ in WHEELS}
        self.target_stamp = {w: 0.0 for w, _ in WHEELS}
        self.ros_ok = True
        self.can_interface = can_interface
        self.can = CanMonitor(can_interface)

        rospy.Subscriber("/bench/status", BenchStatus, self.store, "status", queue_size=2)
        rospy.Subscriber("/bench/motor_states", MotorStateArray, self.store, "motors", queue_size=2)
        if ActuatorState is not None:
            rospy.Subscriber("/actuator_states", ActuatorState, self.store_actuators, queue_size=2)
        rospy.Subscriber("/virtual_c620/status", VirtualBenchStatus, self.store, "virtual", queue_size=2)
        rospy.Subscriber("/joint_states", JointState, self.store, "joint_states", queue_size=2)
        rospy.Subscriber("/cmd_vel", Twist, self.store, "cmd_vel", queue_size=2)
        rospy.Subscriber("/bench/metrics", BenchMetrics, self.store, "metrics", queue_size=2)
        rospy.Subscriber("/bench/incident_recorder/status", RecorderStatus, self.store, "recorder", queue_size=2)
        rospy.Subscriber("/bench/events", BenchEvent, self.store_event, queue_size=20)
        self.bench_events = collections.deque(maxlen=30)
        for wheel, _ in WHEELS:
            rospy.Subscriber("%s/%s/des" % (CONTROLLER_NS, wheel), Float64, self.store_target, wheel, queue_size=2)
        threading.Thread(target=self.watch_master, daemon=True).start()

    def store(self, msg, key):
        with self.lock:
            self.latest[key] = msg
            self.stamp[key] = time.monotonic()

    def store_event(self, msg):
        with self.lock:
            self.bench_events.append(msg_to_dict(msg))

    def store_actuators(self, msg):
        with self.lock:
            self.latest["actuators"] = msg
            self.stamp["actuators"] = time.monotonic()
            for name, stamp in zip(msg.name, msg.stamp):
                if self.actuator_last_stamp.get(name) != stamp:
                    self.actuator_frames[name] += 1
                    self.actuator_last_stamp[name] = stamp

    def store_target(self, msg, wheel):
        with self.lock:
            self.targets[wheel] = msg.data
            self.target_stamp[wheel] = time.monotonic()

    def watch_master(self):
        master = rosgraph.Master("/bench_dashboard_watch")
        while not rospy.is_shutdown():
            try:
                master.getPid()
                self.ros_ok = True
            except Exception:  # noqa: BLE001 - any failure means "master unreachable"
                self.ros_ok = False
            time.sleep(1.0)

    def pid_params(self):
        now = time.monotonic()
        if now - self.pid_cache[0] < 1.0:
            return self.pid_cache[1]
        result = {}
        for wheel, _ in WHEELS:
            base = "%s/pid_%s" % (CONTROLLER_NS, wheel)
            result[wheel] = {
                "p": rospy.get_param(base + "/p", None),
                "i": rospy.get_param(base + "/i", None),
                "d": rospy.get_param(base + "/d", None),
                "i_clamp": rospy.get_param(base + "/i_clamp", None),
                "antiwindup": rospy.get_param(base + "/antiwindup", None),
            }
        self.pid_cache = (now, result)
        return result

    def rmhw_motors(self, msg, joint_states, can):
        effort2act = float(rospy.get_param(
            "/rm_hw/actuator_coefficient/rm_3508/effort2act", 52437.561519))
        max_out = float(rospy.get_param(
            "/rm_hw/actuator_coefficient/rm_3508/max_out", 16384.0))
        current_raw_per_amp = 16384.0 / 20.0
        now_ros = rospy.Time.now()
        command_slots = (can.get("command") or {}).get("slots") or []
        first_motor_id = int((can.get("command") or {}).get("first_motor_id", 1))
        motors = []
        for index, name in enumerate(msg.name):
            stamp = msg.stamp[index] if index < len(msg.stamp) else rospy.Time(0)
            age_ms = -1.0
            if stamp.to_sec() > 0.0 and now_ros.to_sec() > 0.0:
                age_ms = max(0.0, (now_ros - stamp).to_sec() * 1e3)
            joint = ACTUATOR_TO_JOINT.get(name, name)
            js = joint_states.get(joint, {})
            measured_effort = msg.effort[index] if index < len(msg.effort) else 0.0
            effort_cmd = msg.commanded_effort[index] if index < len(msg.commanded_effort) else 0.0
            effort_exec = msg.executed_effort[index] if index < len(msg.executed_effort) else 0.0
            current_raw = int(round(measured_effort * effort2act))
            motor_id = int(msg.id[index]) - 0x200 if index < len(msg.id) else 0
            raw_before_limit = int(round(effort_exec * effort2act))
            slot = motor_id - first_motor_id
            if 0 <= slot < len(command_slots):
                command_raw = int(command_slots[slot])
            else:
                command_raw = int(max(-max_out, min(max_out, raw_before_limit)))
            halted = bool(msg.halted[index]) if index < len(msg.halted) else False
            motors.append({
                "joint_name": joint,
                "motor_id": motor_id,
                "online": not halted and (age_ms < 0 or age_ms <= 500.0),
                "feedback_age_ms": age_ms,
                "feedback_frames": self.actuator_frames.get(name, 0),
                "angle_raw": int(msg.position_raw[index]) if index < len(msg.position_raw) else 0,
                "rotor_rpm": int(msg.velocity_raw[index]) if index < len(msg.velocity_raw) else 0,
                "current_raw": current_raw,
                "temperature": int(msg.temperature[index]) if index < len(msg.temperature) else 0,
                "position": finite_float(js.get("position"), None),
                "velocity": finite_float(js.get("velocity"), None),
                "current_a": current_raw / current_raw_per_amp,
                "effort_command": float(effort_cmd),
                "command_raw": command_raw,
                "command_saturated": abs(raw_before_limit) >= max_out,
                "policy_state": "",
                "reverse_ms": 0.0,
                "no_response_ms": 0.0,
                "stall_ms": 0.0,
                "actuator_name": name,
                "halted": halted,
                "commanded_effort_actuator": float(effort_cmd),
                "executed_effort_actuator": float(effort_exec),
            })
        return motors

    def synthetic_status(self, motors, can, cmd_age_ms, controller_active):
        halted = [m["actuator_name"] for m in motors if m["halted"]]
        if halted:
            state = "FAULT_LATCHED"
        elif controller_active:
            state = "ENABLED"
        elif motors:
            state = "READY"
        else:
            state = "BOOT"
        return {
            "mode": "SIMULATION" if can["interface"] == "vcan0" else "REAL",
            "can_interface": can["interface"],
            "state": state,
            "fault_flags": 0,
            "active_faults": halted,
            "warnings": [],
            "last_fault_reason": "",
            "now_mono": time.monotonic(),
            "fault_detect_mono": 0.0,
            "zero_cmd_sent_mono": 0.0,
            "reset_confirm_remaining_ms": 0.0,
            "interface_up": bool(can["interface_up"]),
            "controller_active": controller_active,
            "cmd_fresh": cmd_age_ms is not None and cmd_age_ms <= 300.0,
            "cmd_age_ms": cmd_age_ms if cmd_age_ms is not None else -1.0,
            "tx_frames": can["command_frames"],
            "tx_errors": 0,
            "rx_frames": can["feedback_frames"],
            "bad_frames": can["bad_frames"],
            "unknown_id_frames": can["unknown_id_frames"],
            "tx_rate_hz": can["command_rate_hz"],
            "rx_rate_hz": can["rx_rate_hz"],
            "last_tx_frame": (
                "0x%03X#%s" % (can["command"].get("id", 0x200), can["command"]["payload"])
                if can.get("command") else ""),
            "last_rx_frame": can.get("last_frame") or "",
            "loop_rate_hz": 100.0,
            "loop_jitter_max_ms": 0.0,
            "loop_overruns": 0,
            "safety_profile": "rm_hw",
            "policy_actions": "rm_hw safety + joint limits",
            "policy_inhibit": False,
            "policy_inhibit_reason": "",
            "last_cmd_rx_mono": 0.0,
        }

    def snapshot(self):
        now = time.monotonic()
        with self.lock:
            latest = dict(self.latest)
            stamps = dict(self.stamp)
            targets = dict(self.targets)
            target_age = {w: (now - t) * 1e3 if t else None for w, t in self.target_stamp.items()}

        def age(key):
            return (now - stamps[key]) * 1e3 if key in stamps else None

        snap = {"server_time": time.time(), "ros_master_ok": self.ros_ok, "ages_ms": {}}
        for key in ("status", "motors", "actuators", "virtual",
                    "joint_states", "cmd_vel", "metrics", "recorder"):
            snap["ages_ms"][key] = age(key)
        if "metrics" in latest:
            snap["metrics"] = msg_to_dict(latest["metrics"])
        if "recorder" in latest:
            snap["recorder"] = msg_to_dict(latest["recorder"])
        with self.lock:
            snap["bench_events"] = list(self.bench_events)[-12:]
        joint_states = {}
        if "joint_states" in latest:
            js = latest["joint_states"]
            joint_states = {n: {"position": p, "velocity": v, "effort": e}
                            for n, p, v, e in zip(js.name, js.position, js.velocity, js.effort)}
            snap["joint_states"] = joint_states
        can_snapshot = self.can.snapshot()
        snap["can"] = can_snapshot
        source = "chassis_can_hw"
        actuator_age = snap["ages_ms"]["actuators"]
        bench_age = snap["ages_ms"]["status"]
        if actuator_age is not None and (bench_age is None or bench_age > 500.0):
            source = "rm_hw"
        snap["source"] = source
        if source == "rm_hw" and "actuators" in latest:
            rm_motors = self.rmhw_motors(latest["actuators"], joint_states, can_snapshot)
            snap["motors"] = rm_motors
            snap["ages_ms"]["motors"] = actuator_age
            cmd_age = snap["ages_ms"]["cmd_vel"]
            target_fresh = any(v is not None and v < 500.0 for v in target_age.values())
            snap["status"] = self.synthetic_status(
                rm_motors, can_snapshot, cmd_age, target_fresh or snap["ages_ms"]["joint_states"] is not None)
            snap["ages_ms"]["status"] = actuator_age
            snap["pid"] = self.pid_params()
        elif "status" in latest:
            snap["status"] = msg_to_dict(latest["status"])
        if "motors" in latest:
            if source != "rm_hw":
                snap["motors"] = msg_to_dict(latest["motors"])["motors"]
        if "virtual" in latest:
            snap["virtual"] = msg_to_dict(latest["virtual"])
        if "cmd_vel" in latest:
            c = latest["cmd_vel"]
            snap["cmd_vel"] = {"x": c.linear.x, "y": c.linear.y, "w": c.angular.z}
        snap["targets"] = {joint: targets[w] for w, joint in WHEELS}
        snap["target_age_ms"] = {joint: target_age[w] for w, joint in WHEELS}
        return snap


def make_handler(state, recorder, web_dir, artifacts, runner, events_pub, ws):
    def call_trigger(name):
        rospy.wait_for_service(name, timeout=1.0)
        res = rospy.ServiceProxy(name, Trigger)()
        return {"success": res.success, "message": res.message}

    def ui_event(kind, success, detail):
        ev = BenchEvent()
        ev.mono, ev.wall = time.monotonic(), time.time()
        ev.source, ev.kind, ev.success, ev.detail = "dashboard", kind, bool(success), detail[:500]
        events_pub.publish(ev)

    def simulation_only():
        snap = state.snapshot()
        mode = (snap.get("status") or {}).get("mode")
        return mode == "SIMULATION" and rospy.get_param("/chassis_can_hw/mode", "") == "simulation"

    def incident_root():
        snap = state.snapshot()
        rec = snap.get("recorder") or {}
        return rec.get("output_root") or rospy.get_param("~incident_root", os.path.join(ws, "artifacts", "incidents"))

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, fmt, *args):
            rospy.logdebug("dashboard http: " + fmt, *args)

        def send_json(self, obj, code=200):
            body = json.dumps(obj).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def send_file(self, path, ctype, download_name=None):
            with open(path, "rb") as f:
                body = f.read()
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            if download_name:
                self.send_header("Content-Disposition", 'attachment; filename="%s"' % download_name)
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            url = urllib.parse.urlparse(self.path)
            path, query = url.path, urllib.parse.parse_qs(url.query)
            if path == "/api/state":
                snap = state.snapshot()
                snap["recording"] = recorder.state()
                return self.send_json(snap)
            if path == "/api/stream":
                return self.stream()
            if path == "/api/incidents":
                root = incident_root()
                return self.send_json({"root": root, "incidents": artifacts.incidents(root)})
            if path == "/api/incident/file":
                name = (query.get("name") or [""])[0]
                ident = (query.get("id") or [""])[0]
                root = incident_root()
                if name not in INCIDENT_DOWNLOADS or not ident or "/" in ident or ident.startswith("."):
                    return self.send_json({"error": "not allowed"}, 403)
                fpath = os.path.join(root, ident, name)
                if not os.path.isfile(fpath):
                    return self.send_json({"error": "not found"}, 404)
                inline = name.endswith((".md", ".json", ".png", ".csv", ".yaml", ".sha256"))
                ctype = "image/png" if name.endswith(".png") else (
                    "application/octet-stream" if name.endswith(".bag") else "text/plain; charset=utf-8")
                return self.send_file(fpath, ctype, None if inline else ident + "_" + name)
            if path == "/api/doctor/latest":
                return self.send_json({"doctor": artifacts.doctor_latest()})
            if path == "/api/scenarios":
                progress, index = artifacts.acceptance_runs()
                return self.send_json({"groups": SCENARIO_GROUPS, "allowed": simulation_only(),
                                       "running_here": runner.running(), "progress": progress, "index": index})
            files = {"/": "index.html", "/index.html": "index.html", "/app.js": "app.js", "/style.css": "style.css"}
            if path not in files:
                return self.send_json({"error": "not found"}, 404)
            name = files[path]
            ctype = {"html": "text/html", "js": "application/javascript", "css": "text/css"}[name.rsplit(".", 1)[1]]
            return self.send_file(os.path.join(web_dir, name), ctype + "; charset=utf-8")

        def stream(self):
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "keep-alive")
            self.end_headers()
            try:
                while not rospy.is_shutdown():
                    snap = state.snapshot()
                    snap["recording"] = recorder.state()
                    self.wfile.write(b"data: " + json.dumps(snap).encode() + b"\n\n")
                    self.wfile.flush()
                    time.sleep(1.0 / 15.0)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_POST(self):
            length = int(self.headers.get("Content-Length", "0") or 0)
            try:
                body = json.loads(self.rfile.read(length) or b"{}")
            except ValueError:
                return self.send_json({"success": False, "message": "bad JSON"}, 400)
            try:
                res, code = self.dispatch(body)
            except (rospy.ROSException, rospy.ServiceException) as e:
                res, code = {"success": False, "message": "service unavailable: %s" % e}, 503
            ui_event("ui_action", res.get("success"), "%s %s -> %s" % (self.path, json.dumps(body)[:200],
                                                                       res.get("message", "")))
            return self.send_json(res, code)

        def dispatch(self, body):
            if self.path == "/api/estop":
                return call_trigger("/bench/emergency_stop"), 200
            if self.path == "/api/reset":
                if body.get("confirm") is not True:
                    return {"success": False, "message": "reset needs confirm=true"}, 400
                return call_trigger("/bench/reset_fault"), 200
            if self.path == "/api/test_fault":
                return call_trigger("/bench/test_fault"), 200
            if self.path == "/api/fault":
                rospy.wait_for_service("/bench/fault", timeout=1.0)
                res = rospy.ServiceProxy("/bench/fault", InjectFault)(
                    str(body.get("fault", "")), int(body.get("motor_id", 0)),
                    float(body.get("value", 0.0)), bool(body.get("enable", True)))
                return {"success": res.success, "message": res.message, "active_faults": list(res.active_faults)}, 200
            if self.path == "/api/record":
                action = body.get("action")
                msg = recorder.start() if action == "start" else recorder.stop()
                return {"success": True, "message": msg, "recording": recorder.state()}, 200
            if self.path == "/api/profile":
                rospy.wait_for_service("/bench/set_safety_profile", timeout=1.0)
                res = rospy.ServiceProxy("/bench/set_safety_profile", SetSafetyProfile)(str(body.get("profile", "")))
                return {"success": res.success, "message": res.message, "active_profile": res.active_profile}, 200
            if self.path == "/api/incident/dump":
                rospy.wait_for_service("/bench/incident/dump", timeout=1.0)
                reason = str(body.get("reason") or "dashboard manual dump")[:200]
                res = rospy.ServiceProxy("/bench/incident/dump", DumpIncident)("dashboard", reason)
                return {"success": res.success, "message": res.message, "incident_id": res.incident_id,
                        "path": res.path}, 200
            if self.path == "/api/doctor/run":
                # fixed read-only invocation: no write flags can be passed from the browser
                iface = state.can_interface
                cmd = [sys.executable, os.path.join(ws, "src", "c620_bench_tools", "scripts", "can_doctor.py"),
                       iface, "--bench-running", "--listen", "1.0", "--json"]
                p = subprocess.run(cmd, capture_output=True, text=True, timeout=60)
                try:
                    doc = summarize_doctor(json.loads(p.stdout))
                except ValueError:
                    return {"success": False, "message": "doctor failed (exit %d): %s" % (
                        p.returncode, p.stderr[-300:])}, 500
                return {"success": True, "message": "doctor %s: %s" % (iface, doc["verdict"]), "doctor": doc}, 200
            if self.path == "/api/scenario/start":
                if not simulation_only():
                    return {"success": False, "message": "scenarios only run against the SIMULATION bench"}, 403
                groups = [g for g in body.get("groups", []) if g in SCENARIO_GROUPS]
                if not groups:
                    return {"success": False, "message": "choose at least one of %s" % ", ".join(SCENARIO_GROUPS)}, 400
                ok, msg = runner.start(groups, float(body.get("soak_minutes", 10.0)))
                return {"success": ok, "message": msg}, 200
            if self.path == "/api/scenario/stop":
                ok, msg = runner.stop()
                return {"success": ok, "message": msg}, 200
            return {"success": False, "message": "unknown endpoint"}, 404

    return Handler


def main():
    rospy.init_node("bench_dashboard")
    port = int(rospy.get_param("~port", 8620))
    host = rospy.get_param("~bind", "127.0.0.1")
    record_dir = rospy.get_param("~record_dir", "/tmp/c620_bench_recordings")
    buses = rospy.get_param("/rm_hw/bus", [])
    inferred_interface = buses[0] if isinstance(buses, list) and buses else "vcan0"
    can_interface = rospy.get_param("~can_interface", inferred_interface)
    web_dir = os.path.join(rospkg.RosPack().get_path("bench_dashboard"), "web")
    default_ws = os.path.abspath(os.path.join(rospkg.RosPack().get_path("bench_dashboard"), "..", ".."))
    ws = os.path.abspath(rospy.get_param("~workspace_root", default_ws))

    state = DashboardState(can_interface)
    recorder = Recorder(record_dir, can_interface, ws)
    events_pub = rospy.Publisher("/bench/dashboard_events", BenchEvent, queue_size=20)
    handler = make_handler(state, recorder, web_dir, Artifacts(ws), ScenarioRunner(ws), events_pub, ws)
    server = ThreadingHTTPServer((host, port), handler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    rospy.loginfo("bench_dashboard: http://%s:%d/", host, port)
    rospy.spin()
    recorder.stop()
    server.shutdown()


if __name__ == "__main__":
    main()
