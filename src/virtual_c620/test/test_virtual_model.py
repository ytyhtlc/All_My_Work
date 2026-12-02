import math
import unittest

from virtual_c620 import codec
from virtual_c620.motor_model import ModelParams, MotorModel


class CodecTest(unittest.TestCase):
    def test_command_bytes_match_cpp_side(self):
        # Same vector as c620_can_hw test_protocol.cpp: 200#03E8FC18000007D0
        self.assertEqual(codec.encode_command((1000, -1000, 0, 2000)).hex().upper(), "03E8FC18000007D0")
        self.assertEqual(codec.decode_command(bytes.fromhex("8000FFFF00017FFF")), (-32768, -1, 1, 32767))

    def test_feedback_layout(self):
        payload = codec.encode_feedback(8191, 3000, -200, 45)
        self.assertEqual(payload.hex().upper(), "1FFF0BB8FF382D00")
        self.assertEqual(codec.decode_feedback(payload), (8191, 3000, -200, 45))

    def test_wrong_length_rejected(self):
        self.assertIsNone(codec.decode_command(b"\0" * 6))
        self.assertIsNone(codec.decode_feedback(b"\0" * 7))

    def test_saturation(self):
        self.assertEqual(codec.encode_feedback(0, 1e9, -1e9, 300)[2:7].hex().upper(), "7FFF8000FF")


class ModelTest(unittest.TestCase):
    def setUp(self):
        self.p = ModelParams()
        self.m = MotorModel(1, 1.0, self.p)

    def run_for(self, seconds, raw, dt=0.001):
        t = 0.0
        while t < seconds:
            self.m.on_command(raw, t)
            self.m.step(dt, t)
            t += dt

    def test_positive_current_spins_forward_and_saturates_at_max_speed(self):
        self.run_for(5.0, 10000)
        w_max = self.p.max_rotor_rpm / self.p.gear_ratio * 2 * math.pi / 60
        self.assertAlmostEqual(self.m.s.output_rad_s, w_max, places=3)
        self.assertGreater(self.m.reported()[1], 0)

    def test_small_current_inside_static_friction_does_not_move(self):
        raw = int(0.9 * self.p.coulomb_friction / self.p.torque_constant * self.p.current_raw_per_amp)
        self.run_for(1.0, raw)
        self.assertEqual(self.m.s.output_rad_s, 0.0)

    def test_watchdog_zeroes_current_when_commands_stop(self):
        self.m.on_command(5000, 0.0)
        self.m.step(0.001, 0.05)
        self.assertGreater(self.m.s.current_a, 1.0)
        for i in range(20):
            self.m.step(0.001, 0.2 + i * 0.001)
        self.assertLess(abs(self.m.s.current_a), 0.01)

    def test_overcurrent_flag_only_changes_report(self):
        self.m.overcurrent = True
        self.run_for(0.1, 100)
        self.assertAlmostEqual(self.m.reported()[2], 18.0 * self.p.current_raw_per_amp)

    def test_overtemp_heats_then_cools(self):
        self.m.overtemp = True
        self.run_for(5.0, 0, dt=0.01)
        self.assertGreater(self.m.reported()[3], 95)
        self.m.overtemp = False
        self.run_for(10.0, 0, dt=0.01)
        self.assertLess(self.m.reported()[3], 35)

    def test_stall_keeps_current_without_motion(self):
        self.m.stalled = True
        self.run_for(1.0, 10000)
        self.assertEqual(self.m.s.output_rad_s, 0.0)
        self.assertGreater(self.m.reported()[2], 9000)
        self.assertGreater(self.m.s.temperature, self.p.ambient_c)

    def test_heavy_load_slows_but_does_not_stop(self):
        self.m.load_torque = 2.8
        self.run_for(0.5, 10000)
        free = MotorModel(2, 1.0, self.p)
        t = 0.0
        while t < 0.5:
            free.on_command(10000, t)
            free.step(0.001, t)
            t += 0.001
        self.assertGreater(self.m.s.output_rad_s, 1.0)
        self.assertLess(self.m.s.output_rad_s, 0.5 * free.s.output_rad_s)

    def test_load_above_drive_holds_the_wheel(self):
        self.m.load_torque = 5.0
        self.run_for(0.5, 10000)
        self.assertEqual(self.m.s.output_rad_s, 0.0)


if __name__ == "__main__":
    unittest.main()
