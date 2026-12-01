import runpy
import unittest
from pathlib import Path

capture_script = runpy.run_path(str(Path(__file__).resolve().parents[1] / "scripts" / "capture_pedal_stop.py"))
MotionSample = capture_script["MotionSample"]
observed_stops = capture_script["observed_stops"]


class ObservedStopTest(unittest.TestCase):
    pedal_edges = ((0.0, (False, False)), (0.10, (True, False)), (0.30, (False, False)))

    def feedback(self, start_at=0.15):
        timestamps = [tick / 100 for tick in range(round(start_at * 100), 70)]
        commands = [MotionSample(at, at >= 0.34) for at in timestamps]
        joints = [MotionSample(at, at >= 0.42, (6 * min(at, 0.42),) * 6) for at in timestamps]
        tcp = [MotionSample(at, at >= 0.42) for at in timestamps]
        return commands, joints, tcp

    def test_reports_measured_excursion_after_release(self):
        results = observed_stops(self.pedal_edges, *self.feedback())
        self.assertEqual(len(results), 1)
        self.assertEqual(results[0]["trigger"], "pedal_release")
        self.assertEqual(results[0]["pedal_to_zero_command_s"], 0.04)
        self.assertEqual(results[0]["pedal_to_first_sustained_standstill_s"], 0.12)
        self.assertEqual(results[0]["peak_joint_excursion_deg"], [0.72] * 6)

    def test_stationary_press_is_not_a_stop_sample(self):
        commands, joints, tcp = self.feedback()
        all_zero = [MotionSample(sample.at, True) for sample in commands]
        self.assertEqual(observed_stops(self.pedal_edges, all_zero, joints, tcp), [])

    def test_feedback_gap_during_stop_invalidates_measurement(self):
        commands, joints, tcp = self.feedback()
        joints = [sample for sample in joints if not (0.31 <= sample.at < 0.43)]
        self.assertEqual(observed_stops(self.pedal_edges, commands, joints, tcp), [])

    def test_new_press_before_stop_confirmation_invalidates_measurement(self):
        interrupted = [*self.pedal_edges, (0.5, (False, True))]
        self.assertEqual(observed_stops(interrupted, *self.feedback()), [])
