"""Time association must not turn nearby status into a calibrated transform."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from collect_t1_rgbd import associate_state


def state(t, **kwargs):
    return dict(header_ns=t, measurement_ns=0, received_ros_ns=t + 500,
                form=1, is_moving=False, **kwargs)


class StateAssociationTests(unittest.TestCase):
    def test_historical_bracket_not_latest_arrival(self):
        r = associate_state([state(95), state(105), state(600)], 100, 10)
        self.assertEqual(r["status"], "bracketed_stationary_unverified_clock")
        self.assertEqual(r["before"]["header_ns"], 95)
        self.assertEqual(r["after"]["header_ns"], 105)
        self.assertFalse(r["usable_as_dynamic_transform"])
        self.assertFalse(r["clock_alignment_verified"])

    def test_missing_times_do_not_fall_back_to_receive(self):
        r = associate_state([state(0)], 500, 10)
        self.assertEqual(r["status"], "no_valid_state_timestamp")

    def test_measured_time_has_priority_and_stale_is_rejected(self):
        v = state(100); v["measurement_ns"] = 50
        r = associate_state([v], 100, 10)
        self.assertEqual(r["status"], "outside_time_bound")
        self.assertEqual(r["nearest"]["time_source"], "measurement_ns")

    def test_transition_is_not_interpolated(self):
        v = state(105); v["form"] = 2
        self.assertEqual(associate_state([state(95), v], 100, 10)["status"],
                         "form_transition_in_window")

    def test_moving_and_unknown_states_do_not_pass(self):
        for key, value, expected in [("is_moving", True, "movement_reported_in_window"),
                                     ("form", 0, "unknown_state")]:
            v = state(100); v[key] = value
            self.assertEqual(associate_state([v], 100, 10)["status"], expected)

    def test_one_sided_sample_is_not_a_bracket(self):
        self.assertEqual(associate_state([state(105)], 100, 10)["status"],
                         "nearest_stationary_unverified_clock")


if __name__ == "__main__":
    unittest.main()
