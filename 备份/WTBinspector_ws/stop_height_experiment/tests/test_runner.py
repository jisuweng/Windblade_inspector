import time
import unittest
from pathlib import Path

import numpy as np

from stop_height_experiment.lib.config import ExperimentConfig
from stop_height_experiment.lib.models import (BagDataset, CloudFrame,
                                               Observation, OdomSeries)
from stop_height_experiment.lib.runner import (detection_view, run_benchmark,
                                               run_trial, update_stamps)


def dataset(truth_z=8.0, future_value=0.0):
    stamps = np.arange(0.0, 11.01, 0.1)
    positions = np.column_stack((np.zeros(len(stamps)), np.zeros(len(stamps)), stamps))
    quaternions = np.tile((0.0, 0.0, 0.0, 1.0), (len(stamps), 1))
    clouds = []
    for stamp in stamps:
        value = future_value if stamp > 5.5 else stamp
        clouds.append(CloudFrame(float(stamp), np.asarray(((0.0, 0.0, value),))))
    return BagDataset(
        path="hidden.bag", bag_id="stopangle_000.bag", start_s=0.0, end_s=11.0,
        topic_types={}, clouds=clouds,
        odom=OdomSeries(stamps, positions, quaternions),
        tower_status=[(0.0, "LEARNING_TOWER")], camera=None, vision=[],
        hub_truth_map=(0.0, 0.0, float(truth_z)), actual_angle_deg=0.0,
        angle_velocity_deg_s=0.0, expected_angle_deg=0.0)


class ImmediateHubMethod:
    constructions = 0

    def __init__(self, view, _config, seed):
        type(self).constructions += 1
        self.view = view
        self.seed = seed
        assert not hasattr(view, "hub_truth_map")
        assert not hasattr(view, "path")

    def observe(self, stamp_s):
        points = self.view.window_points(stamp_s)
        return Observation(
            stamp_s, bool(len(points)), 1.0,
            hub=(0.0, 0.0, float(np.median(points[:, 2]))), seed=self.seed)


class SlowMethod:
    def __init__(self, _view, _config, _seed):
        pass

    def observe(self, stamp_s):
        time.sleep(0.2)
        return Observation(stamp_s, False, 0.0)


class RunnerTest(unittest.TestCase):
    def setUp(self):
        self.config = ExperimentConfig(burn_in_s=5.0, update_period_s=0.1)

    def test_grid_has_burn_in_and_fixed_period(self):
        stamps = update_stamps(dataset(), self.config)
        self.assertEqual(61, len(stamps))
        self.assertAlmostEqual(5.0, stamps[0])
        np.testing.assert_allclose(np.diff(stamps), 0.1, atol=1.0e-12)

    def test_truth_and_future_are_isolated_from_detector(self):
        first, first_observations = run_trial(
            dataset(truth_z=8.0, future_value=1000.0), "FrontGeometry", 3,
            self.config, factory=ImmediateHubMethod, timeout_s=2.0)
        second, second_observations = run_trial(
            dataset(truth_z=80.0, future_value=-1000.0), "FrontGeometry", 3,
            self.config, factory=ImmediateHubMethod, timeout_s=2.0)
        self.assertEqual(first.trigger_stamp_s, second.trigger_stamp_s)
        first_rows = [item.as_row("bag", "method") for item in first_observations]
        second_rows = [item.as_row("bag", "method") for item in second_observations]
        for row in first_rows + second_rows:
            row.pop("runtime_ms")
        self.assertEqual(first_rows, second_rows)
        self.assertNotEqual(first.signed_height_error_m, second.signed_height_error_m)

    def test_every_trial_constructs_a_fresh_instance(self):
        ImmediateHubMethod.constructions = 0
        for _ in range(2):
            run_trial(dataset(), "FrontGeometry", 3, self.config,
                      factory=ImmediateHubMethod, timeout_s=2.0)
        self.assertEqual(2, ImmediateHubMethod.constructions)

    def test_timeout_is_an_event(self):
        event, observations = run_trial(
            dataset(), "TowerTransition", 0, self.config,
            factory=SlowMethod, timeout_s=0.05)
        self.assertEqual("PROCESS_TIMEOUT", event.status)
        self.assertFalse(event.triggered)
        self.assertEqual([], observations)

    def test_load_failures_still_produce_all_event_rows(self):
        paths = ["/tmp/missing_stopangle_%03d.bag" % value
                 for value in (0, 15, 30, 60, 90)]
        _manifest, events, _timeline = run_benchmark(
            paths, ("TowerTransition", "Cluster4"), (0, 1), self.config)
        self.assertEqual(20, len(events))
        self.assertEqual(20, len({(e.bag_id, e.method, e.seed) for e in events}))
        self.assertTrue(all(e.status == "INVALID_INPUT" for e in events))

    def test_workers_one_is_backward_compatible(self):
        paths = ["/tmp/missing_stopangle_030.bag",
                 "/tmp/missing_stopangle_000.bag"]
        arguments = (paths, ("TowerTransition", "Cluster4"), (1, 0), self.config)
        implicit = run_benchmark(*arguments)
        explicit = run_benchmark(*arguments, workers=1)
        self.assertEqual(len(implicit[0]), len(explicit[0]))
        for first, second in zip(implicit[0], explicit[0]):
            self.assertEqual(first.keys(), second.keys())
            for key in first:
                if (isinstance(first[key], float) and np.isnan(first[key]) and
                        isinstance(second[key], float) and np.isnan(second[key])):
                    continue
                self.assertEqual(first[key], second[key])
        self.assertEqual([], implicit[2])
        self.assertEqual([], explicit[2])
        fields = lambda values: [
            (event.bag_id, event.method, event.seed, event.status, event.reason)
            for event in values]
        self.assertEqual(fields(implicit[1]), fields(explicit[1]))

    def test_parallel_bags_preserve_input_method_seed_order(self):
        paths = ["/tmp/missing_stopangle_030.bag",
                 "/tmp/missing_stopangle_000.bag",
                 "/tmp/missing_stopangle_090.bag"]
        methods = ("Cluster4", "TowerTransition")
        seeds = (2, 0)
        manifests, events, timelines = run_benchmark(
            paths, methods, seeds, self.config, workers=2)
        self.assertEqual(
            ["missing_stopangle_030.bag", "missing_stopangle_000.bag",
             "missing_stopangle_090.bag"],
            [row["bag"] for row in manifests])
        expected = [
            (Path(path).name, method, seed)
            for path in paths for method in methods for seed in seeds]
        actual = [(event.bag_id, event.method, event.seed) for event in events]
        self.assertEqual(expected, actual)
        self.assertEqual([], timelines)
        self.assertTrue(all(event.status == "INVALID_INPUT" for event in events))


if __name__ == "__main__":
    unittest.main()
