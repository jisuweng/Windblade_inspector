#!/usr/bin/env python3
"""Deterministic tests for the online FrontGeometry confirmation policy."""

import os
import sys
import unittest


SCRIPTS_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if SCRIPTS_DIR not in sys.path:
    sys.path.insert(0, SCRIPTS_DIR)

from front_geometry_climb_stop import FrontGeometryConfirmation
from stop_height_experiment.lib.models import Observation


def observation(stamp, candidate=True, z=80.0):
    return Observation(stamp_s=float(stamp), candidate=candidate, confidence=0.9,
                       hub=(1.0, 2.0, float(z)), normal=(0.0, 1.0, 0.0),
                       reason="synthetic")


class FrontGeometryConfirmationTests(unittest.TestCase):
    def test_latches_only_on_five_frame_current_valid_confirmation(self):
        gate = FrontGeometryConfirmation(stop_lead_m=1.0)
        for index in range(4):
            self.assertFalse(gate.update(observation(index), vehicle_z=79.2))
        self.assertTrue(gate.update(observation(4, z=80.1), vehicle_z=79.2))
        self.assertTrue(gate.latched)
        self.assertAlmostEqual(gate.representative_hub[2], 80.0)

    def test_current_invalid_frame_cannot_latch_from_prior_votes(self):
        gate = FrontGeometryConfirmation(stop_lead_m=1.0)
        for index in range(4):
            self.assertFalse(gate.update(observation(index), vehicle_z=79.5))
        self.assertFalse(gate.update(observation(4, candidate=False), vehicle_z=79.5))
        self.assertFalse(gate.latched)
        self.assertEqual(gate.last_reason, "current_front_geometry_rejected")

    def test_proximity_gate_blocks_early_stop(self):
        gate = FrontGeometryConfirmation(stop_lead_m=1.0)
        for index in range(5):
            self.assertFalse(gate.update(observation(index), vehicle_z=78.9))
        self.assertTrue(gate.geometry_confirmed)
        self.assertFalse(gate.latched)
        self.assertTrue(gate.last_reason.startswith("approaching_locked_hub"))
        # The visual geometry may disappear as the drone reaches the hub.  A
        # fresh cloud update advances the short approach phase without a new
        # candidate, using only the already-confirmed sensor estimate.
        self.assertTrue(gate.update(observation(5, candidate=False), vehicle_z=79.1))
        self.assertTrue(gate.latched)

    def test_duplicate_stamp_never_counts_as_another_vote(self):
        gate = FrontGeometryConfirmation(stop_lead_m=1.0)
        for index in range(4):
            self.assertFalse(gate.update(observation(index), vehicle_z=79.5))
        self.assertFalse(gate.update(observation(3), vehicle_z=79.5))
        self.assertFalse(gate.latched)
        self.assertEqual(len(gate.history), 4)


if __name__ == "__main__":
    unittest.main()
