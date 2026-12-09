"""Tests for the supported Lupa cascade simulation toolkit."""

import unittest

from tools.sim_toolkit.core import (
    inventory,
    run_named_profile,
    run_profile_campaign,
    run_step,
    run_widened_campaign,
)


class ToolkitInventoryTests(unittest.TestCase):
    def test_inventory_is_cascade_only(self):
        model = inventory()
        self.assertEqual(model["controller"], "CascadeController")
        self.assertEqual(model["twin"], "cascade_controller_ref.py")
        self.assertNotIn("legacy", model)
        self.assertCountEqual(
            model["profiles"],
            ["Londinium", "Bloom", "Declining", "Slayer", "Allonge"],
        )


class ToolkitScenarioTests(unittest.TestCase):
    def test_step_scenario_runs(self):
        result = run_step(authority=0.62, g0=0.22, seed=900)
        self.assertFalse(result["diverged"])
        self.assertIn("peak", result)

    def test_named_profile_runs(self):
        result = run_named_profile("Bloom", g0=0.25, authority=0.70, seed=200)
        self.assertFalse(result["diverged"])
        self.assertLess(result["peak_bar"], 20.0)
        self.assertIn("parameters", result)

    def test_small_profile_campaign_runs(self):
        result = run_profile_campaign(n=2)
        self.assertEqual(len(result["profiles"]), 5)

    def test_small_widened_campaign_runs(self):
        result = run_widened_campaign(n=3)
        self.assertEqual(result["campaign"]["N"], 3)
        self.assertIn("diverged", result["campaign"])


if __name__ == "__main__":
    unittest.main()
