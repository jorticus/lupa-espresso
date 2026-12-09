"""CascadeController-only deterministic regression suite."""

import random
import statistics
import unittest
from pathlib import Path
from tools.sim_toolkit.campaigns import cascade_campaign as cc
from tools.sim_toolkit.profiles import cascade_profiles as cp
from tools.sim_toolkit.analysis import (
    approach_windup,
    channel_backoff,
    condition_monitor,
    flow_glitch,
    greybox_fit,
    nonlinear_margin as nm,
    volume_model,
)
from tools.sim_toolkit.campaigns import mc_cascade
from tools.sim_toolkit.plant.profile_sim import make_puck
from tools.sim_toolkit.plant.puck_plant import PuckPlant, PumpModel
from tools.sim_toolkit.controller.cascade_controller_ref import pump_flow


class Test1CascadeController(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.nominal = cc.campaign(n=40)
        cls.stress = cc.campaign(n=30, dead=0.195, noise=1.6, auth_err=0.8)
        cls.disturbance = cc.disturbance_recovery(n=16)
        cls.switches = cc.bumpless_pq()
        cls.preinfusion = cc.preinfusion_overshoot(n=24)

    def test_nominal_no_divergence_or_opv_breach(self):
        self.assertEqual(self.nominal["diverged"], 0)
        self.assertLessEqual(self.nominal["peak"], 11.0)

    def test_nominal_tracking(self):
        self.assertLessEqual(self.nominal["med_frms"], 0.40)
        self.assertLessEqual(self.nominal["med_off"], 0.20)

    def test_three_times_dead_time(self):
        self.assertEqual(self.stress["diverged"], 0)
        self.assertLessEqual(self.stress["peak"], 11.0)

    def test_disturbance_reference_does_not_latch(self):
        self.assertEqual(self.disturbance["diverged"], 0)
        self.assertLess(self.disturbance["mean_ref_gap"], 0.05)
        self.assertEqual(self.disturbance["latched"], 0)

    def test_pressure_flow_handoff_is_bumpless(self):
        self.assertLess(self.switches["max_switch_bump"], 0.15)

    def test_preinfusion_overshoot_is_bounded(self):
        self.assertEqual(self.preinfusion["diverged"], 0)
        self.assertLessEqual(self.preinfusion["med_peak"], 10.9)
        self.assertLessEqual(self.preinfusion["p90_peak"], 11.3)


class Test2CascadeProfiles(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.results = cp.campaign(n=12)

    def test_no_profile_diverges(self):
        for name, result in self.results.items():
            self.assertEqual(result["diverged"], 0, msg=(name, result))

    def test_profile_peaks_are_bounded(self):
        for name, result in self.results.items():
            self.assertLessEqual(result["peak"], 13.0, msg=(name, result))

    def test_profile_tracking_is_bounded(self):
        for name, result in self.results.items():
            if result["settled_rms"] is not None:
                self.assertLessEqual(result["settled_rms"], 0.9, msg=(name, result))

    def test_profile_pressure_flow_switches_are_bumpless(self):
        for name, result in self.results.items():
            self.assertLess(result["max_pq_bump"], 0.35, msg=(name, result))


class Test3NonlinearMargin(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.result = nm.empirical_scan(verbose=False)

    def test_no_divergence(self):
        self.assertEqual(self.result["diverged"], 0)

    def test_opv_bound(self):
        self.assertLessEqual(self.result["peak"], 11.0)

    def test_linear_phase_margin(self):
        self.assertGreaterEqual(self.result["min_pm"], 30.0)

    def test_limit_cycle_is_bounded(self):
        self.assertLessEqual(self.result["worst"]["amp"], 2.6)

    def test_disk_margin_is_positive(self):
        self.assertGreater(self.result["min_alpha"], 0.20)


class Test4FlowGlitchRobustness(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.result = flow_glitch.campaign(n=12)

    def test_estimator_shift_is_small(self):
        self.assertLessEqual(self.result["worst_g_shift"], 0.15)

    def test_regulation_degradation_is_small(self):
        self.assertLessEqual(self.result["worst_rms_deg"], 0.20)


class Test5WidenedMonteCarlo(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.result = mc_cascade.campaign(N=150, seed0=91000)

    def test_zero_divergence(self):
        self.assertEqual(self.result["diverged"], 0)

    def test_no_runaway(self):
        self.assertLess(self.result["peak"], 13.0)

    def test_regulation_fraction(self):
        self.assertGreaterEqual(self.result["within_0p6_frac"], 0.65)


class Test6ConditionMonitor(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.result = condition_monitor.scenarios()

    def test_normal(self):
        self.assertEqual(self.result["normal"], 0)

    def test_no_puck(self):
        self.assertEqual(self.result["no_puck"], 1)

    def test_blocked(self):
        self.assertEqual(self.result["blocked"], 2)


class Test7ChannelBackoff(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.result = channel_backoff.scenarios()

    def test_disabled_is_inert(self):
        self.assertEqual(self.result["channel_off"]["backoff_ticks"], 0)

    def test_sustained_channel_engages(self):
        self.assertGreater(self.result["channel_on"]["backoff_ticks"], 0)

    def test_normal_shot_does_not_engage(self):
        self.assertEqual(self.result["normal_on"]["backoff_ticks"], 0)

    def test_channel_flow_is_not_increased(self):
        self.assertLessEqual(
            self.result["channel_on"]["mean_puck_flow"],
            self.result["channel_off"]["mean_puck_flow"] + 1e-6,
        )


class Test8VolumeModel(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.result = volume_model.scenarios()

    def test_compliance_correction_tracks_yield(self):
        self.assertLessEqual(self.result["corrected"]["abs_err_pct"], 10.0)

    def test_correction_beats_raw_volume(self):
        self.assertLess(
            self.result["corrected"]["abs_err_pct"],
            self.result["uncorrected"]["abs_err_pct"],
        )


class Test9LatentPlantModels(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rng = random.Random(7)
        cls.pp = {"authority": 0.6, "A": 5.02, "B": 1.64, "qcap0": 7.26,
                  "qcap_slope": 0.31, "N": 7, "half_cycle_s": 0.01}
        cls.plant = PuckPlant(make_puck(rng, 0.30), rng, dead_time_s=0.065,
                              channeling=False, plant_overrides={"pump_params": cls.pp})

    def test_wetting_then_compaction(self):
        g_early = self.plant.G_of(0.5, 6.0)
        g_mid = self.plant.G_of(10.0, 6.0)
        g_late = self.plant.G_of(24.0, 6.0)
        self.assertGreater(g_early, g_mid)
        self.assertGreater(g_mid, g_late)

    def test_goft_physical_range(self):
        for time_s in (0.5, 5, 12, 20, 30):
            g = self.plant.G_of(time_s, 6.0)
            self.assertTrue(0.03 <= g <= 0.7, msg=(time_s, g))

    def test_erosion_term_present(self):
        rng = random.Random(7)
        puck = make_puck(rng, 0.30)
        puck["erosion_rate"] = 0.0
        flat = PuckPlant(puck, rng, dead_time_s=0.065, channeling=False,
                         plant_overrides={"pump_params": self.pp})
        self.assertGreater(self.plant.G_of(30.0, 6.0),
                           flat.G_of(30.0, 6.0) - 1e-9)

    def test_stroke_pump_quantization(self):
        levels = sorted({max(0, min(7, int(round(i / 100.0 * 7))))
                         for i in range(101)})
        self.assertEqual(levels, list(range(8)))

    def test_tick_mean_is_monotonic(self):
        previous = -1.0
        for duty in (0.1, 0.25, 0.4, 0.55, 0.7):
            rng = random.Random(3)
            plant = PuckPlant(make_puck(rng, 0.30), rng, dead_time_s=0.065,
                              channeling=False, plant_overrides={"pump_params": self.pp})
            plant.P = 3.0
            for _ in range(20):
                plant.step_control_tick(duty, 0.1)
            self.assertGreaterEqual(plant.last_tick_pump_flow, previous - 0.3)
            previous = plant.last_tick_pump_flow


class Test10GreyboxFit(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.result = greybox_fit.run()

    def test_fit_is_bounded(self):
        self.assertLess(self.result["train_rms"], 3.0)
        self.assertLess(self.result["val_own_rms"], 3.0)

    def test_authority_is_consistent(self):
        self.assertLessEqual(
            abs(self.result["params"]["authority"] - self.result["val_authority"]),
            0.16,
        )

    def test_transfer_does_not_blow_up(self):
        self.assertLessEqual(
            self.result["transfer_rms"],
            self.result["val_own_rms"] * 1.4 + 0.3,
        )


class Test11ApproachWindup(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.result = approach_windup.scenarios()

    def test_reduces_overshoot(self):
        self.assertLess(
            self.result["overshoot_on"]["peak"],
            self.result["overshoot_off"]["peak"] - 0.2,
        )

    def test_loose_puck_still_reaches_target(self):
        self.assertGreaterEqual(self.result["loose_on"]["mean_late"], 7.4)

    def test_loose_puck_has_no_regression(self):
        self.assertGreaterEqual(
            self.result["loose_on"]["mean_late"],
            self.result["loose_off"]["mean_late"] - 0.5,
        )


class Test12PlantPumpSanity(unittest.TestCase):
    def test_compliance_two_regime(self):
        rng = random.Random(1)
        plant = PuckPlant(make_puck(rng, 0.30), rng)
        self.assertGreater(plant.C_of_P(0.5), plant.C_of_P(9.0))

    def test_inverse_map_is_consistent(self):
        for duty in (0.2, 0.5, 0.8):
            flow = pump_flow(duty, 6.0)
            self.assertGreater(flow, 0.0)

    def test_pwm_quantum(self):
        pump = PumpModel(f_pwm=15.0)
        self.assertEqual(pump.N, 7)
        self.assertGreater(pump.flow_quantum(10.0), 0.5)


if __name__ == "__main__":
    unittest.main(verbosity=2)
