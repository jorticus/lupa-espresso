"""volume_model.py -- supervisor-volume-model: a deterministic cup-YIELD estimator for the espresso shot.

The machine measures two flows (both gravimetrically calibrated -- FLOW1_ML_PER_RAW_EDGE=0.15968,
FLOW2=0.17736, FINDINGS S/flow calib): flow1 = pump throughput (reservoir->pump) and flow2 = OPV return
(recirculated to the reservoir, does NOT reach the cup). By mass balance the flow that actually reaches
the cup is the puck-through flow:

    q_cup = q_in - q_opv - C * dP/dt        (delivered - recirculated - what charges compliance)

so integrating (flow1 - flow2) already gives a good cup-yield estimate, and subtracting the compliance
storage term C_hat*dP/dt removes the transient over-estimate while the group is pressurizing (that water
charges the E61 chamber / compresses trapped air, it is NOT in the cup yet). In the SETTLED brew dP/dt~=0
so flow1-flow2 alone is accurate; the correction only matters during the preinfusion/ramp.

This module defines VolumeEstimator (mirror-ready: pure integrator + a compliance term the firmware
already tracks as C_hat) and validates it against the plant's TRUE cup volume (integral of last_q_puck)
across a sim shot with realistic flow noise. A gate in test_sim_model asserts the estimate tracks the
true yield within tolerance.
"""
import random
import statistics as st
try:
    from ..plant.puck_plant import PuckPlant
    from ..plant.profile_sim import make_puck
    from ..controller.cascade_controller_ref import CascadeController
except ImportError:
    from tools.sim_toolkit.plant.puck_plant import PuckPlant
    from tools.sim_toolkit.plant.profile_sim import make_puck
    from tools.sim_toolkit.controller.cascade_controller_ref import CascadeController

DT = 0.1


class VolumeEstimator:
    """Integrate net measured flow into a cup-yield estimate, correcting for compliance storage.

    compliance_correct=True subtracts C_hat*dP/dt (only while pressurizing, dP/dt>0) so charging the
    compliance is not counted as yield. c_hat may be supplied per-tick from the controller's estimator;
    a fixed water-full default is a safe floor (it slightly UNDER-corrects during the air regime, which
    is conservative for a yield-stop -- it will not stop the shot early)."""

    def __init__(self, compliance_correct=True, c_hat=0.19):
        self.compliance_correct = compliance_correct
        self.c_hat = c_hat
        self.cup_ml = 0.0
        self._pf = None          # EMA-smoothed pressure for a ripple-robust derivative

    def update(self, flow1_meas, flow2_meas, p_meas, dt, c_hat=None):
        if c_hat is not None:
            self.c_hat = c_hat
        q_net = max(0.0, flow1_meas) - max(0.0, flow2_meas)
        # ripple-robust pressure derivative: EMA-smooth p (tc~0.6 s), then only subtract the compliance
        # storage term during a REAL ramp (dP/dt above a deadband) so pump ripple does not bleed yield.
        if self._pf is None:
            self._pf = p_meas
        pf_prev = self._pf
        a = 1.0 - 2.718281828 ** (-dt / 0.6)
        self._pf += a * (p_meas - self._pf)
        if self.compliance_correct:
            dPdt = (self._pf - pf_prev) / dt
            if dPdt > 0.2:
                q_net -= self.c_hat * dPdt        # this water charges compliance, not the cup
        self.cup_ml += q_net * dt            # signed: do NOT rectify per-tick (that biases up on noise)
        if self.cup_ml < 0.0:
            self.cup_ml = 0.0                # yield can only be >= 0 cumulatively
        return self.cup_ml


def _run(correct, seed=1, G0=0.28, auth=0.65, cmd=8.0, n=340, flow_sigma=1.3):
    rng = random.Random(seed)
    pp = {"authority": auth, "A": 5.02, "B": 1.64, "qcap0": 7.26, "qcap_slope": 0.31,
          "N": 7, "half_cycle_s": 0.01}
    plant = PuckPlant(make_puck(rng, G0), rng, dead_time_s=0.065, channeling=False,
                      plant_overrides={"air_fill_ml": 8.0, "C_floor": 0.19, "C_air": 0.3,
                                       "pump_params": pp})
    plant.P = 0.72
    c = CascadeController(); c.reset(plant.P)
    est = VolumeEstimator(compliance_correct=correct)
    P = plant.P; qprev = 0.0; fh = []; handed = False; true_cup = 0.0
    for k in range(n):
        t = k * DT
        pm = max(0.0, P + rng.gauss(0, 0.03))
        qr = max(0.0, qprev + rng.gauss(0, flow_sigma)); fh.append(qr); fh = fh[-5:]
        qm = sum(fh) / len(fh)
        if not handed:
            duty = 1.0
            if pm >= 0.5 or t >= 6: c.handoff(pm, duty, qm); handed = True
        else:
            duty = c.tick(cmd, pm, qm, DT)
        P = plant.step_control_tick(duty, DT); qprev = plant.last_tick_pump_flow
        # measured flows the firmware would see (flow1 = pump throughput, flow2 = OPV return) + noise
        f1 = max(0.0, plant.last_q_in + rng.gauss(0, flow_sigma))
        f2 = max(0.0, plant.last_q_opv + rng.gauss(0, flow_sigma * 0.5))
        est.update(f1, f2, pm, DT, c_hat=c.C)
        true_cup += plant.last_q_puck * DT
    return dict(est_ml=round(est.cup_ml, 1), true_ml=round(true_cup, 1),
                err_ml=round(est.cup_ml - true_cup, 1),
                err_pct=round(100.0 * (est.cup_ml - true_cup) / max(true_cup, 1e-6), 1))


def scenarios():
    # average over seeds so the flow-noise term does not make the gate flaky
    corr = [_run(True, seed=s) for s in range(6)]
    raw = [_run(False, seed=s) for s in range(6)]
    return dict(
        corrected=dict(err_pct=round(st.mean(r["err_pct"] for r in corr), 1),
                       abs_err_pct=round(st.mean(abs(r["err_pct"]) for r in corr), 1),
                       true_ml=round(st.mean(r["true_ml"] for r in corr), 1)),
        uncorrected=dict(err_pct=round(st.mean(r["err_pct"] for r in raw), 1),
                         abs_err_pct=round(st.mean(abs(r["err_pct"]) for r in raw), 1)),
    )


if __name__ == "__main__":
    s = scenarios()
    print("=== Cup-yield estimator (integral of measured flow1-flow2, compliance-corrected) ===")
    print(f"  compliance-CORRECTED : mean err {s['corrected']['err_pct']:+.1f}%  "
          f"(|err| {s['corrected']['abs_err_pct']:.1f}%), true yield ~{s['corrected']['true_ml']} mL")
    print(f"  uncorrected (raw net): mean err {s['uncorrected']['err_pct']:+.1f}%  "
          f"(|err| {s['uncorrected']['abs_err_pct']:.1f}%)")
    print("  -> subtracting C_hat*dP/dt while pressurizing removes the ramp-phase over-estimate.")
