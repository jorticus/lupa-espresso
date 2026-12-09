# Lupa control-loop model and simulation

The supported surface for offline optimization is the **`tools.sim_toolkit`** package. It exposes the
shipped estimator-OUT, 2-DOF `CascadeController`, the nonlinear puck/zero-cross-pump plant, the five
firmware profile stages, Monte-Carlo/profile campaigns, real-shot grey-box fitting, and reports.

## Supported toolkit

Run commands from the repository root with:

```powershell
py -m tools.sim_toolkit inventory --json
py -m tools.sim_toolkit selftest --json
py -m tools.sim_toolkit test
py -m tools.sim_toolkit test --all
py -m tools.sim_toolkit step --authority 0.62 --g0 0.22 --seed 900 --json
py -m tools.sim_toolkit profile Bloom --g0 0.25 --authority 0.70 --json
py -m tools.sim_toolkit profiles --n 12 --json
py -m tools.sim_toolkit campaign --n 500 --json
py -m tools.sim_toolkit fit --train train --val heldout --json
py -m tools.sim_toolkit report --campaign-n 500 --profile-n 12
```

The primary Python API is `tools.sim_toolkit.core`:

```python
from tools.sim_toolkit import run_named_profile, run_profile_campaign, run_widened_campaign
```


> Methodology + when/how to use these tools: the **`optimize`** skill
> (`.github/skills/optimize/SKILL.md`). Consolidated results + measurements: **`docs/control/`**
> (`FINDINGS.md`, `plan.md`, handoffs).

## Interpreter

Use `py` or `python` if no launcher alias is active. The toolkit and tests use only the Python
standard library plus NumPy only where explicitly noted. Matplotlib is not required.

Run supported commands from the repository root. Fixture paths are resolved relative to `sim/`,
so the same command and result do not depend on the caller's working directory.

## Current model (single source of truth, mirrored by firmware)
| File | Role | Firmware mirror |
|------|------|-----------------|
| `lupa_toolkit/` | supported CLI/API surface | — |
| `cascade_controller_ref.py` | CascadeController twin (pure math) | `src/CascadeController.h` |
| `puck_plant.py` | time-varying nonlinear puck + hydraulics + zero-cross `PumpModel` | — |
| `cascade_profiles.py` | all five firmware profiles through the cascade | `src/BrewProfiles.*` |
| `mc_cascade.py` | widened-prior Monte-Carlo acceptance campaign | — |
| `test_sim_model.py` | deterministic CascadeController and plant gates | — |

## Regression test — run on every change
```
py -m unittest discover -s sim -p "test_*.py" -t . -v
```
`test_sim_model.py` asserts CascadeController, estimator, plant, profile, Monte-Carlo, and guard
invariants. `test_controller_firmware_parity.py` verifies a short golden Python trace and shared
source constants against `src/CascadeController.h`.

## Retained support modules

The flat support modules are the dependencies of the cascade-only regression suite and fitted-plant tools:
the twin, plant/pump model, profile stage model, campaign modules, and grey-box fitting. The former
pressure/flow controllers and all historical characterization, tuning, report, and capture-analysis
scripts have been removed. Use `lupa_toolkit` instead of recreating those workflows from standalone scripts.

## Retained data
- `fixtures/cascade_model.json` — compact pump/compliance/safety parameters.
- `fixtures/scenarios.json` — fixed seeds, campaign sizes, checksums, and acceptance thresholds.
- `fixtures/shots/train.csv` — compact grey-box training replay.
- `fixtures/shots/heldout.csv` — compact held-out replay and authority transfer evidence.
- `fixtures/cascade_golden.json` — short controller parity trace.

The real-shot CSV fixtures verify replay and transfer only. They do not establish absolute pressure
accuracy, which requires an independent pressure reference.
