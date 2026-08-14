# WTBInspector automated simulation experiments

The batch runner starts a fresh simulation for every angle/repeat, locks the
fan joint, records a bag, requests the existing one-button takeoff workflow,
waits for the configured outcome, shuts down only the processes it owns, and
writes one `result.json` per trial plus a `summary.csv`.

## Validate without starting Gazebo

```bash
source devel/setup.bash
python3 scripts/automation/run_simulation_batch.py --check-config
python3 scripts/automation/run_simulation_batch.py --dry-run --angles 45 --repeats 1 \
  --output-root /tmp/wtb_auto_dry_run
```

## Run a small experiment first

```bash
source devel/setup.bash
python3 scripts/automation/run_simulation_batch.py --angles 45 --repeats 1
```

The full matrix is defined in `config/auto_simulation.yaml`. The Windblade UI
automatically discovers `shfiles/wind/7.批量自动仿真.sh`.

Environment overrides accepted by the Windblade entry point:

```bash
WINDBLADE_AUTO_ANGLES=45,60,75
WINDBLADE_AUTO_REPEATS=1
WINDBLADE_AUTO_OUTPUT_ROOT=/path/to/output
```

Press `Ctrl+C` in the batch terminal to safely finish the active bag and stop
the current trial. The runner does not use global `killall` cleanup.

