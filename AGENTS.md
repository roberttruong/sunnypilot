# Agent Guidelines — Subaru Impreza Longitudinal Fork (`sunnypilot`)

## Target Vehicle & Data
- Target test car: **Subaru Impreza 2.0L FB20 with Electronic Parking Brake (EPB)** (`SUBARU_IMPREZA` / `SUBARU_IMPREZA_2020`).
- Public `SUBARU_IMPREZA` / `SUBARU_IMPREZA_2020` routes are available via `comma_car_segments` in WSL (`/opt/venv/opendbc/bin/python`) for empirical verification of EyeSight CAN signals and tables.

## Mandatory Independent Review After Every Change
Every time you make code, safety, tooling, or config changes in this repo (or its `opendbc_repo` submodule):
1. **Launch independent read-only reviewers in parallel** (`invoke_subagent` with `TypeName="research"`, fresh conversation context) to adversarially audit the changes and surrounding interactions across:
   - **Controls & Physics**: `longitudinal.py`, `carcontroller.py`, `carstate.py`, `interface.py`, `longcontrol.py`, `controlsd.py` (transitions, standstill/grade physics, saturation/windup, lag/filtering).
   - **Safety, CAN & Panda**: `subaru.h`, `subaru_common.h`, `longitudinal.h`, `subarucan.py`, `stop_and_go.py`, `mads.h` (TX/RX hooks, relay/forwarding, AEB/EPB/gas-override/MADS/SnG safety).
   - **Systems, Tooling & On-Car Readiness**: `maneuversd.py`, `subaru_report.py`, `generate_report.py`, `params_keys.h`, UI/sunnylink settings, tests, Docker/WSL workflows.
2. **Fix verified Blocker/High findings** and re-run independent reviewers on any follow-up edits until clean.
3. **Never skip review** just because unit tests pass.

## Mandatory Verification in WSL Ubuntu
Before reporting completion or committing, run in WSL (`wsl -d Ubuntu -u root`, using `/opt/venv/opendbc`):
- `python -m unittest -q opendbc.safety.tests.test_subaru`
- `python -m unittest -q opendbc.car.subaru.tests.test_subaru opendbc.car.subaru.tests.test_longitudinal`
- `python -m unittest -q -k SUBARU opendbc.car.tests.test_car_interfaces`
- `ruff check` on all modified Python files
- `bash opendbc/safety/tests/misra/test_misra.sh` (clean up `opendbc_repo/.venv` created by `setup.sh` afterwards)

