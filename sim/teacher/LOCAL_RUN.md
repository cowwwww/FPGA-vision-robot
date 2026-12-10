# Local simulation (Linux / WSL)

The course models run locally with Verilator 5.052, make, a C++ compiler and
Python. This machine uses `/home/seyendas/.venvs/mtrx3700-sim` for Python dependencies.
No ED browser session is required. For faster builds, copy the project into the
Linux filesystem rather than building C++ under `/mnt/e`.

```bash
bash sim/teacher/run_local.sh straight --check
bash sim/teacher/run_local.sh straight --preview
bash sim/teacher/run_local.sh straight
bash sim/teacher/run_local.sh bright_floor --mission straight
```

On another machine, create a user virtual environment and install the dependencies:

```bash
python3 -m venv "$HOME/.venvs/mtrx3700-sim"
"$HOME/.venvs/mtrx3700-sim/bin/python" -m pip install -r sim/teacher/requirements.txt
```

`requirements-lock.txt` records the versions installed and checked on this machine.
Set `MTRX_SIM_VENV` to use another virtual environment. If the OS lacks `venv` or
`ensurepip`, that environment must be bootstrapped first; the launcher does not
install packages or change the system Python automatically.

The launcher performs course world validation plus current board checks. Route
reconstruction and plotting were removed in V29; numeric path checks remain. Results default to `sim/teacher/results/`.
The full-clock board simulation is much slower than the module regression; a
6-second world can take more than ten minutes on this machine.


V29 removed autonomous exploration, wrong-branch returns, and route-map export.
Supported full-board checks: straight, no_line, red_stop, curve_left, curve_right.
The faster runner supports bend30/bend40 and direction-card worlds only.
