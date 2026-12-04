# Q12 — Nonlinear MPC initial-guess sensitivity

Three closed-loop experiments using the unchanged Q9 controller (N=20, dt=0.05 s, Q=diag(100,100,10,10), R=I, DARE terminal P, 1 mm prediction buffer and five RK4 substeps). The cost tracks the feasible joint-space target in all runs; only the initial state-trajectory guess changes. The first input guess is the same constant gravity torque at the feasible target in all runs; subsequent guesses are shifted previous solutions. No initial guess is applied to the plant directly.

## Prediction and geometry

The two inverse kinematics solutions are (1.452515, 2.541707) and (3.994222, -2.541707) rad (angles modulo 2π). The second places the elbow at (-0.329003, -0.376506) m, outside both the wall and floor. Different guesses may alter convergence or trajectory; a successful safe endpoint must belong to the first branch.

## Setup (Python 3.10 or newer)

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
```

For headless numerical runs only, install `requirements-headless.txt` instead.

## Run experiments

```bash
python run_q12.py
python run_q12.py --show
python run_q12.py --guess opposite --show
```

Replay saved trajectories (without re-solving):

```bash
python replay.py --results results/safe --gui --show --speed 0.2
python replay.py --results results/opposite --gui --show --speed 0.2
python replay.py --results results/flat --gui --show --speed 0.2
```

Use `--show` without `--gui` to display only plots. Use `--gif` to create a solid-arm animation. On Windows activate the environment with `.venv\Scripts\activate` in Command Prompt.

## Results

| Initial state guess | First IPOPT iterations | First objective | Minimum tip wall clearance (mm) | Final tip error (mm) | Success |
|---|---:|---:|---:|---:|---|
| Feasible branch | 41 | 8557.54808 | 0.989834 | 0.010314 | Yes |
| Forbidden branch | 155 | 8557.54809 | 0.989834 | 0.010314 | Yes |
| Constant initial state | 29 | 8557.54808 | 0.989834 | 0.010314 | Yes |

All three converge to essentially the same trajectory and final configuration; the forbidden-branch guess costs substantially more solver iterations. This is an empirical sensitivity test, not proof of global optimality or independence from every possible guess. The fixed joint-space tracking objective already favors the feasible branch.

### Feasible branch guess

![Four-panel simulation](results/safe/q12.png)

### Forbidden branch guess

![Four-panel simulation](results/opposite/q12.png)

### Constant state guess

![Four-panel simulation](results/flat/q12.png)

Each result directory contains the full nonlinear trajectory, applied torques, and metrics (including first predicted plan, objective, iterations and independently refined intersample extrema). Plant integration uses RK45 with maximum step 1 ms; success means no detected constraint violation, final tip error <=1 mm, and joint velocity norm <=0.01 rad/s after 4 s. The physical model treats links as ideal zero-thickness segments; solid visual bodies are cosmetic. All three numerical runs completed and Python 3.10 grammar validation passed. PyBullet is a trajectory viewer and was not executable in the test environment. Hard real-time MPC timing is not established.
