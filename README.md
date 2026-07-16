# Gradient-Based Auto-Tuning of PID Controller Gains via Numerical Optimization

A from-scratch PID controller paired with a gradient-descent auto-tuner that learns proportional, integral, and derivative gains by minimizing a loss function combining tracking error and overshoot.

## Overview

This project implements a PID (Proportional-Integral-Derivative) controller from first principles, then automatically tunes its three gains (P, I, D) using gradient descent rather than manual tuning or classical methods (e.g. Ziegler–Nichols). A custom loss function penalizes both integrated squared error (ISE) and overshoot, and gradients are estimated numerically via finite differences, since the simulated system isn't differentiable in closed form. The tuned controller is then simulated and its response, error, and individual P/I/D contributions are plotted over time.

## Repository Contents

| File | Description |
|---|---|
| `pid.py` | Python implementation of a PID controller (`pidController` class) with anti-windup clamping on the integral term and output clamping to a fixed range. |
| `visualize.py` | Simulates a first-order system under PID control, defines the loss function, computes numerical gradients, runs gradient descent to tune P/I/D, then plots the final response. Also contains a commented-out brute-force grid-search baseline for comparison. |
| `main.cpp` | A C++ port of the same PID controller logic (standalone, single-loop simulation). |
| `main` | Compiled binary from `main.cpp` (build artifact). |

## Requirements

```
numpy
matplotlib
```

Install with:
```bash
pip install numpy matplotlib
```

The C++ version (`main.cpp`) requires only a standard C++ compiler (e.g. `g++`) with no external dependencies.

## Method

### 1. PID Controller (`pid.py`)
A standard PID controller computing:
- **P** — proportional to current error
- **I** — accumulated error over time, clamped to `[0, 200]` to prevent integral windup
- **D** — rate of change of error

The combined output is clamped to `[0, 200]` before being returned.

### 2. System Simulation (`simulate`)
Models a simple first-order plant: at each timestep, the measured value moves toward the controller's output proportionally to the timestep (`measured += (output - measured) * dt`), which stands in for a real physical process (e.g. motor speed, temperature, or fluid level).

### 3. Loss Function (`loss`)
```
loss = mean(error²) + 1.25 × sum(overshoot²)
```
Combines integrated squared error (tracking accuracy) with an overshoot penalty (weighted more heavily), discouraging gain combinations that oscillate past the setpoint.

### 4. Gradient Estimation (`gradients`)
Since the simulated system has no closed-form derivative with respect to P, I, D, gradients are estimated via forward finite differences (perturbing each gain by `eps = 1e-2` and measuring the resulting change in loss).

### 5. Gradient Descent Loop
Runs for 320 epochs with a fixed learning rate (`lr = 0.0001`), updating each gain via `gain -= lr * gradient`, then clamping:
- `P ∈ [0, 20]`
- `I ∈ [0, 5]`
- `D ∈ [0, 2]`

to keep the system stable (negative or unbounded gains would destabilize it). Loss is printed every 20 epochs.

### 6. Final Evaluation & Visualization
Re-simulates the system with the tuned gains and plots:
- Measured value vs. setpoint over time
- Error over time
- Individual P, I, and D contributions over time

## Usage

```bash
python visualize.py
```

This runs the full gradient descent tuning process, prints loss/gain progress every 20 epochs, and displays the final response plots.

To experiment with a different target setpoint or system dynamics, adjust `setpoint`, `steps`, or `time` (the timestep) at the top of `visualize.py`.

## Notes / Caveats

- **`main.cpp` has an uninitialized-variable bug**: `double integral = integral + ((error-prev_error) * time);` reads `integral` before it has ever been assigned (it's a local variable, not the class member), so the C++ integral term is computed from garbage/undefined memory rather than accumulating correctly. This is a bug worth fixing before relying on the C++ version — the Python `pid.py` version correctly uses `self.integral` and does not have this issue.
- The finite-difference gradient estimation makes each gradient step relatively expensive (4 full simulations per epoch: 1 base + 3 perturbed), so tuning time scales with `steps × epochs`.
- Gain clamping bounds (`P≤20, I≤5, D≤2`) are chosen empirically for this specific simulated system and loss function; they may need adjustment for different setpoints or plant dynamics.
- The commented-out brute-force section in `visualize.py` is left in as a reference/comparison baseline against the gradient descent approach, not part of the active tuning path.
