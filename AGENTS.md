# AGENTS.md - AI Agent Reference Guide

This file provides comprehensive guidance for AI agents (Claude, Gemini, GPT, etc.) when working with this codebase.

---

## Project Summary

**Autonomous Satellite Control System** using **Model Predictive Control (MPC)** for a satellite testbed simulation. Uses MuJoCo physics engine and Gurobi optimizer.

- **Master's Thesis Project** - University of Kentucky
- **Simulation Only** - Hardware control has been removed
- **Python 3.9-3.12** (NOT 3.13+)

---

## Quick Commands

```bash
# Run simulation
python3 run_simulation.py

# Generate visualizations from CSV
python3 visualize.py

# Run tests
pytest

# Run specific test
pytest tests/test_mpc_controller.py -v
```

---

## Project Structure

```
Satellite_3D_MuJoCo/
├── run_simulation.py           # MAIN ENTRY POINT
├── src/satellite_control/      # All source code
│   ├── config/                 # Configuration (CRITICAL)
│   │   ├── mpc_params.py       # MPC tuning parameters
│   │   ├── physics.py          # Mass, inertia, thruster config
│   │   ├── timing.py           # Timesteps, control rates
│   │   ├── obstacles.py        # Collision obstacles
│   │   └── satellite_config.py # Main config interface
│   ├── core/                   # Simulation engine
│   │   ├── simulation.py       # Main simulation loop
│   │   ├── mujoco_satellite.py # Physics wrapper
│   │   └── model.py            # Satellite physics model
│   ├── control/                # Control algorithms
│   │   ├── mpc.py              # MPC optimizer (Gurobi)
│   │   └── path_planning_manager.py
│   ├── mission/                # Mission management
│   │   ├── mission.py          # Mission definitions
│   │   └── mission_state_manager.py
│   ├── visualization/          # Rendering
│   │   └── visualize.py        # Post-process animations
│   └── utils/                  # Utilities
│       └── data_logger.py      # CSV logging
├── models/                     # MuJoCo XML models
├── Data/Simulation/            # Output data (CSV, MP4, plots)
├── tests/                      # Test suite
└── docs/                       # Documentation
```

---

## Configuration System

> [!IMPORTANT]
> **Never hardcode parameters.** All configuration lives in `src/satellite_control/config/`.

### Key Config Files

| File | Purpose | Key Parameters |
|------|---------|----------------|
| `mpc_params.py` | MPC tuning | `MPC_PREDICTION_HORIZON`, `Q_POSITION`, `R_THRUST` |
| `physics.py` | Physical constants | Mass, inertia, thruster forces/positions |
| `timing.py` | Timing | `CONTROL_DT`, simulation timestep |
| `obstacles.py` | Obstacles | Circular obstacles with safety radii |

### Accessing Config

```python
from satellite_control.config import SatelliteConfig

# Get physics parameters
params = SatelliteConfig.get_satellite_params()

# Get MPC parameters  
mpc_params = SatelliteConfig.get_mpc_params()

# Get timing
timing = SatelliteConfig.get_timing_params()
```

---

## MPC Controller Details

**Location:** `src/satellite_control/control/mpc.py`

### State Vector (6 DOF Planar)
```
[x, y, θ, vx, vy, ω]
 │  │  │   │   │   └── Angular velocity (rad/s)
 │  │  │   │   └────── Y velocity (m/s)
 │  │  │   └────────── X velocity (m/s)
 │  │  └────────────── Orientation angle (rad)
 │  └───────────────── Y position (m)
 └──────────────────── X position (m)
```

### Control Inputs
- 8 binary thrusters (on/off per timestep)
- PWM mode available (`MPC_TYPE = "PWM"`)

### Current Tuning (in `mpc_params.py`)
```python
MPC_PREDICTION_HORIZON = 65   # Steps to predict
MPC_CONTROL_HORIZON = 65      # Steps to optimize
MPC_SOLVER_TIME_LIMIT = 0.09  # 90ms max solve time

# Cost weights
Q_POSITION = 1000.0           # Position tracking
Q_VELOCITY = 1750.0           # Velocity damping
Q_ANGLE = 1000.0              # Angle tracking
Q_ANGULAR_VELOCITY = 1500.0   # Angular velocity damping
R_THRUST = 0.001              # Control effort penalty
```

### Tuning Guidelines

| Want to... | Adjust | Direction |
|------------|--------|-----------|
| Reduce overshoot | Increase `Q_VELOCITY` | ↑ |
| Tighter position tracking | Increase `Q_POSITION` | ↑ |
| Use less fuel | Increase `R_THRUST` | ↑ |
| Faster response | Decrease `Q_VELOCITY` | ↓ |
| Better planning | Increase `MPC_PREDICTION_HORIZON` | ↑ (slower solves) |

---

## Thruster Configuration

8 thrusters arranged around satellite perimeter:

```
        [1]     [2]
          ↑     ↑
    [8] ←  ┌───┐  → [3]
           │   │
    [7] ←  └───┘  → [4]
          ↓     ↓
        [6]     [5]
```

Defined in `config/physics.py` with:
- Position (x, y) relative to center
- Direction (angle in radians)
- Force magnitude (Newtons)

---

## Data Output

Each simulation run creates:
```
Data/Simulation/DD-MM-YYYY_HH-MM-SS/
├── physics_data.csv           # Main simulation data
├── control_data.csv           # Control inputs
├── simulation_terminal_log.csv
├── mission_summary.txt
├── Simulation_animation.mp4   # 2D animation
├── Simulation_mujoco.mp4      # 3D MuJoCo render
└── Plots/                     # Performance plots
```

---

## Common Tasks

### Modifying MPC Behavior
1. Edit `src/satellite_control/config/mpc_params.py`
2. Run simulation to test: `python3 run_simulation.py`
3. Check Data/Simulation/*/Plots for performance

### Adding a New Waypoint Mission
1. Modify `src/satellite_control/mission/mission.py`
2. Add waypoints in mission setup

### Debugging MPC Issues
1. Enable verbose: Set `VERBOSE_MPC = True` in `mpc_params.py`
2. Check solver time in terminal output
3. If solver times out, reduce `MPC_PREDICTION_HORIZON`

---

## Dependencies

| Package | Purpose | Notes |
|---------|---------|-------|
| `gurobipy` | MPC solver | **Requires free academic license** |
| `mujoco` | Physics engine | 3D simulation |
| `numpy`, `scipy` | Numerics | Core math |
| `matplotlib` | Visualization | Plots and animations |
| `ffmpeg` | Video | External install required |

### Gurobi License
- Free for academia: https://www.gurobi.com/academia/
- Place `gurobi.lic` in project root
- Verify: `python3 -c "import gurobipy; print('OK')"`

---

## Testing

```bash
# All tests
pytest

# With coverage
pytest --cov=src --cov-report=html

# Specific module
pytest tests/test_mpc_controller.py -v
```

---

## Key Documentation Files

| File | Read When... |
|------|--------------|
| `docs/ARCHITECTURE.md` | Understanding system design |
| `docs/CLAUDE.md` | Additional AI agent context |
| `MATHEMATICS.MD` | Control theory derivations |
| `docs/TROUBLESHOOTING.md` | Debugging issues |
| `docs/CSV_FORMAT.md` | Understanding data output |

---

## Critical Rules

1. **Python Version**: Use 3.9-3.12 only (NOT 3.13+)
2. **Config Changes**: Always modify files in `src/satellite_control/config/`, never hardcode
3. **Entry Point**: Use `python3 run_simulation.py` to run
4. **Data Output**: Check `Data/Simulation/` for results
5. **Gurobi**: Ensure license file exists before running MPC

---

## Recent Work Context

- **MPC Tuning**: Recent focus on reducing overshoot via Q_VELOCITY adjustments
- **PWM Mode**: Controller supports both binary and PWM thruster modes
- **Performance**: Typical solve time ~4-10ms with current parameters
- **Simulation Success**: Recent runs show target reached with <0.05m position error

---

*Last updated: 2025-12-15*
