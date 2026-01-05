# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

This is an **autonomous satellite control system** using **Model Predictive Control (MPC)** for a satellite testbed on a 6×6 meter air-bearing table. The system includes both physics-based simulation and real hardware control using 8 compressed air thrusters.

**Master's thesis project** from University of Kentucky - designed as a reference implementation for MPC research and small satellite testing.

## Essential Commands

### Running the System

```bash
# Simulation (virtual satellite with physics-based dynamics)
python3 simulation.py

# Generate visualizations from existing CSV data
python3 visualize.py

# Compare simulation vs saved data
python3 comparison.py
```

### Development & Testing

```bash
# Run all tests
pytest

# Run specific test file
pytest tests/test_mpc_controller.py

# Run with coverage report
pytest --cov=. --cov-report=html

# Run single test
pytest tests/test_model.py::test_physics_conservation -v
```

### Setup & Installation

```bash
# Install dependencies (Python 3.9-3.12 only, NOT 3.13+)
pip install -r requirements.txt

# Gurobi license required (free academic license)
# Place gurobi.lic file in project root
# Get license: https://www.gurobi.com/academia/academic-program-and-licenses/

# Verify Gurobi installation
python3 -c "import gurobipy; print('Gurobi OK')"
```

## Architecture Overview

### Dual-Mode Design

The system operates in two distinct modes using **identical core control logic**:

1. **Simulation Mode** (`simulation.py`)
   - Physics-based virtual satellite (`SatelliteThrusterTester`)
   - Ground truth state from integrator
   - Perfect pose with optional OptiTrack-like noise
   - 50 Hz dynamics with valve delays and ramp-up/down
   - No external hardware required

2. **Simulation Mode** (`simulation.py`)
   - Physics-based virtual satellite
   - Ground truth state from integrator
   - Perfect pose with optional noise
   - 50 Hz dynamics with valve delays
   - No external hardware required

**Key**: The system uses `mpc.py` controller and `mission.py` logic. Only the state source and command execution differ from the legacy hardware implementation.

### Control Flow

```
User Input (mission.py, test mode menus)
    ↓
Entry Point (simulation.py)
    ↓
Mission State Manager (mission_state_manager.py + path_planning_manager.py)
    ↓
MPC Optimization (mpc.py - linearized MIQP solver)
    ↓
Execution Layer
    └─ Simulation: SatelliteThrusterTester (virtual physics)
    ↓
Data Collection & Visualization
    ├─ data_logger.py (CSV export - 45 columns)
    └─ visualize.py (MP4 animations + performance plots)
```

### Configuration System

All parameters live in the `config/` package as dataclasses:

- `physics.py` - Mass, inertia, thruster positions/forces/directions, drag coefficients
- `mpc_params.py` - Prediction horizon, control horizon, cost weights (Q_pos, Q_vel, R_thrust, R_switch), constraints, solver time limit
- `timing.py` - Simulation timestep (50 Hz), control rate, stabilization delays
- `mission_state.py` - Runtime mission state (waypoints, targets, phase)
- `obstacles.py` - Circular obstacle definitions with safety radii
- `constants.py` - Application-wide constants

**Access pattern**:
```python
from config import SatelliteConfig
params = SatelliteConfig.get_satellite_params()
mpc_params = SatelliteConfig.get_mpc_params()
# OR use structured config:
from config import build_structured_config
config = build_structured_config()
mass = config.physics.mass
```

**Never hardcode parameters** - always import from `config/`.

### Core Components

**MPC Controller** (`mpc.py`):
- Gurobi-based MIQP solver with warm starting
- Linearized dynamics around current state
- 8 binary thruster variables per timestep
- Prediction horizon N=15, control horizon M=10 (configurable)
- Quadratic cost function (L2 norm) with switching penalties
- Collision avoidance constraints for circular obstacles
- Typical solve time: <100ms

**Mission Management** (`mission.py`, `mission_state_manager.py`):
- Waypoint navigation: moves sequentially through list of (x, y) positions
- Shape following: circle, rectangle, triangle, hexagon, custom DXF paths
- Path planning: obstacle avoidance via intermediate waypoint insertion (`path_planning_manager.py`)
- DXF support: load custom shapes from DXF files (`DXF/` directory)

**Data Logging** (`data_logger.py`):
- 45-column CSV format (identical for sim and hardware)
- Categories: Timing, Telemetry, Current State, Target State, Tracking Error, MPC Performance, Commands, Loop Performance
- See `CSV_FORMAT.md` for complete column specification
- Output: `Data/Simulation/` or `Data/Real_Test/`

**Visualization** (`visualize.py`, `simulation_visualization.py`):
- MP4 animations of satellite trajectory with thrust vectors
- Performance plots: position tracking, velocity, orientation, errors
- Automatically runs after each mission
- Can be manually invoked to regenerate from CSV data

## Working with This Codebase

### Modifying Parameters

1. Find the relevant config file in `config/` (physics, mpc_params, timing, etc.)
2. Update the parameter value (include units in comments)
3. Changes automatically propagate to both simulation and hardware modes
4. Run tests to verify: `pytest tests/test_config.py`

Example:
```python
# config/mpc_params.py
MPC_PREDICTION_HORIZON = 20  # Increase from 15 for better planning
MPC_SOLVER_TIME_LIMIT = 0.05  # seconds (increase if solver times out)
Q_POS = 10.0  # Position tracking weight (higher = tighter tracking)
R_THRUST = 0.1  # Control effort penalty (higher = less thruster usage)
```

### Adding a New Mission Type

1. Define mission configuration in `mission.py`
2. Add target computation logic (if dynamic trajectory)
3. Update `simulation.py` and `real.py` to handle new mission type
4. Add visualization support in `visualize.py`
5. Write tests in `tests/test_integration_missions.py`
6. Update mode selection menus in `simulation_test_modes.py` and `real_test_modes.py`

### Testing Strategy

- **Unit tests**: Individual modules (config, model, mpc, navigation utils)
- **Integration tests**: Full mission workflows, component interactions
- **Hardware tests**: Mark with `@pytest.mark.hardware` (requires physical setup)
- **Coverage goal**: >80% overall, >95% for critical paths (MPC, physics)

Run tests before committing:
```bash
pytest --cov=. --cov-fail-under=80
```

### Debugging MPC Issues

If MPC solver is slow or failing:
1. Check `MPC_SOLVER_TIME_LIMIT` in `config/mpc_params.py` (increase if needed)
2. Reduce `MPC_PREDICTION_HORIZON` for faster solves
3. Check Gurobi license is valid: `python3 -c "import gurobipy; print('OK')"`
4. Enable detailed logging in `mpc.py` to see solve statistics
5. Verify state is not at singularity (very high velocities, etc.)

### Hardware Interface Notes

**Serial Communication** (`satellite_hardware_interface.py`):
- Update `SERIAL_PORT` in `config/constants.py` for your system
- Commands format: 8 binary values (0=off, 1=on) sent as string
- Baud rate: 115200

**Motion Capture** (`telemetry_client.py`):
- Requires OptiTrack Motive software running
- HTTP polling from `Motive/motive_data_server.py`
- Data format: position (x, y, z), orientation (quaternion)
- Polling rate: ~120 Hz

**Thruster Calibration**:
- See `THRUSTER_CALIBRATION.md` for detailed procedure
- Run `Thruster_Test/thrust_calibration.py` to measure actual forces
- Updates `config/physics.py` with calibrated values per thruster

## Common Patterns & Best Practices

### Code Style
- Follow PEP 8 (use `black .` for auto-formatting)
- Type hints on all functions
- Google-style docstrings
- Line length: 88 characters (Black default)
- Import order: stdlib, third-party, local

### Git Workflow
This is a **read-only reference implementation** - pull requests not accepted.
- Fork for your own modifications
- Report bugs via GitHub issues
- See `CONTRIBUTING.md` for details

### File Organization
- Main entry points: root directory (`simulation.py`, `real.py`, etc.)
- Core logic: root directory (`mpc.py`, `mission.py`, `model.py`)
- Configuration: `config/` package
- Tests: `tests/` directory
- Data output: `Data/Simulation/` and `Data/Real_Test/`
- Documentation: Markdown files in root

## Key Algorithms & Physics

### MPC Formulation
- State vector: `[x, y, θ, vx, vy, ω]` (6 DOF planar motion)
- Control inputs: 8 binary thruster on/off commands
- Dynamics: Linearized A, B matrices around current state
- Objective: Minimize tracking error + control effort + switching
- Constraints: Velocity limits, obstacle avoidance (circular), binary thruster

### Thruster Configuration
- 8 thrusters arranged around satellite perimeter
- Each thruster: position (x, y), direction (angle), force magnitude
- Force/torque calculations in `model.py`
- Individual calibration per thruster (variation in real hardware)

### State Estimation
- Simulation: Ground truth from integrator
- Hardware: OptiTrack 6-DOF pose, numerical differentiation for velocities
- Noise handling: `simulation_state_validator.py` adds realistic OptiTrack noise

## Important Files Reference

**Must Read**:
- `ARCHITECTURE.md` - Complete system architecture and file listing
- `DEVELOPMENT_GUIDE.md` - How to extend and modify the code
- `README.md` - Project overview and quick start

**Hardware Operation**:
- `HARDWARE_TEST_PROCEDURE.md` - Safety checks, calibration, testing
- `THRUSTER_CALIBRATION.md` - Thruster force calibration procedure

**Testing & Validation**:
- `TESTING_GUIDE.md` - Comprehensive test documentation
- `SIMULATION_TESTING_GUIDE.md` - Simulation-specific testing
- `CSV_FORMAT.md` - Data logging format (45 columns)

**Troubleshooting**:
- `TROUBLESHOOTING.md` - Common issues and solutions
- `LESSONS_LEARNED.md` - Development insights and gotchas

## Python Version & Dependencies

**CRITICAL**: Requires Python 3.9, 3.10, 3.11, or 3.12
- Python 3.13+ NOT supported (dependency compatibility)
- Check version: `python3 --version`

**Key Dependencies**:
- `gurobipy>=11.0.0` - MPC optimization (requires free academic license)
- `numpy>=1.21.0`, `scipy>=1.7.0` - Numerical computing
- `matplotlib>=3.4.0` - Visualization and animation
- `mujoco>=3.1.3` - 3D physics simulation

## Data Flow & Outputs

Each run produces:
1. **CSV data file** - 45 columns of timestep data (`simulation_data.csv` or `real_test_data.csv`)
2. **Terminal log** - Human-readable status messages (`simulation_terminal_log.csv`)
3. **MP4 animation** - Satellite trajectory with thrust vectors
4. **Performance plots** - Position, velocity, orientation, tracking errors (PNG files)
5. **Mission report** - Text summary with statistics

All outputs go to `Data/Simulation/` or `Data/Real_Test/` with timestamp-based directories.

## Physics Engine: MuJoCo

**Current**: MuJoCo physics engine (`mujoco_satellite.py`)
- Industry-standard physics with Euler/RK4 integration options
- Accurate constraint enforcement (planar motion)
- Built-in collision detection
- 3D visualization capabilities
- Validated by thousands of robotics researchers

**Implementation**:
- Model file: `models/satellite_planar.xml` - 2D planar satellite with exact mass/inertia
- Wrapper: `mujoco_satellite.py` - Translates MPC commands to MuJoCo forces
- Physics: 100% handled by MuJoCo's `mj_step()` function

**Legacy Code** (archived in `archive/legacy_physics/`):
- Old custom Python physics engine available for reference
- See `PHYSICS_COMPARISON.md` for detailed comparison
- Can be restored if needed, but MuJoCo is recommended

## Additional Notes

- This codebase uses a **structured configuration system** - access via `SatelliteConfig` or `build_structured_config()`
- The MPC controller is **optimized for real-time performance** with warm starting and efficient constraint handling
- Both simulation and hardware use **identical 45-column CSV format** for easy comparison
- The system supports **collision avoidance** via circular obstacles defined in `config/obstacles.py`
- **FFmpeg** required for animation generation (install via package manager)
- For **macOS**: FFmpeg typically at `/opt/homebrew/bin/ffmpeg`
- For **Windows**: Update `FFMPEG_PATH_WINDOWS` in `config/constants.py`
