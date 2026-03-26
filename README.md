# Satellite Thruster Control System

[![Python 3.9-3.12](https://img.shields.io/badge/python-3.9--3.12-blue.svg)](https://www.python.org/downloads/)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

Reference implementation for satellite thruster control research using Model
Predictive Control (MPC) and MuJoCo-based simulation.

This public repository is maintained as a stable academic/reference release.
Forks and downstream adaptations are encouraged. The canonical repository does
not accept pull requests.

![Rendered satellite system](images/satellite.jpg)

## What This Repository Contains

- MuJoCo-based 2D simulation of an air-bearing satellite testbed
- Binary and PWM MPC controllers for 8-thruster control
- Mission workflows for point-to-point and path-following scenarios
- Analysis, logging, and visualization tooling for simulation runs

Hardware control and telemetry paths have been removed from this public build.

## Quick Start

### Base install

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install --upgrade pip
pip install -e .
```

### Optional solver-backed simulation support

The repository can be installed without Gurobi, but running MPC simulation
requires the optional solver dependency and your own valid Gurobi license.

```bash
pip install -e ".[gurobi]"
```

Provide your license through either:

- `GRB_LICENSE_FILE=/path/to/gurobi.lic`
- an untracked `gurobi.lic` file in the repository root

### Run the simulation

```bash
satellite-sim run
```

You can also use:

```bash
python3 run_simulation.py
```

## Console Entry Points

- `satellite-sim`: interactive simulation CLI
- `satellite-visualize`: generate plots and animations from saved runs
- `satellite-test`: Monte Carlo test runner

## Documentation

- [Architecture](docs/ARCHITECTURE.md)
- [Development Guide](docs/DEVELOPMENT_GUIDE.md)
- [Testing Guide](docs/TESTING_GUIDE.md)
- [Simulation Testing Guide](docs/SIMULATION_TESTING_GUIDE.md)
- [Troubleshooting](docs/TROUBLESHOOTING.md)
- [Mission Architecture](docs/MISSION_ARCHITECTURE.md)
- [Mathematics Notes](MATHEMATICS.MD)
- [Thesis Notes](docs/thesis.md)

## Public Repository Policy

- The canonical repository is a reference implementation, not an open PR queue.
- Use [GitHub Issues](https://github.com/AevarOfjord/Satellite_2D_Binary-PWM/issues)
  for reproducible bugs and documentation problems.
- See [CONTRIBUTING.md](CONTRIBUTING.md) for the contribution policy.
- See [SECURITY.md](SECURITY.md) for secret-handling guidance.

## Credits

**Author**: Aevar Amundinusarson Oefjoerd

**Advisors**:

- Dr. Poonawala
- Dr. Seigler

**Institution**: University of Kentucky, Department of Mechanical Engineering

## Repository Links

- Repository:
  `https://github.com/AevarOfjord/Satellite_2D_Binary-PWM`
- Issues:
  `https://github.com/AevarOfjord/Satellite_2D_Binary-PWM/issues`
