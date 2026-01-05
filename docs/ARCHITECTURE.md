# Satellite Thruster Control System - Architecture Documentation

This document provides a complete file listing and description of the system architecture. For project overview and features, see [README](../README.md).

> **Simulation-only build:** Hardware control and telemetry paths have been removed in this version. The architecture below references the original components for context, but only the simulation pipeline (MuJoCo) is active.

---

## Directory Structure
```
mpc-air-bearing-satellite/
│
├── run_simulation.py                 # Main Entry Point
│
├── src/
│   └── satellite_control/            # Main Package
│       │
│       ├── core/                     # Core Simulation & Physics
│       │   ├── simulation.py         # Simulation Engine
│       │   ├── mujoco_satellite.py   # Physics Wrapper
│       │   ├── model.py              # Satellite Physics Model
│       │   ├── simulation_test_modes.py # Interactive Menu
│       │   └── exceptions.py         # Custom Exceptions
│       │
│       ├── control/                  # Control Algorithms
│       │   ├── mpc.py                # MPC Optimizer (Gurobi)
│       │   └── path_planning_manager.py # Obstacle Avoidance
│       │
│       ├── mission/                  # Mission Logic
│       │   ├── mission.py            # Mission Definition
│       │   ├── mission_state_manager.py # State Machine
│       │   └── mission_report_generator.py # Reporting
│       │
│       ├── visualization/            # Output & Rendering
│       │   ├── visualize.py          # Post-process Rendering
│       │   ├── simulation_visualization.py # Live View Logic
│       │   └── visualization_manager.py # Visualization Orchestrator
│       │
│       ├── utils/                    # Utilities
│       │   ├── data_logger.py        # Buffered CSV Logger
│       │   ├── logging_config.py     # Logging Setup
│       │   ├── navigation_utils.py   # Geometric Helpers
│       │   ├── mode_setup_manager.py # Setup Helpers
│       │   └── simulation_state_validator.py # Validation
│       │
│       └── config/                   # Configuration
│           ├── satellite_config.py   # Main Config Interface
│           ├── mpc_params.py         # Control Parameters
│           ├── physics.py            # Physical Constants
│           ├── timing.py             # Timing Parameters
│           ├── mission_state.py      # Runtime State
│           └── ... (other config modules)
│
├── docs/                             # Documentation
│   ├── ARCHITECTURE.md               # This file
│   └── ...
│
├── Data/                             # Output Directory
│   └── Simulation/                   # Logs, Videos, Reports
│
└── tests/                            # Test Suite
```

### Key Architectural Improvements
1. **Modular Package Structure**: All source code is encapsulated within `src/satellite_control`, separated into semantic subpackages (`core`, `control`, `mission`, `visualization`, `utils`).
2. **Performance Optimized MPC**: The MPC controller (`mpc.py`) now uses a **Rebuild-Every-Step** strategy with a **persistent Gurobi Environment**, reducing solve times to ~10ms.
3. **Memory Efficient Logging**: `data_logger.py` uses buffered writing to disk, preventing RAM exhaustion during long simulations.
4. **Decoupled Visualization**: Visualization is strictly post-process (reading from disk) or loose-coupled (live view), ensuring the physics loop is never blocked by rendering overhead.

---

## Component Descriptions

### Core (`src/satellite_control/core`)
| File | Purpose |
|------|---------|
| `simulation.py` | The heartbeat of the system. Manages the physics loop, calls the controller, updates the visualizer, and coordinates logging. |
| `mujoco_satellite.py` | Wrapper around the MuJoCo physics engine. Handles low-level force application and state retrieval. |
| `model.py` | Defines the satellite's physical properties (mass, inertia, thruster geometry) for use by the controller and simulator. |

### Control (`src/satellite_control/control`)
| File | Purpose |
|------|---------|
| `mpc.py` | **The Brain.** Implements a Linearized Model Predictive Controller using Gurobi. Solves a QP/MIQP at every timestep to compute optimal thruster firings. |
| `path_planning_manager.py` | Generates safe waypoints to navigate around known obstacles. |

### Mission (`src/satellite_control/mission`)
| File | Purpose |
|------|---------|
| `mission.py` | Defines high-level mission profiles (Waypoint Navigation, Shape Following). |
| `mission_state_manager.py` | Tracks progress through the mission (e.g., "Have we reached Waypoint A?"). |
| `mission_report_generator.py` | Analyzes mission performance (accuracy, stability) and generates summary reports. |

### Visualization (`src/satellite_control/visualization`)
| File | Purpose |
|------|---------|
| `visualize.py` | Generates high-quality MP4 animations and Matplotlib plots from CSV data *after* the simulation. |
| `simulation_visualization.py` | Handles the immediate, lightweight visual feedback during the simulation run. |

### Configuration (`src/satellite_control/config`)
Centralized configuration using dataclasses. `satellite_config.py` acts as the main entry point to access settings for physics, MPC, timing, and mission parameters.

---

## Data Flow Architecture

```mermaid
graph TD
    User[User Input] -->|Configures| Mission[Mission Manager]
    Mission -->|Sets Targets| Sim[Simulation Loop]
    
    subgraph "Core Simulation Loop (50Hz+)"
        Sim -->|Get State| Physics[MuJoCo Physics]
        Physics -->|State (x, v)| MPC[MPC Controller]
        MPC -->|Solve Optimization| MPC
        MPC -->|Thruster Commands| Physics
        Physics -->|Apply Forces| Physics
    end
    
    Physics -->|Log State| Logger[Buffered Data Logger]
    Logger -->|Write Buffer| Disk[(CSV on Disk)]
    
    subgraph "Post-Process"
        Disk -->|Read Data| Vis[Visualization Engine]
        Vis -->|Render| Video[MP4 Animation]
        Vis -->|Plot| Plots[Performance Plots]
        Vis -->|Analyze| Report[Mission Summary]
    end
```

---

## Key Workflows

### Running a Simulation
1. **Launch**: User runs `python3 run_simulation.py`.
2. **Setup**: `Simulation` initializes. `SatelliteMPC` sets up the persistent Gurobi environment.
3. **Loop**:
   - **Step 1**: Retrieve current state from MuJoCo.
   - **Step 2**: `MissionStateManager` updates the current target based on progress.
   - **Step 3**: `SatelliteMPC` linearizes dynamics and solves the optimal control problem (~10ms).
   - **Step 4**: Thruster commands are applied to the physics engine.
   - **Step 5**: State and controls are buffered in `DataLogger`.
4. **Completion**:
   - `DataLogger` flushes remaining data to `simulation_data.csv`.
   - `MissionReportGenerator` creates `mission_summary.txt`.
   - `visualize.py` is invoked to create `Simulation_animation.mp4` and plots from the CSV data.
