# Simulation Loop Architecture

This document visualizes the main execution loop of the satellite simulation (`simulation.py`). It orchestrates mission logic, Model Predictive Control (MPC), and MuJoCo physics stepping.

## High-Level Control Flow

```mermaid
flowchart TD
    Init([Initialization]) --> Loop{"Simulation Running?"}
    
    subgraph Main_Loop ["Main Loop (simulation.py)"]
        direction TB
        Loop -- Yes --> MissionLogic["1. Mission Logic Update"]
        MissionLogic --> ControlCheck{"Control Interval?<br/>(60 ms)"}
        
        subgraph MPC_Cycle ["2. Control Cycle (MPC)"]
            ControlCheck -- Yes --> GetState["Get State from MuJoCo"]
            GetState --> AddNoise["Add Sensor Noise<br/>(If Realistic Physics)"]
            AddNoise --> SolveMPC["Solve MPC Optimization<br/>(Gurobi)"]
            SolveMPC --> QueueCmds["Queue Thruster Commands<br/>(With Delays)"]
        end
        
        ControlCheck -- No --> ProcCmds["Process Command Queue"]
        QueueCmds --> ProcCmds
        
        subgraph Physics_Step ["3. Physics & Actuation"]
            ProcCmds --> ApplyForce["Apply Forces to Model"]
            ApplyForce --> StepPhysics["Step MuJoCo Physics<br/>(dt = 20 ms)"]
        end
        
        StepPhysics --> LogData["4. Log Data (CSV)"]
        LogData --> UpdateVis["5. Update Visualization"]
    end
    
    UpdateVis --> Loop
    Loop -- No --> SaveData["Save Data & Generate Plots"]
    SaveData --> Finish([End])
```

## Detailed Component Interaction

### 1. Mission Logic
Determines the **Target State** for the controller based on the selected mission mode.
- **Point-to-Point**: Target is a static coordinate.
- **Waypoint**: Target changes sequentially when the previous one is reached.
- **Shape Following**: Target moves dynamically along a path (circle, square, etc).

### 2. Control Cycle (MPC)
Runs at a slower rate (typically 16.6 Hz / 60ms) than the physics engine.
- **Input**: Current noisy state estimate + Target state.
- **Computation**: Solves a Mixed-Integer Programming (MIP) problem to minimize error.
- **Output**: Optimal thruster firings (Binary On/Off) for the prediction horizon.

### 3. Physics & Actuation
Runs at the physics timestep (typically 50 Hz / 20ms).
- **Command Queue**: Simulates hardware delays (Valve Delay + Ramp-up time).
- **MuJoCo Step**: Integrates dynamics considering:
  - Thruster forces
  - Gravity (if enabled)
  - Collision checks
  - External disturbances

### 4. Visualization
- Updates the live matplotlib or MuJoCo viewer.
- Auto-generates summary plots and MP4 animations after the simulation ends.
