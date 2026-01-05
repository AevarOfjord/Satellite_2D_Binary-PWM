# MuJoCo Visualization Guide

## Overview

The satellite simulation now uses **MuJoCo's native 3D viewer** for real-time visualization during simulation, while keeping **matplotlib for performance plots** after simulation completion.

This provides:
- **Much faster** real-time visualization (native OpenGL vs matplotlib animation)
- **Interactive 3D view** with mouse/keyboard controls
- **Better physics visualization** with MuJoCo's rendering engine
- **Performance plots** still generated via matplotlib after simulation

## Quick Start

### Run with MuJoCo Viewer (Default)

```bash
python3 simulation.py
```

The system will:
1. Launch MuJoCo's 3D viewer for real-time simulation
2. After completion, generate matplotlib performance plots
3. Create MP4 animation from logged data (separate from live view)

### Fallback to Matplotlib (if needed)

If MuJoCo viewer is not available (headless server, macOS without `mjpython`), the system automatically falls back to matplotlib visualization.

To explicitly use matplotlib:

```python
from simulation import SatelliteMPCLinearizedSimulation

sim = SatelliteMPCLinearizedSimulation(
    use_mujoco_viewer=False  # Force matplotlib
)
sim.run()
```

## Platform-Specific Notes

### macOS

MuJoCo's passive viewer requires `mjpython` (MuJoCo's Python interpreter with proper OpenGL context):

```bash
# Download mjpython from https://github.com/google-deepmind/mujoco/releases
# Then run:
mjpython simulation.py
```

**Or** use the automatic fallback to matplotlib:

```bash
python3 simulation.py  # Will auto-fallback to matplotlib if mjpython not available
```

### Linux/Windows

Standard Python should work:

```bash
python3 simulation.py  # MuJoCo viewer should launch
```

## Viewer Controls

When MuJoCo viewer is active:

- **Mouse**: Rotate/pan/zoom camera
- **Scroll**: Zoom in/out
- **Double-click**: Select bodies
- **Right-click**: Context menu
- **Tab**: Show/hide menu

The camera is configured for top-down view of the planar satellite motion.

## Visualization Workflow

1. **Real-time (during simulation)**:
   - MuJoCo viewer shows live 3D physics
   - OR matplotlib animation (fallback mode)

2. **Post-simulation (after completion)**:
   - CSV data logged throughout simulation
   - Matplotlib generates performance plots:
     - Position/angle tracking errors
     - Velocity profiles
     - Thruster usage over time
     - Control effort analysis
   - MP4 animation created from CSV data (via `visualize.py`)

## Architecture

### mujoco_satellite.py

- `use_mujoco_viewer=True` (default): Launch MuJoCo viewer
- `use_mujoco_viewer=False`: Use matplotlib axes (legacy)
- Automatic fallback if viewer initialization fails

### simulation.py

- When `use_mujoco_viewer=True`:
  - Skips matplotlib FuncAnimation (redundant with MuJoCo viewer)
  - MuJoCo viewer updates via `viewer.sync()` each physics step
  - Still generates all matplotlib plots post-simulation
- When `use_mujoco_viewer=False`:
  - Uses traditional matplotlib FuncAnimation
  - Same behavior as before

### Performance Plots (Always matplotlib)

These are ALWAYS generated via matplotlib after simulation:
- Error plots (position, angle)
- State history plots
- Control effort analysis
- Thruster usage heatmaps

Controlled by `visualize.py` / `UnifiedVisualizationGenerator`.

## Troubleshooting

### MuJoCo viewer doesn't launch

**Symptom**: "Warning: Could not launch MuJoCo viewer"

**Solutions**:
1. **macOS**: Use `mjpython simulation.py` instead of `python3`
2. **No display**: System will auto-fallback to matplotlib
3. **Force matplotlib**: Pass `use_mujoco_viewer=False` to simulation

### Viewer launches but no satellite visible

**Check**:
- Camera position: Default is top-down view at (0, 0, 0.145)
- Zoom out: Mouse scroll or increase `cam.distance`
- Check console for physics warnings

### Want matplotlib animation during simulation

```python
sim = SatelliteMPCLinearizedSimulation(use_mujoco_viewer=False)
sim.run()
```

This uses the old matplotlib FuncAnimation behavior.

## Benefits Summary

| Aspect | MuJoCo Viewer | Matplotlib |
|--------|--------------|------------|
| **Real-time speed** | Very fast (native OpenGL) | Slower (Python loops) |
| **Interactivity** | Full 3D controls | 2D fixed view |
| **Physics accuracy** | Native MuJoCo rendering | Approximated drawing |
| **Performance plots** | Not applicable | ✓ Always generated |
| **Headless servers** | Requires display | Works headless |
| **macOS** | Requires mjpython | Works with python3 |

## Files Modified

- `mujoco_satellite.py`: Added MuJoCo viewer support with `launch_passive()`
- `simulation.py`: Added `use_mujoco_viewer` parameter, skip FuncAnimation when using MuJoCo
- Performance plot generation unchanged (still uses matplotlib)

---

**Bottom line**: MuJoCo viewer provides much better real-time visualization, while matplotlib still handles all performance plots and post-simulation analysis.
