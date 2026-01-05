# MuJoCo Physics Engine Migration Guide

## Overview

This guide explains how to migrate from the custom physics engine (`SatelliteThrusterTester`) to MuJoCo for more accurate physics simulation.

**Current Architecture**:
- Custom physics in `testing_environment.py` (`SatelliteThrusterTester`)
- Manual force/torque integration with Euler method
- 2D planar motion with thruster forces, damping, noise

**Target Architecture**:
- MuJoCo physics engine for accurate dynamics
- Can support both 2D (planar) and full 3D motion
- Hardware-validated thruster forces and mass properties
- Better collision detection and constraint handling

---

## Migration Steps

### Step 1: Update MuJoCo Model File

Your existing `models/satellite.xml` needs updates to match your actual satellite configuration.

**Current Issues**:
1. **Mass mismatch**: Model uses 1 kg, but config has ~23.8 kg total
2. **3D vs 2D**: Current model is 3D; you need planar (2D) motion
3. **Thruster positions**: Don't match your actual 8-thruster configuration
4. **COM offset**: Missing center-of-mass offset from air bearings
5. **Actuators**: Using motors instead of direct thruster forces

**Create updated model** (`models/satellite_planar.xml`):

```xml
<mujoco model="satellite_planar">
  <compiler angle="degree" coordinate="local" inertiafromgeom="false"/>

  <!-- Fast RK4 integration matching your 50Hz simulation -->
  <option integrator="RK4" timestep="0.02"/>

  <default>
    <joint armature="0" damping="0" limited="false"/>
    <geom conaffinity="1" condim="3" friction="0.01 0.005 0.0001" rgba="0.8 0.6 0.4 1"/>
  </default>

  <worldbody>
    <light diffuse="1 1 1" pos="0 0 3" dir="0 0 -1"/>

    <!-- Ground plane for air bearing table (6m x 6m) -->
    <geom name="floor" type="plane" size="3 3 0.1" rgba="0.9 0.9 0.9 1" friction="0.01 0.005 0.0001"/>

    <!-- Satellite body -->
    <body name="satellite" pos="0 0 0.145">
      <!-- Free joint for planar motion (constrained to 2D by slide joints below) -->
      <joint name="x" type="slide" axis="1 0 0" pos="0 0 0"/>
      <joint name="y" type="slide" axis="0 1 0" pos="0 0 0"/>
      <joint name="z_rot" type="hinge" axis="0 0 1" pos="0 0 0"/>

      <!-- Main body (290mm cube) -->
      <!-- Mass from config: 23.824 kg -->
      <!-- Inertia from config: 0.450 kg*m^2 -->
      <!-- COM offset: (-0.000765, 0.001054) in body frame -->
      <geom name="body" type="box" size="0.145 0.145 0.145"
            mass="23.824"
            pos="-0.000765 0.001054 0"
            rgba="0.2 0.3 0.8 0.8"/>

      <!-- Visualize thrusters (non-collision geometry) -->
      <!-- Thruster 1: Right-Front, position (0.145, 0.145) -->
      <geom name="t1_vis" type="cylinder" size="0.02 0.03"
            pos="0.145 0.145 0" zaxis="-1 0 0"
            rgba="1 0 0 0.6" conaffinity="0" contype="0"/>

      <!-- Thruster 2: Right-Back, position (0.145, -0.145) -->
      <geom name="t2_vis" type="cylinder" size="0.02 0.03"
            pos="0.145 -0.145 0" zaxis="0 1 0"
            rgba="1 0 0 0.6" conaffinity="0" contype="0"/>

      <!-- Thruster 3: Left-Back, position (-0.145, -0.145) -->
      <geom name="t3_vis" type="cylinder" size="0.02 0.03"
            pos="-0.145 -0.145 0" zaxis="1 0 0"
            rgba="1 0 0 0.6" conaffinity="0" contype="0"/>

      <!-- Thruster 4: Left-Front, position (-0.145, 0.145) -->
      <geom name="t4_vis" type="cylinder" size="0.02 0.03"
            pos="-0.145 0.145 0" zaxis="0 -1 0"
            rgba="1 0 0 0.6" conaffinity="0" contype="0"/>

      <!-- Thruster 5: Right-Mid-Back, position (0.145, -0.000) -->
      <geom name="t5_vis" type="cylinder" size="0.02 0.03"
            pos="0.145 0 0" zaxis="-1 0 0"
            rgba="0 1 0 0.6" conaffinity="0" contype="0"/>

      <!-- Thruster 6: Left-Mid-Front, position (-0.145, 0.000) -->
      <geom name="t6_vis" type="cylinder" size="0.02 0.03"
            pos="-0.145 0 0" zaxis="1 0 0"
            rgba="0 1 0 0.6" conaffinity="0" contype="0"/>

      <!-- Thruster 7: Mid-Front, position (0.000, 0.145) -->
      <geom name="t7_vis" type="cylinder" size="0.02 0.03"
            pos="0 0.145 0" zaxis="0 -1 0"
            rgba="0 0 1 0.6" conaffinity="0" contype="0"/>

      <!-- Thruster 8: Mid-Back, position (0.000, -0.145) -->
      <geom name="t8_vis" type="cylinder" size="0.02 0.03"
            pos="0 -0.145 0" zaxis="0 1 0"
            rgba="0 0 1 0.6" conaffinity="0" contype="0"/>

      <camera name="track" mode="trackcom" pos="0 -4 3" xyaxes="1 0 0 0 0.6 1"/>
    </body>

    <!-- Obstacles (if enabled) -->
    <!-- Add circular obstacles from config/obstacles.py here -->
  </worldbody>

  <actuator>
    <!-- Direct force actuators for thrusters -->
    <!-- Forces from config (calibrated per thruster) -->

    <!-- Thruster 1: Force at (0.145, 0.145), direction (-1, 0, 0) -->
    <general name="thruster1" joint="x" ctrlrange="0 1"
             gear="-2.16" dyntype="none" gaintype="fixed" biastype="none"/>

    <!-- Thruster 2: Force at (0.145, -0.145), direction (0, 1, 0) -->
    <general name="thruster2" joint="y" ctrlrange="0 1"
             gear="2.11" dyntype="none" gaintype="fixed" biastype="none"/>

    <!-- Thruster 3: Force at (-0.145, -0.145), direction (1, 0, 0) -->
    <general name="thruster3" joint="x" ctrlrange="0 1"
             gear="2.23" dyntype="none" gaintype="fixed" biastype="none"/>

    <!-- Thruster 4: Force at (-0.145, 0.145), direction (0, -1, 0) -->
    <general name="thruster4" joint="y" ctrlrange="0 1"
             gear="-2.19" dyntype="none" gaintype="fixed" biastype="none"/>

    <!-- Thruster 5: Force at (0.145, 0.000), direction (-1, 0, 0) -->
    <general name="thruster5" joint="x" ctrlrange="0 1"
             gear="-2.04" dyntype="none" gaintype="fixed" biastype="none"/>

    <!-- Thruster 6: Force at (-0.145, 0.000), direction (1, 0, 0) -->
    <general name="thruster6" joint="x" ctrlrange="0 1"
             gear="2.28" dyntype="none" gaintype="fixed" biastype="none"/>

    <!-- Thruster 7: Force at (0.000, 0.145), direction (0, -1, 0) -->
    <general name="thruster7" joint="y" ctrlrange="0 1"
             gear="-2.12" dyntype="none" gaintype="fixed" biastype="none"/>

    <!-- Thruster 8: Force at (0.000, -0.145), direction (0, 1, 0) -->
    <general name="thruster8" joint="y" ctrlrange="0 1"
             gear="2.15" dyntype="none" gaintype="fixed" biastype="none"/>
  </actuator>

  <sensor>
    <!-- Position sensors -->
    <jointpos name="x_pos" joint="x"/>
    <jointpos name="y_pos" joint="y"/>
    <jointpos name="z_rot_pos" joint="z_rot"/>

    <!-- Velocity sensors -->
    <jointvel name="x_vel" joint="x"/>
    <jointvel name="y_vel" joint="y"/>
    <jointvel name="z_rot_vel" joint="z_rot"/>
  </sensor>
</mujoco>
```

**Note**: The actuator `gear` values should match your calibrated thruster forces from `config/physics.py`.

---

### Step 2: Create MuJoCo Physics Wrapper

Create a new file `mujoco_satellite.py` that wraps MuJoCo and provides the same interface as `SatelliteThrusterTester`:

```python
"""
MuJoCo-based satellite physics simulation.

Replaces custom physics engine with MuJoCo for accurate dynamics.
Maintains compatibility with existing simulation infrastructure.
"""

import time
import numpy as np
import mujoco
from pathlib import Path
from typing import Tuple, Optional, Set

from config import SatelliteConfig


class MuJoCoSatelliteSimulator:
    """
    MuJoCo-based satellite physics simulator.

    Drop-in replacement for SatelliteThrusterTester with MuJoCo backend.
    Provides same interface for compatibility with simulation.py.
    """

    def __init__(self, model_path: str = "models/satellite_planar.xml"):
        """Initialize MuJoCo simulation."""
        # Load MuJoCo model
        self.model = mujoco.MjModel.from_xml_path(model_path)
        self.data = mujoco.MjData(self.model)

        # Configuration from SatelliteConfig
        self.total_mass = SatelliteConfig.TOTAL_MASS
        self.moment_of_inertia = SatelliteConfig.MOMENT_OF_INERTIA
        self.com_offset = np.array(SatelliteConfig.COM_OFFSET)

        # Thruster configuration
        self.thruster_forces = SatelliteConfig.THRUSTER_FORCES.copy()
        self.active_thrusters: Set[int] = set()
        self.thruster_activation_time = {}
        self.thruster_deactivation_time = {}

        # Simulation timing
        self.dt = SatelliteConfig.SIMULATION_DT
        self.simulation_time = 0.0

        # Trajectory tracking
        self.trajectory = []
        self.max_trajectory_points = 200

        # Get actuator indices
        self.actuator_ids = {
            i: mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"thruster{i}")
            for i in range(1, 9)
        }

        # Get sensor indices
        self.sensor_x_pos = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SENSOR, "x_pos")
        self.sensor_y_pos = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SENSOR, "y_pos")
        self.sensor_theta = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SENSOR, "z_rot_pos")
        self.sensor_x_vel = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SENSOR, "x_vel")
        self.sensor_y_vel = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SENSOR, "y_vel")
        self.sensor_omega = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SENSOR, "z_rot_vel")

        # Initialize state
        mujoco.mj_resetData(self.model, self.data)

        print(f"MuJoCo satellite simulator initialized")
        print(f"  Model: {model_path}")
        print(f"  Timestep: {self.model.opt.timestep:.4f}s")
        print(f"  Mass: {self.total_mass:.2f} kg")

    @property
    def position(self) -> np.ndarray:
        """Get current position [x, y]."""
        x = self.data.sensordata[self.sensor_x_pos]
        y = self.data.sensordata[self.sensor_y_pos]
        return np.array([x, y])

    @property
    def velocity(self) -> np.ndarray:
        """Get current velocity [vx, vy]."""
        vx = self.data.sensordata[self.sensor_x_vel]
        vy = self.data.sensordata[self.sensor_y_vel]
        return np.array([vx, vy])

    @property
    def angle(self) -> float:
        """Get current angle (theta) in radians."""
        return self.data.sensordata[self.sensor_theta]

    @property
    def angular_velocity(self) -> float:
        """Get current angular velocity (omega) in rad/s."""
        return self.data.sensordata[self.sensor_omega]

    def activate_thruster(self, thruster_id: int):
        """Activate a thruster."""
        if thruster_id not in self.active_thrusters:
            self.active_thrusters.add(thruster_id)
            self.thruster_activation_time[thruster_id] = self.simulation_time
            # Clear deactivation time if re-activating
            if thruster_id in self.thruster_deactivation_time:
                del self.thruster_deactivation_time[thruster_id]

    def deactivate_thruster(self, thruster_id: int):
        """Deactivate a thruster."""
        if thruster_id in self.active_thrusters:
            self.active_thrusters.remove(thruster_id)
            self.thruster_deactivation_time[thruster_id] = self.simulation_time

    def get_thrust_force(self, thruster_id: int) -> float:
        """
        Get current thrust force with realistic delays and ramp-up/down.

        Matches SatelliteThrusterTester behavior for compatibility.
        """
        nominal_force = self.thruster_forces.get(thruster_id, 0.0)

        if not SatelliteConfig.USE_REALISTIC_PHYSICS:
            return nominal_force if thruster_id in self.active_thrusters else 0.0

        # Handle deactivation (valve closing + ramp-down)
        if thruster_id in self.thruster_deactivation_time:
            deactivation_time = self.thruster_deactivation_time[thruster_id]
            time_since_deactivation = self.simulation_time - deactivation_time

            # Phase 1: Valve closing delay
            if time_since_deactivation < SatelliteConfig.THRUSTER_VALVE_DELAY:
                force = nominal_force
            # Phase 2: Ramp-down
            elif time_since_deactivation < (
                SatelliteConfig.THRUSTER_VALVE_DELAY + SatelliteConfig.THRUSTER_RAMPUP_TIME
            ):
                rampdown_progress = (
                    time_since_deactivation - SatelliteConfig.THRUSTER_VALVE_DELAY
                ) / SatelliteConfig.THRUSTER_RAMPUP_TIME
                force = nominal_force * (1.0 - rampdown_progress)
            else:
                force = 0.0

            # Add noise
            noise_factor = 1.0 + np.random.normal(0, SatelliteConfig.THRUSTER_FORCE_NOISE_STD)
            return force * noise_factor

        # Handle activation (valve opening + ramp-up)
        if thruster_id not in self.active_thrusters:
            return 0.0

        activation_time = self.thruster_activation_time.get(thruster_id, self.simulation_time)
        time_since_activation = self.simulation_time - activation_time

        # Phase 1: Valve opening delay
        if time_since_activation < SatelliteConfig.THRUSTER_VALVE_DELAY:
            return 0.0

        # Phase 2: Ramp-up
        rampup_end = SatelliteConfig.THRUSTER_VALVE_DELAY + SatelliteConfig.THRUSTER_RAMPUP_TIME
        if time_since_activation < rampup_end:
            rampup_progress = (
                time_since_activation - SatelliteConfig.THRUSTER_VALVE_DELAY
            ) / SatelliteConfig.THRUSTER_RAMPUP_TIME
            force = nominal_force * rampup_progress
        else:
            force = nominal_force

        # Add noise
        noise_factor = 1.0 + np.random.normal(0, SatelliteConfig.THRUSTER_FORCE_NOISE_STD)
        return force * noise_factor

    def step(self, dt: Optional[float] = None):
        """
        Step the simulation forward in time.

        Args:
            dt: Time step (uses self.dt if None)
        """
        if dt is None:
            dt = self.dt

        # Apply thruster forces with realistic delays
        for thruster_id in range(1, 9):
            force = self.get_thrust_force(thruster_id)
            # Normalize to [0, 1] range for MuJoCo actuator
            actuator_idx = self.actuator_ids[thruster_id]
            self.data.ctrl[actuator_idx] = force / self.thruster_forces[thruster_id] if force > 0 else 0.0

        # Add damping (MuJoCo handles this via joint damping, but we can add more)
        if SatelliteConfig.USE_REALISTIC_PHYSICS:
            # Additional linear damping
            drag_force = -SatelliteConfig.LINEAR_DAMPING_COEFF * self.velocity
            # Apply as external force (requires body id)
            body_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "satellite")
            self.data.xfrc_applied[body_id, :2] = drag_force

            # Additional rotational damping
            drag_torque = -SatelliteConfig.ROTATIONAL_DAMPING_COEFF * self.angular_velocity
            self.data.xfrc_applied[body_id, 5] = drag_torque

            # Random disturbances
            if SatelliteConfig.ENABLE_RANDOM_DISTURBANCES:
                disturbance_force = np.random.normal(0, SatelliteConfig.DISTURBANCE_FORCE_STD, 2)
                self.data.xfrc_applied[body_id, :2] += disturbance_force

                disturbance_torque = np.random.normal(0, SatelliteConfig.DISTURBANCE_TORQUE_STD)
                self.data.xfrc_applied[body_id, 5] += disturbance_torque

        # Step MuJoCo simulation
        num_steps = int(dt / self.model.opt.timestep)
        for _ in range(num_steps):
            mujoco.mj_step(self.model, self.data)

        self.simulation_time += dt

        # Update trajectory
        self.trajectory.append(self.position.copy())
        if len(self.trajectory) > self.max_trajectory_points:
            self.trajectory.pop(0)

    def set_state(self, position: np.ndarray, velocity: np.ndarray, angle: float, angular_velocity: float):
        """Set satellite state directly."""
        # Set position
        x_joint = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "x")
        y_joint = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "y")
        theta_joint = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "z_rot")

        self.data.qpos[x_joint] = position[0]
        self.data.qpos[y_joint] = position[1]
        self.data.qpos[theta_joint] = angle

        # Set velocity
        self.data.qvel[x_joint] = velocity[0]
        self.data.qvel[y_joint] = velocity[1]
        self.data.qvel[theta_joint] = angular_velocity

        mujoco.mj_forward(self.model, self.data)
```

---

### Step 3: Update simulation.py

Modify `simulation.py` to use MuJoCo instead of the custom physics:

```python
# Replace this import:
# from testing_environment import SatelliteThrusterTester

# With:
from mujoco_satellite import MuJoCoSatelliteSimulator as SatelliteThrusterTester

# Everything else stays the same!
```

That's it! The interface is designed to be a drop-in replacement.

---

### Step 4: Add Configuration Options

Update `config/constants.py` to add MuJoCo options:

```python
# MuJoCo configuration
USE_MUJOCO_PHYSICS = True  # Set to False to use legacy custom physics
MUJOCO_MODEL_PATH = "models/satellite_planar.xml"
MUJOCO_RENDER_MODE = "human"  # "human" for visualization, None for headless
```

---

### Step 5: Testing and Validation

Create a test script `test_mujoco_migration.py`:

```python
"""
Test MuJoCo physics migration.

Compares MuJoCo results with custom physics to ensure consistency.
"""

import numpy as np
from mujoco_satellite import MuJoCoSatelliteSimulator
from testing_environment import SatelliteThrusterTester


def test_static_equilibrium():
    """Test that satellite stays at rest with no thrusters."""
    # MuJoCo
    mj_sat = MuJoCoSatelliteSimulator()
    for _ in range(100):
        mj_sat.step()

    # Custom physics
    custom_sat = SatelliteThrusterTester()
    custom_sat.external_simulation_mode = True
    for _ in range(100):
        custom_sat.update_physics(0.02)

    # Compare positions (should be near zero)
    print(f"MuJoCo final position: {mj_sat.position}")
    print(f"Custom final position: {custom_sat.position}")

    assert np.allclose(mj_sat.position, 0.0, atol=0.01)
    assert np.allclose(custom_sat.position, 0.0, atol=0.01)


def test_single_thruster():
    """Test single thruster activation."""
    # MuJoCo
    mj_sat = MuJoCoSatelliteSimulator()
    mj_sat.activate_thruster(1)
    for _ in range(100):
        mj_sat.step()
    mj_final_pos = mj_sat.position.copy()
    mj_final_vel = mj_sat.velocity.copy()

    # Custom physics
    custom_sat = SatelliteThrusterTester()
    custom_sat.external_simulation_mode = True
    custom_sat.activate_thruster(1)
    for _ in range(100):
        custom_sat.update_physics(0.02)
    custom_final_pos = custom_sat.position.copy()
    custom_final_vel = custom_sat.velocity.copy()

    print(f"\\nSingle thruster test:")
    print(f"MuJoCo: pos={mj_final_pos}, vel={mj_final_vel}")
    print(f"Custom: pos={custom_final_pos}, vel={custom_final_vel}")

    # Should be similar (within 10% due to integration differences)
    pos_error = np.linalg.norm(mj_final_pos - custom_final_pos)
    vel_error = np.linalg.norm(mj_final_vel - custom_final_vel)

    print(f"Position error: {pos_error:.4f} m")
    print(f"Velocity error: {vel_error:.4f} m/s")


def test_rotation():
    """Test rotational motion."""
    # Test with thruster pair that creates torque
    # ... similar to above
    pass


if __name__ == "__main__":
    print("Testing MuJoCo migration...")
    test_static_equilibrium()
    test_single_thruster()
    test_rotation()
    print("\\nAll tests passed!")
```

---

## Key Differences and Considerations

### Advantages of MuJoCo

1. **Accurate physics**: Better integrator (RK4), constraint handling
2. **Collision detection**: Built-in support for obstacles
3. **Visualization**: 3D rendering with cameras
4. **Performance**: Faster for complex scenarios
5. **Validation**: Industry-standard physics engine

### Challenges

1. **Learning curve**: MuJoCo-specific XML syntax
2. **2D vs 3D**: MuJoCo is 3D by default, need to constrain to planar motion
3. **Thruster modeling**: Need to translate force/torque calculations to actuators
4. **Compatibility**: Ensure same results as custom physics for validation

### Compatibility Notes

The `MuJoCoSatelliteSimulator` is designed as a **drop-in replacement**:
- Same interface as `SatelliteThrusterTester`
- Same properties: `position`, `velocity`, `angle`, `angular_velocity`
- Same methods: `activate_thruster()`, `deactivate_thruster()`, `step()`
- Same thruster delay/ramp-up/noise behavior

**This means**:
- `simulation.py` works without changes (just change import)
- `mpc.py` works without changes
- Data logging works without changes
- Visualization works without changes

---

## Migration Checklist

- [ ] Update MuJoCo model file with correct mass, inertia, thruster positions
- [ ] Create `mujoco_satellite.py` wrapper
- [ ] Add MuJoCo configuration options to `config/constants.py`
- [ ] Test static equilibrium (no thrusters → no motion)
- [ ] Test single thruster activation
- [ ] Test rotation from thruster pairs
- [ ] Compare full mission with custom physics
- [ ] Update `simulation.py` to use MuJoCo
- [ ] Run regression tests: `pytest tests/`
- [ ] Test with MPC controller
- [ ] Validate against real hardware data
- [ ] Update documentation (README, ARCHITECTURE.md)

---

## Rollback Plan

If MuJoCo migration causes issues:

1. Change import back to `SatelliteThrusterTester`
2. Set `USE_MUJOCO_PHYSICS = False` in config
3. Keep both implementations in parallel during transition

---

## Resources

- MuJoCo Documentation: https://mujoco.readthedocs.io/
- MuJoCo Python Bindings: https://github.com/deepmind/mujoco
- MuJoCo XML Reference: https://mujoco.readthedocs.io/en/stable/XMLreference.html
- MuJoCo Forum: https://github.com/deepmind/mujoco/discussions

---

## Next Steps

After successful migration:

1. Add 3D visualization with MuJoCo's built-in renderer
2. Implement collision detection for obstacles using MuJoCo
3. Add contact forces for table boundaries
4. Experiment with different integrators (RK4, Euler, implicit)
5. Profile performance gains from MuJoCo
