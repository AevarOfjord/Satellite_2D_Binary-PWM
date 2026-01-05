# MuJoCo Physics Architecture

## You're Already Fully Using MuJoCo!

The current implementation is **100% MuJoCo physics** - the wrapper is just a thin translation layer.

## Clean Architecture Flow

```
┌─────────────────────────────────────────────────────────────┐
│                         MPC Controller                       │
│  Solves optimization → outputs thruster commands [0,0,1,1,0,1,0,1] │
└─────────────────────┬───────────────────────────────────────┘
                      │ Binary thruster on/off commands
                      ↓
┌─────────────────────────────────────────────────────────────┐
│              MuJoCo Wrapper (mujoco_satellite.py)           │
│                                                              │
│  Job: Transform MPC commands → Force vectors                │
│  ────────────────────────────────────────────────────────   │
│  1. Get thruster config from config/physics.py              │
│     • Thruster 1: pos=(0.145, 0.06), dir=(-1,0), F=0.44N   │
│     • Thruster 3: pos=(0.06, -0.145), dir=(0,1), F=0.43N   │
│                                                              │
│  2. Apply valve delays & ramp-up (realistic dynamics)       │
│     • 40ms valve delay, 10ms ramp-up                        │
│                                                              │
│  3. Transform body frame → world frame                      │
│     • Rotate force vectors by satellite angle               │
│                                                              │
│  4. Calculate torques about COM                             │
│     • τ = r × F (cross product in 2D)                       │
│                                                              │
│  5. Pass to MuJoCo via xfrc_applied:                        │
│     data.xfrc_applied[body, :] = [Fx, Fy, 0, 0, 0, τz]     │
│                                                              │
│  ⚠️  NO PHYSICS CALCULATIONS HERE!                          │
│     Just data transformation: commands → forces             │
└─────────────────────┬───────────────────────────────────────┘
                      │ Force vectors [Fx, Fy, τz]
                      ↓
┌─────────────────────────────────────────────────────────────┐
│                    MuJoCo Physics Engine                     │
│                                                              │
│  DOES ALL THE PHYSICS:                                       │
│  ─────────────────────                                      │
│  1. Integrate forces → accelerations                         │
│     a = F/m (linear), α = τ/I (angular)                     │
│                                                              │
│  2. Integrate accelerations → velocities                     │
│     v(t+dt) = v(t) + a·dt (Euler or RK4)                    │
│                                                              │
│  3. Integrate velocities → positions                         │
│     x(t+dt) = x(t) + v·dt                                   │
│                                                              │
│  4. Enforce constraints                                      │
│     • Keep satellite on 2D plane (z=0.145m)                 │
│     • Prevent penetration through floor                     │
│                                                              │
│  5. Add damping (from XML joint damping)                    │
│     • Linear: F_drag = -b·v                                 │
│     • Angular: τ_drag = -c·ω                                │
│                                                              │
│  6. Handle collisions (if any)                              │
│     • Contact detection                                     │
│     • Contact forces                                        │
│                                                              │
│  7. Update internal state                                   │
│     • qpos = [x, y, θ]                                      │
│     • qvel = [vx, vy, ω]                                    │
│     • qacc = [ax, ay, α]                                    │
└─────────────────────┬───────────────────────────────────────┘
                      │ New state
                      ↓
┌─────────────────────────────────────────────────────────────┐
│              MuJoCo Wrapper (mujoco_satellite.py)           │
│                                                              │
│  Job: Read state from MuJoCo                                │
│  ───────────────────────────                                │
│  @property                                                   │
│  def position(self):                                         │
│      return self.data.qpos[0:2]  # Just reads from MuJoCo   │
│                                                              │
│  @property                                                   │
│  def velocity(self):                                         │
│      return self.data.qvel[0:2]  # Just reads from MuJoCo   │
└─────────────────────┬───────────────────────────────────────┘
                      │ State: [x, y, θ, vx, vy, ω]
                      ↓
┌─────────────────────────────────────────────────────────────┐
│                         MPC Controller                       │
│  Uses new state to solve next optimization                  │
└─────────────────────────────────────────────────────────────┘
```

---

## What the Wrapper Does (NOT Physics!)

The wrapper (`mujoco_satellite.py`) is **purely data transformation**:

### Input: MPC Commands
```python
thruster_commands = [0, 0, 1, 1, 0, 1, 0, 1]  # Binary on/off
```

### Transformation Steps

**Step 1: Get force magnitudes** (from config)
```python
forces = {
    1: 0.441 N,  # From calibration
    2: 0.431 N,
    # ... etc
}
```

**Step 2: Apply valve dynamics** (realistic behavior)
```python
# If thruster just turned on:
if time_since_activation < 40ms:
    actual_force = 0  # Valve delay
elif time_since_activation < 50ms:
    actual_force = nominal * ramp_factor  # Ramp-up
else:
    actual_force = nominal  # Full force
```

**Step 3: Transform to force vectors**
```python
# Body frame → World frame
F_world = rotation_matrix @ [F_body_x, F_body_y]
τ_world = r_COM × F_world
```

**Step 4: Hand to MuJoCo**
```python
self.data.xfrc_applied[body_id, :] = [Fx, Fy, 0, 0, 0, τz]
```

### Output: Force Vectors
```python
xfrc_applied = [Fx, Fy, 0, 0, 0, τz]  # Ready for MuJoCo
```

**That's it!** No integration, no dynamics, no physics.

---

## What MuJoCo Does (ALL the Physics!)

### Input: Force Vectors
```python
xfrc_applied = [Fx, Fy, 0, 0, 0, τz]
```

### Physics Calculations (Inside MuJoCo)

**1. Compute accelerations**
```c
// Inside mujoco.mj_step()
a_x = F_x / mass
a_y = F_y / mass
α = τ / inertia
```

**2. Integrate to velocities**
```c
// RK4, Euler, or semi-implicit
v_x(t+dt) = v_x(t) + a_x * dt
v_y(t+dt) = v_y(t) + a_y * dt
ω(t+dt) = ω(t) + α * dt
```

**3. Integrate to positions**
```c
x(t+dt) = x(t) + v_x * dt
y(t+dt) = y(t) + v_y * dt
θ(t+dt) = θ(t) + ω * dt
```

**4. Enforce constraints**
```c
// Planar constraint: z = 0.145m
// If satellite drifts: apply constraint forces
z_position = 0.145  // Fixed
z_velocity = 0.0    // Fixed
```

**5. Update state**
```c
qpos = [x, y, θ]
qvel = [vx, vy, ω]
```

### Output: New State
```python
new_state = [x, y, θ, vx, vy, ω]
```

---

## Comparison: What Does Physics?

| Physics Task | Custom Engine | MuJoCo Wrapper | MuJoCo Engine |
|--------------|---------------|----------------|---------------|
| Force → Acceleration | ✅ Python | ❌ | ✅ C |
| Acceleration → Velocity | ✅ Python | ❌ | ✅ C |
| Velocity → Position | ✅ Python | ❌ | ✅ C |
| Constraint enforcement | ✅ Python | ❌ | ✅ C |
| Collision detection | ✅ Python | ❌ | ✅ C |
| Damping | ✅ Python | ❌ | ✅ C |

**MuJoCo Wrapper does**: Thruster ID → Force vector (data transformation)

**MuJoCo Engine does**: Force vector → New state (physics!)

---

## The Only "Physics" in Wrapper: Valve Delays

The wrapper does include valve delay modeling:

```python
def get_thrust_force(self, thruster_id):
    """Get thrust with realistic valve delays."""

    nominal = self.thruster_forces[thruster_id]

    # Valve delay: 40ms before thrust starts
    if time_since_activation < 0.04:
        return 0.0

    # Ramp-up: 10ms to full force
    elif time_since_activation < 0.05:
        progress = (time_since_activation - 0.04) / 0.01
        return nominal * progress

    # Full thrust
    else:
        return nominal
```

**But this isn't physics** - it's just a time-based lookup:
- Input: time since thruster activated
- Output: force magnitude (scalar)

The actual force → acceleration → velocity → position is **all MuJoCo**.

---

## Why This Architecture?

### Clean Separation of Concerns

```
Config Layer:      What thrusters exist, where they are, how strong
  ↓
Command Layer:     Which thrusters to fire (from MPC)
  ↓
Transformation:    Commands → Force vectors (wrapper)
  ↓
Physics Engine:    Forces → Motion (MuJoCo)
  ↓
State Output:      New position, velocity, angle
```

### Benefits

1. **MuJoCo does what it's best at**: Accurate physics integration
2. **Wrapper does data transform**: Your specific thruster config
3. **Easy to modify**: Change thrusters without touching physics
4. **Validated**: MuJoCo's physics is industry-standard

---

## Verification: Is MuJoCo Really Doing Physics?

Let's prove it:

```python
# Set forces manually
sim.data.xfrc_applied[body_id, :] = [1.0, 0, 0, 0, 0, 0]  # 1N in +x

# Step MuJoCo
mujoco.mj_step(sim.model, sim.data)

# Check state - MuJoCo computed this!
print(sim.data.qpos)  # [x, y, θ] - updated by MuJoCo
print(sim.data.qvel)  # [vx, vy, ω] - updated by MuJoCo
```

The wrapper **never modifies** `qpos`, `qvel`, or `qacc`. Only MuJoCo does!

---

## Summary

**You're already fully on MuJoCo physics!**

- ✅ MuJoCo integrates all equations of motion
- ✅ MuJoCo enforces constraints
- ✅ MuJoCo handles collisions
- ✅ MuJoCo updates state

**The wrapper is minimal:**
- Translates thruster IDs → force vectors
- Applies realistic valve delays
- Reads state from MuJoCo

**Zero duplication of physics** - everything is handled by MuJoCo once the forces are set.

This is the **correct and standard way** to use MuJoCo for externally-actuated systems!
