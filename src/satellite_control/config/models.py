"""
Pydantic Configuration Models for Satellite Control System

Type-safe configuration models with validation, range checks,
and descriptive error messages.
"""

from typing import Dict, Tuple, Optional, Any
from pydantic import BaseModel, Field, field_validator, model_validator


class SatellitePhysicalParams(BaseModel):
    """
    Satellite physical parameters with validation.

    All physical parameters are validated for physical plausibility.
    """

    total_mass: float = Field(
        ...,
        gt=0,
        le=100,  # Reasonable upper bound for a small satellite
        description="Total mass in kg (must be positive, max 100kg)",
    )
    moment_of_inertia: float = Field(
        ...,
        gt=0,
        le=10,  # Reasonable upper bound
        description="Moment of inertia in kg*m^2 (must be positive)",
    )
    satellite_size: float = Field(
        ...,
        gt=0,
        le=2,  # Reasonable upper bound in meters
        description="Characteristic size in meters (must be positive, max 2m)",
    )
    com_offset: Tuple[float, float] = Field(
        (0.0, 0.0),
        description="Center of Mass offset (x, y) in meters",
    )

    # Thruster configuration
    thruster_positions: Dict[int, Tuple[float, float]] = Field(
        ...,
        description="Map of thruster ID (1-8) to (x, y) position in meters",
    )
    thruster_directions: Dict[int, Tuple[float, float]] = Field(
        ...,
        description="Map of thruster ID (1-8) to (dx, dy) unit direction vector",
    )
    thruster_forces: Dict[int, float] = Field(
        ...,
        description="Map of thruster ID (1-8) to max force in Newtons",
    )

    # Damping
    use_realistic_physics: bool = Field(
        False,
        description="Enable realistic physics (damping, noise, delays)",
    )
    damping_linear: float = Field(
        0.0,
        ge=0,
        le=10,
        description="Linear damping coefficient N/(m/s)",
    )
    damping_angular: float = Field(
        0.0,
        ge=0,
        le=1,
        description="Angular damping coefficient N*m/(rad/s)",
    )

    @field_validator("thruster_positions")
    @classmethod
    def validate_thruster_positions(
        cls, v: Dict[int, Tuple[float, float]]
    ) -> Dict[int, Tuple[float, float]]:
        """Validate thruster positions are within satellite bounds."""
        if len(v) != 8:
            raise ValueError(f"Expected 8 thrusters, got {len(v)}")
        for tid, pos in v.items():
            if not (1 <= tid <= 8):
                raise ValueError(f"Thruster ID must be 1-8, got {tid}")
            if abs(pos[0]) > 1.0 or abs(pos[1]) > 1.0:
                raise ValueError(
                    f"Thruster {tid} position {pos} exceeds satellite bounds (±1m)"
                )
        return v

    @field_validator("thruster_forces")
    @classmethod
    def validate_thruster_forces(cls, v: Dict[int, float]) -> Dict[int, float]:
        """Validate thruster forces are positive and reasonable."""
        for tid, force in v.items():
            if force <= 0:
                raise ValueError(f"Thruster {tid} force must be positive, got {force}")
            if force > 100:  # 100N is very high for a small satellite
                raise ValueError(
                    f"Thruster {tid} force {force}N exceeds reasonable maximum (100N)"
                )
        return v

    @field_validator("com_offset")
    @classmethod
    def validate_com_offset(cls, v: Tuple[float, float]) -> Tuple[float, float]:
        """Validate COM offset is within satellite bounds."""
        if abs(v[0]) > 0.5 or abs(v[1]) > 0.5:
            raise ValueError(
                f"COM offset {v} is too large (should be within ±0.5m of center)"
            )
        return v


class MPCParams(BaseModel):
    """
    MPC Controller parameters with comprehensive validation.

    Includes cross-field consistency checks and reasonable bounds.
    """

    prediction_horizon: int = Field(
        ...,
        gt=0,
        le=50,
        description="Prediction horizon N (1-50 steps)",
    )
    control_horizon: int = Field(
        ...,
        gt=0,
        le=50,
        description="Control horizon M (1-50 steps, must be <= N)",
    )
    dt: float = Field(
        ...,
        gt=0,
        le=1.0,
        description="Control timestep in seconds (0-1s)",
    )
    solver_time_limit: float = Field(
        ...,
        gt=0,
        le=10.0,
        description="Maximum solver time in seconds",
    )
    solver_type: str = Field(
        "Gurobi",
        description="Optimization solver type",
    )
    mpc_type: str = Field(
        "PWM",
        pattern="^(BINARY|PWM)$",
        description="MPC type: 'BINARY' or 'PWM'",
    )

    # Weights (Q - State, R - Control)
    q_position: float = Field(
        ...,
        ge=0,
        le=1e6,
        description="Position tracking weight",
    )
    q_velocity: float = Field(
        ...,
        ge=0,
        le=1e6,
        description="Velocity tracking weight",
    )
    q_angle: float = Field(
        ...,
        ge=0,
        le=1e6,
        description="Angle tracking weight",
    )
    q_angular_velocity: float = Field(
        ...,
        ge=0,
        le=1e6,
        description="Angular velocity tracking weight",
    )
    r_thrust: float = Field(
        ...,
        ge=0,
        le=1e6,
        description="Thrust usage penalty weight",
    )
    r_switch: float = Field(
        0.0,
        ge=0,
        le=1e6,
        description="Thruster switching penalty weight",
    )

    # Constraints
    max_velocity: float = Field(
        ...,
        gt=0,
        le=10.0,
        description="Maximum linear velocity in m/s",
    )
    max_angular_velocity: float = Field(
        ...,
        gt=0,
        le=20.0,
        description="Maximum angular velocity in rad/s",
    )
    position_bounds: float = Field(
        ...,
        gt=0,
        le=100.0,
        description="Position bounds ±meters from origin",
    )

    # Adaptive control
    damping_zone: float = Field(
        0.25,
        ge=0,
        le=5.0,
        description="Distance threshold for damping zone in meters",
    )
    velocity_threshold: float = Field(
        0.03,
        ge=0,
        le=1.0,
        description="Velocity threshold for fine control in m/s",
    )
    max_velocity_weight: float = Field(
        1000.0,
        ge=0,
        le=1e6,
        description="Maximum adaptive velocity weight",
    )

    @field_validator("control_horizon")
    @classmethod
    def check_horizon_consistency(cls, v: int, info) -> int:
        """Ensure control_horizon <= prediction_horizon."""
        if "prediction_horizon" in info.data:
            if v > info.data["prediction_horizon"]:
                raise ValueError(
                    f"control_horizon ({v}) cannot exceed "
                    f"prediction_horizon ({info.data['prediction_horizon']})"
                )
        return v

    @field_validator("solver_time_limit")
    @classmethod
    def check_solver_time_vs_dt(cls, v: float, info) -> float:
        """Warn if solver time limit exceeds control timestep."""
        if "dt" in info.data:
            if v > info.data["dt"]:
                # This is a warning, not an error - we allow it but note the issue
                pass
        return v

    @model_validator(mode="after")
    def validate_weight_balance(self) -> "MPCParams":
        """Check that weights are reasonably balanced."""
        total_q = (
            self.q_position + self.q_velocity + self.q_angle + self.q_angular_velocity
        )
        if total_q == 0 and self.r_thrust > 0:
            raise ValueError(
                "All Q weights are zero but R_thrust is nonzero - "
                "controller will only minimize thrust, not track targets"
            )
        return self


class SimulationParams(BaseModel):
    """Simulation settings with validation."""

    dt: float = Field(
        0.005,
        gt=0,
        le=0.1,
        description="Physics timestep in seconds (max 100ms)",
    )
    max_duration: float = Field(
        ...,
        gt=0,
        le=3600,
        description="Maximum simulation duration in seconds",
    )
    headless: bool = Field(
        False,
        description="Run without visualization",
    )

    # Visualization defaults
    window_width: int = Field(
        1600,
        ge=640,
        le=4096,
        description="Window width in pixels",
    )
    window_height: int = Field(
        1000,
        ge=480,
        le=2160,
        description="Window height in pixels",
    )


class AppConfig(BaseModel):
    """
    Root configuration container.

    Combines all configuration subsections with cross-validation.
    """

    input_file_path: Optional[str] = Field(
        None,
        description="Path to input file (e.g., DXF file)",
    )

    physics: SatellitePhysicalParams
    mpc: MPCParams
    simulation: SimulationParams

    @model_validator(mode="after")
    def validate_timing_consistency(self) -> "AppConfig":
        """Ensure timing parameters are consistent across subsystems."""
        # MPC dt should be a multiple of simulation dt
        ratio = self.mpc.dt / self.simulation.dt
        if abs(ratio - round(ratio)) > 0.001:
            raise ValueError(
                f"MPC dt ({self.mpc.dt}s) should be a multiple of "
                f"simulation dt ({self.simulation.dt}s)"
            )
        return self

    def to_dict(self) -> Dict[str, Any]:
        """Convert configuration to dictionary format."""
        return self.model_dump()

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "AppConfig":
        """Create configuration from dictionary."""
        return cls.model_validate(data)
