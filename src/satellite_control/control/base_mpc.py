"""
Base Model Predictive Control for Satellite Thruster System

Contains shared logic for both Binary (Standard) and PWM (Continuous) MPC
implementations.
"""

import logging
from pathlib import Path
from typing import Any, Dict, Optional, Tuple, Union

import numpy as np

from src.satellite_control.config import SatelliteConfig
from src.satellite_control.config.models import SatellitePhysicalParams, MPCParams
from src.satellite_control.control.gurobi_compat import gp, require_gurobi
from src.satellite_control.utils.state_converter import StateConverter

logger = logging.getLogger(__name__)


class BaseMPC:
    """
    Base class for Satellite Model Predictive Controllers.

    Handles common initialization, dynamics linearization, and force
    precomputation.
    """

    def get_control_action(
        self,
        current_state: np.ndarray,
        target_state: np.ndarray,
        target_trajectory: Optional[np.ndarray] = None,
    ) -> Tuple[np.ndarray, Dict[str, Any]]:
        """
        Compute control action. Must be implemented by subclasses.
        """
        raise NotImplementedError("Subclasses must implement get_control_action")

    def __init__(
        self,
        satellite_params: Optional[
            Union[Dict[str, Any], SatellitePhysicalParams]
        ] = None,
        mpc_params: Optional[Union[Dict[str, Any], MPCParams]] = None,
    ):
        """
        Initialize base MPC controller.

        Args:
            satellite_params: Satellite physical parameters (Dict or Model)
            mpc_params: MPC configuration parameters (Dict or Model)
        """
        # Load defaults from global Config if needed
        if satellite_params is None:
            satellite_params = SatelliteConfig.get_app_config().physics
        if mpc_params is None:
            mpc_params = SatelliteConfig.get_app_config().mpc

        # Normalization Helper
        def get_param(obj, attr, key, default=None):
            if hasattr(obj, attr):
                return getattr(obj, attr)
            return obj.get(key, default)

        # Satellite physical parameters
        self.total_mass = get_param(satellite_params, "total_mass", "mass")
        self.moment_of_inertia = get_param(
            satellite_params, "moment_of_inertia", "inertia"
        )
        self.thruster_positions = get_param(
            satellite_params, "thruster_positions", "thruster_positions"
        )
        self.thruster_directions = get_param(
            satellite_params, "thruster_directions", "thruster_directions"
        )
        self.thruster_forces = get_param(
            satellite_params, "thruster_forces", "thruster_forces"
        )
        self.com_offset = get_param(
            satellite_params, "com_offset", "com_offset", np.zeros(2)
        )

        # Ensure com_offset is array (Model gives tuple)
        self.com_offset = np.array(self.com_offset)

        # MPC parameters
        self.N = get_param(mpc_params, "prediction_horizon", "prediction_horizon")
        self.M = get_param(mpc_params, "control_horizon", "control_horizon")
        self.dt = get_param(mpc_params, "dt", "dt")

        self.solver_time_limit = get_param(
            mpc_params, "solver_time_limit", "solver_time_limit"
        )
        self.solver_type = get_param(mpc_params, "solver_type", "solver_type", "Gurobi")

        # Cost weights
        self.Q_pos = get_param(mpc_params, "q_position", "Q_pos")
        self.Q_vel = get_param(mpc_params, "q_velocity", "Q_vel")
        self.Q_ang = get_param(mpc_params, "q_angle", "Q_ang")
        self.Q_angvel = get_param(mpc_params, "q_angular_velocity", "Q_angvel")
        self.R_thrust = get_param(mpc_params, "r_thrust", "R_thrust")
        self.R_switch = get_param(mpc_params, "r_switch", "R_switch")

        # Constraints
        self.max_velocity = get_param(mpc_params, "max_velocity", "max_velocity")
        self.max_angular_velocity = get_param(
            mpc_params, "max_angular_velocity", "max_angular_velocity"
        )
        self.position_bounds = get_param(
            mpc_params, "position_bounds", "position_bounds"
        )

        # Adaptive control parameters
        self.damping_zone = get_param(mpc_params, "damping_zone", "damping_zone")
        self.velocity_threshold = get_param(
            mpc_params, "velocity_threshold", "velocity_threshold"
        )
        self.max_velocity_weight = get_param(
            mpc_params, "max_velocity_weight", "max_velocity_weight"
        )

        # State dimension: [x, y, theta, vx, vy, omega]
        self.nx = 6
        # Control dimension: 8 thrusters
        self.nu = 8

        require_gurobi()

        # Create persistent model
        self.env = gp.Env(empty=True)
        self.env.setParam("OutputFlag", 0)

        # Local license loading is optional convenience for private environments.
        lic_path = Path("gurobi.lic")
        if lic_path.exists():
            try:
                logger.info("Loading Gurobi license parameters from local gurobi.lic")
                with open(lic_path, "r") as f:
                    for line in f:
                        line = line.strip()
                        if not line or line.startswith("#"):
                            continue
                        if "=" in line:
                            key, val = line.split("=", 1)
                            key = key.strip()
                            val = val.strip()
                            if key in [
                                "WLSACCESSID",
                                "WLSSECRET",
                                "LICENSEID",
                            ]:
                                # Type conversion usually handled by gurobipy,
                                # but explicit for ID
                                if key == "LICENSEID":
                                    self.env.setParam(key, int(val))
                                else:
                                    self.env.setParam(key, val)
            except Exception as e:
                logger.warning(f"Failed to load local gurobi.lic: {e}")

        try:
            self.env.start()
        except Exception as exc:
            raise RuntimeError(
                "Gurobi is installed but no usable license is configured. "
                "Install the optional solver dependency with "
                "`pip install -e \".[gurobi]\"` or `pip install gurobipy`, then "
                "provide your own license via `GRB_LICENSE_FILE` or a local "
                "`gurobi.lic` file."
            ) from exc
        self.model = gp.Model("SatelliteMPC", env=self.env)

        # =====================================================================
        # Gurobi Solver Tuning for Speed
        # =====================================================================

        # Time limit (hard cap)
        self.model.setParam("TimeLimit", self.solver_time_limit)

        # Relaxed tolerances for faster convergence (still tight enough for control)
        self.model.setParam("FeasibilityTol", 1e-5)  # Default 1e-6
        self.model.setParam("OptimalityTol", 1e-5)  # Default 1e-6

        # Presolve: 0=off, 1=conservative, 2=aggressive
        # For small QPs, presolve overhead can exceed benefit
        self.model.setParam("Presolve", 1)

        # Method: -1=auto, 0=primal simplex, 1=dual simplex, 2=barrier
        # Primal simplex often fastest for warm-started small QPs
        self.model.setParam("Method", 0)

        # Threads: limit to 1 for deterministic timing
        self.model.setParam("Threads", 1)

        # =====================================================================

        # Performance tracking
        self.solve_times: list[float] = []

        # Linearization cache
        self._linearization_cache: Dict[int, Tuple[np.ndarray, np.ndarray]] = {}

        # Precompute thruster forces
        self._precompute_thruster_forces()

        # Placeholders for warm start
        self._prev_u_solution: Optional[np.ndarray] = None
        self._prev_x_solution: Optional[np.ndarray] = None

        # Note: _init_model() should be called by subclass __init__

    def _precompute_thruster_forces(self) -> None:
        """Precompute thruster forces in body frame."""
        self.body_frame_forces = np.zeros((8, 2), dtype=np.float64)
        self.thruster_torques = np.zeros(8, dtype=np.float64)

        for i in range(8):
            thruster_id = i + 1
            pos = np.array(self.thruster_positions[thruster_id])

            # Position relative to Center of Mass
            # This is critical for accurate torque calculation
            # if CoM is not at (0,0)
            rel_pos = pos - self.com_offset

            direction = np.array(self.thruster_directions[thruster_id])
            force = self.thruster_forces[thruster_id] * direction

            self.body_frame_forces[i] = force
            # Torque = r x F (2D Cross Product)
            self.thruster_torques[i] = rel_pos[0] * force[1] - rel_pos[1] * force[0]

    def linearize_dynamics(
        self, x_current: np.ndarray
    ) -> Tuple[np.ndarray, np.ndarray]:
        """Linearize dynamics around current state."""
        theta = x_current[2]
        from src.satellite_control.config import mpc_params

        cache_resolution = mpc_params.MPC_CACHE_RESOLUTION
        key = int(theta / cache_resolution)

        if key in self._linearization_cache:
            return self._linearization_cache[key]

        # State transition A
        A = np.eye(6)
        A[0, 3] = self.dt
        A[1, 4] = self.dt
        A[2, 5] = self.dt

        # Control input B
        B = np.zeros((6, 8))
        c, s = np.cos(theta), np.sin(theta)
        R = np.array([[c, -s], [s, c]])

        for i in range(8):
            F_world = R @ self.body_frame_forces[i]
            B[3, i] = F_world[0] / self.total_mass * self.dt
            B[4, i] = F_world[1] / self.total_mass * self.dt
            B[5, i] = self.thruster_torques[i] / self.moment_of_inertia * self.dt

        if len(self._linearization_cache) < 1000:
            self._linearization_cache[key] = (A, B)

        return A, B

    def get_performance_stats(self):
        if not self.solve_times:
            return {}
        return {"mean_solve_time": np.mean(self.solve_times)}

    def update_velocity_limits(
        self, max_velocity: float, max_angular_velocity: float
    ) -> None:
        """
        Update velocity constraint limits for docking mode.
        """
        self.max_velocity = max_velocity
        self.max_angular_velocity = max_angular_velocity

        # Update state variable bounds in the Gurobi model
        # Subclasses must have self.x initialized
        if not hasattr(self, "x"):
            return

        for k in range(self.N + 1):
            # Velocity bounds (states 3, 4 = vx, vy)
            self.x[k, 3].lb = -max_velocity
            self.x[k, 3].ub = max_velocity
            self.x[k, 4].lb = -max_velocity
            self.x[k, 4].ub = max_velocity

            # Angular velocity bounds (state 5 = omega)
            self.x[k, 5].lb = -max_angular_velocity
            self.x[k, 5].ub = max_angular_velocity

        # Force model update
        self.model.update()

    def _get_fallback_control(
        self, x_current: np.ndarray, x_target: np.ndarray
    ) -> np.ndarray:
        """Simple P-controller fallback when MPC fails."""
        u = np.zeros(8, dtype=np.float64)

        # State differences
        pos_err = x_target[:2] - x_current[:2]
        vel_err = x_target[3:5] - x_current[3:5]

        # Angle difference wrapped to [-pi, pi]
        ang_err = x_target[2] - x_current[2]
        ang_err = np.arctan2(np.sin(ang_err), np.cos(ang_err))

        # Thresholds (using config defaults if available or safe fallbacks)
        pos_th = getattr(SatelliteConfig, "FALLBACK_POSITION_ERROR_THRESHOLD", 0.1)
        vel_th = getattr(SatelliteConfig, "FALLBACK_VELOCITY_ERROR_THRESHOLD", 0.05)
        ang_th = getattr(SatelliteConfig, "FALLBACK_ANGLE_ERROR_THRESHOLD", 0.1)

        # Rotational Control (High priority)
        if ang_err > ang_th:
            u[0] = 1.0  # Turn CCW
            u[3] = 1.0
        elif ang_err < -ang_th:
            u[1] = 1.0  # Turn CW
            u[2] = 1.0

        # Translational Control (only if angle error is manageable)
        if abs(ang_err) < np.pi / 4:
            # Transform world error to body frame for correct
            # thruster selection
            theta = x_current[2]
            c, s = np.cos(theta), np.sin(theta)
            R_ws = np.array([[c, -s], [s, c]])  # Body to World
            R_sw = R_ws.T  # World to Body

            pos_err_body = R_sw @ pos_err
            vel_err_body = R_sw @ vel_err

            # X-axis
            if pos_err_body[0] > pos_th or vel_err_body[0] > vel_th:
                u[4] = 1.0  # +X
                u[5] = 1.0
            elif pos_err_body[0] < -pos_th or vel_err_body[0] < -vel_th:
                u[0] = 1.0  # -X
                u[1] = 1.0

            # Y-axis
            if pos_err_body[1] > pos_th or vel_err_body[1] > vel_th:
                u[2] = 1.0  # +Y
                u[3] = 1.0
            elif pos_err_body[1] < -pos_th or vel_err_body[1] < -vel_th:
                u[6] = 1.0  # -Y
                u[7] = 1.0

        return u

    def prepare_targets(
        self,
        x_current: np.ndarray,
        x_target: np.ndarray,
        x_target_trajectory: Optional[np.ndarray] = None,
    ) -> Tuple[np.ndarray, list, np.ndarray]:
        """
        Prepare current state and targets for MPC, including angle wrapping.

        Returns:
            x_curr_mpc: Current state in MPC frame
            targets_mpc: List of target states for horizon
            x_targ_mpc: Primary target state (usually targets_mpc[0])
        """
        # Convert state format: Sim [x,y,vx,vy,th,w] -> MPC [x,y,th,vx,vy,w]
        x_curr_mpc = StateConverter.sim_to_mpc(x_current)

        targets_mpc = []
        if x_target_trajectory is not None:
            for i in range(len(x_target_trajectory)):
                state = x_target_trajectory[i]
                targets_mpc.append(StateConverter.sim_to_mpc(state))
            # Use first target as primary reference if available
            x_targ_mpc = targets_mpc[0] if targets_mpc else np.zeros(6)
        else:
            x_targ_mpc = StateConverter.sim_to_mpc(x_target)
            targets_mpc = [x_targ_mpc] * (self.N + 1)

        # Angle wrap
        current_theta = x_curr_mpc[2]
        for k in range(len(targets_mpc)):
            targ = targets_mpc[k]
            diff = targ[2] - current_theta
            diff = np.arctan2(np.sin(diff), np.cos(diff))
            targ[2] = current_theta + diff
            current_theta = targ[2]

        return x_curr_mpc, targets_mpc, x_targ_mpc

    def update_dynamics_constraints(
        self,
        B: np.ndarray,
        dyn_constrs_map: Dict[Tuple[int, int], gp.Constr],
        u_vars: Dict[Tuple[int, int], gp.Var],
    ):
        """
        Update dynamics constraint coefficients for B matrix.

        Args:
            B: Linearized input matrix
            dyn_constrs_map: Mapping of (k, i) to Gurobi constraint
            u_vars: Gurobi control variables dict
        """
        # B is the same for all k, so compute coefficients once
        for i in range(self.nx):
            for j in range(self.nu):
                coeff = -B[i, j] if abs(B[i, j]) > 1e-9 else 0.0
                # Apply same coefficient to all k steps
                for k in range(self.M):
                    self.model.chgCoeff(dyn_constrs_map[(k, i)], u_vars[k, j], coeff)

    def apply_warm_start(
        self,
        u_vars: Dict[Tuple[int, int], gp.Var],
        x_vars: Dict[Tuple[int, int], gp.Var],
    ):
        """Apply warm start from previous solution."""
        # Warm-start control
        if self._prev_u_solution is not None:
            for k in range(self.M):
                for i in range(self.nu):
                    prev_k = min(k + 1, self.M - 1)
                    u_vars[k, i].Start = self._prev_u_solution[prev_k, i]

        # Warm-start state
        if self._prev_x_solution is not None:
            for k in range(self.N + 1):
                for i in range(self.nx):
                    prev_k = min(k + 1, self.N)
                    x_vars[k, i].Start = self._prev_x_solution[prev_k, i]

    def cache_solution(
        self,
        u_vars: Dict[Tuple[int, int], gp.Var],
        x_vars: Dict[Tuple[int, int], gp.Var],
    ):
        """Cache current solution for next iteration's warm start."""
        # Cache control
        self._prev_u_solution = np.zeros((self.M, self.nu))
        for k in range(self.M):
            for i in range(self.nu):
                self._prev_u_solution[k, i] = u_vars[k, i].X

        # Cache state
        self._prev_x_solution = np.zeros((self.N + 1, self.nx))
        for k in range(self.N + 1):
            for i in range(self.nx):
                self._prev_x_solution[k, i] = x_vars[k, i].X
