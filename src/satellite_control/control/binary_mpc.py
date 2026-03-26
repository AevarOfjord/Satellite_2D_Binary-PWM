"""
Binary (Standard) Model Predictive Control

Uses binary control variables [0, 1] for thruster ON/OFF switching.
"""

import logging
import time
from typing import Any, Dict, Optional, Tuple

import numpy as np

from src.satellite_control.config import SatelliteConfig
from src.satellite_control.control.base_mpc import BaseMPC
from src.satellite_control.control.gurobi_compat import GRB, gp
from src.satellite_control.utils.profiler import mpc_profiler

logger = logging.getLogger(__name__)


class BinaryMPC(BaseMPC):
    """
    Standard Model Predictive Controller using Gurobi.

    This implementation uses standard scalar constraint generation which
    can be more robust than the Matrix API for certain problem sizes/types.
    """

    def __init__(
        self,
        satellite_params: Optional[Dict[str, Any]] = None,
        mpc_params: Optional[Dict[str, Any]] = None,
    ):
        """
        Initialize standard MPC controller.

        Args:
            satellite_params: Satellite physical parameters
            mpc_params: MPC configuration parameters
        """
        # Initialize base class (loads params, creates env/model,
        # precomputes forces)
        super().__init__(satellite_params, mpc_params)

        # Binary-specific solver settings
        self.model.setParam("MIPGap", 1e-2)
        self.model.setParam("MIPFocus", 1)  # Focus on finding feasible solution
        self.model.setParam("Heuristics", 0.01)
        self.model.setParam("Threads", 1)  # Single thread (less overhead)

        # Build initial model structure
        self._init_model()

        if SatelliteConfig.VERBOSE_MPC:
            print("Binary MPC Controller Initialized")

    def _init_model(self):
        """Initialize Gurobi variables and constraints (Binary Specific)."""
        # Variables
        self.x = {}
        self.u = {}
        self.switch = {}

        # State variables
        for k in range(self.N + 1):
            for i in range(self.nx):
                lb, ub = -GRB.INFINITY, GRB.INFINITY
                if i < 2:  # Position
                    lb, ub = -self.position_bounds, self.position_bounds
                elif i == 3 or i == 4:  # Velocity
                    lb, ub = -self.max_velocity, self.max_velocity
                elif i == 5:  # Angular velocity
                    lb, ub = (
                        -self.max_angular_velocity,
                        self.max_angular_velocity,
                    )

                self.x[k, i] = self.model.addVar(lb=lb, ub=ub, name=f"x_{k}_{i}")

        # Control variables (BINARY)
        for k in range(self.M):
            for i in range(self.nu):
                self.u[k, i] = self.model.addVar(vtype=GRB.BINARY, name=f"u_{k}_{i}")

        # Switching vars
        if self.R_switch > 0:
            for k in range(self.M):
                for i in range(self.nu):
                    self.switch[k, i] = self.model.addVar(
                        vtype=GRB.BINARY, name=f"sw_{k}_{i}"
                    )

        self.model.update()

        # --- Create Reusable Constraints ---

        # 1. Init state constraint (x[0] == x_curr)
        self.init_constrs = []
        for i in range(self.nx):
            # Init with 0 RHS (will be updated)
            c = self.model.addConstr(self.x[0, i] == 0.0, name=f"init_{i}")
            self.init_constrs.append(c)

        # 2. Dynamics constraints
        # Get baseline A and B (B=0) for structure
        A_struct, _ = self.linearize_dynamics(np.zeros(self.nx))
        # A_struct is constant. We assume B structure is fully dense for
        # safety or 0 initialized.
        # We will add constraints: x[k+1] - A*x[k] - B*u[k] == 0

        self.dyn_constrs_map = {}

        for k in range(self.N):
            for i in range(self.nx):
                expr = gp.LinExpr()
                expr.add(self.x[k + 1, i], 1.0)  # x[k+1]

                # A term (Constant structure)
                for j in range(self.nx):
                    if abs(A_struct[i, j]) > 1e-6:
                        expr.add(self.x[k, j], -A_struct[i, j])

                # B term (Variable coefficients - init with 0)
                if k < self.M:
                    for j in range(self.nu):
                        expr.add(self.u[k, j], 0.0)  # Variable coeff

                c = self.model.addConstr(expr == 0.0, name=f"dyn_{k}_{i}")
                self.dyn_constrs_map[(k, i)] = c

        # 3. Switching constraints (if enabled)
        # switch[k] >= u[k] - u[k-1] => switch[k] - u[k] + u[k-1] >= 0
        # switch[k] >= u[k-1] - u[k] => switch[k] - u[k-1] + u[k] >= 0
        self.switch_constrs_k0 = []  # Special handlingfor k=0 (prev inputs)

        if self.R_switch > 0:
            # k=0: switch[0] >= u[0] - u_prev =>
            # switch[0] - u[0] >= -u_prev (RHS update needed)
            for i in range(self.nu):
                # Init with u_prev = 0
                c1 = self.model.addConstr(
                    self.switch[0, i] - self.u[0, i] >= 0.0, name=f"sw0_a_{i}"
                )
                c2 = self.model.addConstr(
                    self.switch[0, i] + self.u[0, i] >= 0.0, name=f"sw0_b_{i}"
                )
                self.switch_constrs_k0.append((c1, c2))

            for k in range(1, self.M):
                for i in range(self.nu):
                    self.model.addConstr(
                        self.switch[k, i] >= self.u[k, i] - self.u[k - 1, i]
                    )
                    self.model.addConstr(
                        self.switch[k, i] >= self.u[k - 1, i] - self.u[k, i]
                    )

    def _update_model_constraints(
        self,
        x_curr_mpc: np.ndarray,
        A: np.ndarray,
        B: np.ndarray,
        previous_thrusters: Optional[np.ndarray],
    ):
        """Update constraint coefficients and RHS inplace."""

        # 1. Update Init Constraints RHS
        for i in range(self.nx):
            self.init_constrs[i].setAttr("RHS", x_curr_mpc[i])

        # 2. Update Dynamics B-Coefficients
        self.update_dynamics_constraints(B, self.dyn_constrs_map, self.u)

        # 3. Update Switching k=0 RHS
        if self.R_switch > 0 and previous_thrusters is not None:
            for i in range(self.nu):
                u_prev = previous_thrusters[i]
                # switch[0] >= u[0] - u_prev  => switch[0] - u[0] >= -u_prev
                self.switch_constrs_k0[i][0].setAttr("RHS", -u_prev)
                # switch[0] >= u_prev - u[0]  => switch[0] + u[0] >= u_prev
                self.switch_constrs_k0[i][1].setAttr("RHS", u_prev)

    def get_control_action(
        self,
        x_current: np.ndarray,
        x_target: np.ndarray,
        previous_thrusters: Optional[np.ndarray] = None,
        x_target_trajectory: Optional[np.ndarray] = None,
    ) -> Tuple[np.ndarray, Dict[str, Any]]:
        """Compute optimal control action."""
        # Prepare targets using common BaseMPC logic
        x_curr_mpc, targets_mpc, x_targ_mpc = self.prepare_targets(
            x_current, x_target, x_target_trajectory
        )

        # Linearize
        A, B = self.linearize_dynamics(x_curr_mpc)

        # Standard Reusable-Constraint Implementation
        # 1. Update Constraints (instead of rebuilding)
        self._update_model_constraints(x_curr_mpc, A, B, previous_thrusters)

        # 2. Update Objective
        # Often easier/safer to rebuild objective than update coeffs,
        # as objective term count is O(N*nx) vs O(N*nx*nx) for constraints.
        # But we can also optimize this if needed. For now, rebuilding is fine.

        obj = gp.QuadExpr()

        # Base weights for cost function
        base_Q = {
            0: self.Q_pos,
            1: self.Q_pos,
            2: self.Q_ang,
            3: self.Q_vel,
            4: self.Q_vel,
            5: self.Q_angvel,
        }

        # Terminal cost multiplier - strongly penalize final state error
        TERMINAL_COST_MULTIPLIER = 10.0

        for k in range(1, self.N + 1):
            idx = min(k, len(targets_mpc) - 1)
            target_k = targets_mpc[idx]

            # Apply terminal cost on the last step
            if k == self.N:
                weight_multiplier = TERMINAL_COST_MULTIPLIER
            else:
                weight_multiplier = 1.0

            for i in range(self.nx):
                diff = self.x[k, i] - target_k[i]
                obj.add(diff * diff * base_Q[i] * weight_multiplier)

        if self.R_thrust > 0:
            for k in range(self.M):
                for i in range(self.nu):
                    obj.add(self.u[k, i] * self.R_thrust)

        self.model.setObjective(obj, GRB.MINIMIZE)

        # Explicitly update model to batch all changes before solve
        self.model.update()

        # Warm-start
        self.apply_warm_start(self.u, self.x)

        # Solve with profiling
        start_time = time.time()
        try:
            with mpc_profiler.measure("binary_mpc.optimize"):
                self.model.optimize()
            solve_time = time.time() - start_time
            status = self.model.Status
        except Exception as e:
            solve_time = time.time() - start_time
            status = -1
            logger.error(f"Solver Error: {e}")

        if (
            status in [GRB.OPTIMAL, GRB.TIME_LIMIT, GRB.SUBOPTIMAL]
            and self.model.SolCount > 0
        ):
            u_opt = np.zeros(8, dtype=int)
            for i in range(8):
                if self.u[0, i].X > 0.5:
                    u_opt[i] = 1

            # Cache proper solution
            self.cache_solution(self.u, self.x)

            self.solve_times.append(solve_time)

            return u_opt, {
                "status": status,
                "status_name": "OPTIMAL" if status == GRB.OPTIMAL else "LIMIT",
                "solve_time": solve_time,
                "solver_fallback": False,
            }
        else:
            return (
                self._get_fallback_control(x_curr_mpc, x_targ_mpc).astype(int),
                {
                    "status": status,
                    "solve_time": solve_time,
                    "solver_fallback": True,
                    "status_name": "FAIL",
                },
            )
