"""
PWM (Pulse Width Modulation) Model Predictive Control

Allows for continuous thruster output [0, 1] representing duty cycle or
throttling.
Based on the optimized standard MPC implementation.
"""

import logging
import time
from typing import Any, Dict, Optional, Tuple, Union

import numpy as np

from src.satellite_control.config import SatelliteConfig
from src.satellite_control.config.models import SatellitePhysicalParams, MPCParams
from src.satellite_control.control.base_mpc import BaseMPC
from src.satellite_control.control.gurobi_compat import GRB, gp
from src.satellite_control.utils.profiler import mpc_profiler

logger = logging.getLogger(__name__)


class PWMMPC(BaseMPC):
    """
    PWM/Continuous Model Predictive Controller using Gurobi.

    This implementation uses CONTINUOUS control variables [0, 1] instead of
    BINARY.
    """

    def __init__(
        self,
        satellite_params: Optional[
            Union[Dict[str, Any], SatellitePhysicalParams]
        ] = None,
        mpc_params: Optional[Union[Dict[str, Any], MPCParams]] = None,
    ):
        """
        Initialize PWM MPC controller.

        Args:
            satellite_params: Satellite physical parameters
            mpc_params: MPC configuration parameters
        """
        # Initialize base class
        super().__init__(satellite_params, mpc_params)

        # Build initial model structure
        self._init_model()

        # Performance optimizations - enable warm-start and tune QP solver
        self.model.setParam("Method", 2)  # Use Barrier (fast for QP)
        self.model.setParam("BarConvTol", 1e-4)  # Slightly looser (still good)
        self.model.setParam("Presolve", 1)  # Moderate presolve
        self.model.setParam("Threads", 1)  # Single thread (less overhead)

        if SatelliteConfig.VERBOSE_MPC:
            print("PWM (Continuous) MPC Controller Initialized")

    def _init_model(self):
        """
        Initialize Gurobi variables and constraints (Continuous Specific).

        Supports move blocking: consecutive timesteps share control decisions.
        """
        from src.satellite_control.config import mpc_params

        # Variables
        self.x = {}
        self.u = {}
        self.switch = {}

        # Slack variables for soft velocity constraints
        self.s_vel = {}

        # Move blocking configuration
        self.move_blocking_enabled = getattr(mpc_params, "MOVE_BLOCKING_ENABLED", False)
        if self.move_blocking_enabled:
            block_sizes = getattr(mpc_params, "MOVE_BLOCK_SIZES", [1] * self.M)
            # Build step->block mapping
            self.step_to_block = []
            block_idx = 0
            step = 0
            for size in block_sizes:
                for _ in range(size):
                    if step < self.M:
                        self.step_to_block.append(block_idx)
                        step += 1
                block_idx += 1
            # Pad if block_sizes didn't cover all steps
            while len(self.step_to_block) < self.M:
                self.step_to_block.append(block_idx - 1)
            self.num_blocks = block_idx
        else:
            # No blocking: each step is its own block
            self.step_to_block = list(range(self.M))
            self.num_blocks = self.M

        # State variables
        # Check if soft position constraints are enabled
        self.soft_pos_enabled = getattr(mpc_params, "SOFT_POSITION_CONSTRAINTS", False)

        for k in range(self.N + 1):
            for i in range(self.nx):
                lb, ub = -GRB.INFINITY, GRB.INFINITY
                if i < 2:  # Position
                    if not self.soft_pos_enabled:
                        # Hard position bounds
                        lb, ub = -self.position_bounds, self.position_bounds
                    # If soft, leave unbounded (enforced via soft constraint)
                elif i == 5:  # Angular velocity
                    lb, ub = (
                        -self.max_angular_velocity,
                        self.max_angular_velocity,
                    )
                # Note: Velocity (3,4) is unbounded here, managed by soft
                # constraints

                self.x[k, i] = self.model.addVar(lb=lb, ub=ub, name=f"x_{k}_{i}")

        # Slack vars for velocity (always non-negative)
        for k in range(self.N + 1):
            self.s_vel[k, 0] = self.model.addVar(lb=0.0, name=f"s_vel_x_{k}")
            self.s_vel[k, 1] = self.model.addVar(lb=0.0, name=f"s_vel_y_{k}")

        # Slack vars for soft position constraints
        self.s_pos = {}
        if self.soft_pos_enabled:
            for k in range(self.N + 1):
                self.s_pos[k, 0] = self.model.addVar(lb=0.0, name=f"s_pos_x_{k}")
                self.s_pos[k, 1] = self.model.addVar(lb=0.0, name=f"s_pos_y_{k}")

        # L1 Fuel-Optimal auxiliary variables: t[k,i] >= |u[k,i]|
        # Since u >= 0, we just need t >= u
        self.fuel_optimal_enabled = getattr(mpc_params, "FUEL_OPTIMAL_MODE", False)
        self.t_abs = {}
        if self.fuel_optimal_enabled:
            self.R_thrust_l1 = getattr(mpc_params, "R_THRUST_L1", 0.1)

        # Control variables - create per BLOCK (not per step if blocking)
        # u_block[block, thruster] = control decision for that block
        self.u_block = {}
        for b in range(self.num_blocks):
            for i in range(self.nu):
                self.u_block[b, i] = self.model.addVar(
                    lb=0.0, ub=1.0, vtype=GRB.CONTINUOUS, name=f"ub_{b}_{i}"
                )

        # Create u[] as aliases pointing to appropriate block for compatibility
        for k in range(self.M):
            block_idx = self.step_to_block[k]
            for i in range(self.nu):
                self.u[k, i] = self.u_block[block_idx, i]

        # Switching vars (still useful for penalizing rapid throttle changes)
        if self.R_switch > 0:
            for b in range(self.num_blocks):
                for i in range(self.nu):
                    # switch >= |u_block[b] - u_block[b-1]|
                    self.switch[b, i] = self.model.addVar(
                        lb=0.0, vtype=GRB.CONTINUOUS, name=f"sw_{b}_{i}"
                    )

        # L1 auxiliary variables: t_abs[k,i] >= u[k,i] (for L1 norm cost)
        if self.fuel_optimal_enabled:
            for k in range(self.M):
                for i in range(self.nu):
                    self.t_abs[k, i] = self.model.addVar(
                        lb=0.0, vtype=GRB.CONTINUOUS, name=f"t_{k}_{i}"
                    )

        self.model.update()

        # L1 constraints: t_abs >= u (since u >= 0, this captures |u|)
        if self.fuel_optimal_enabled:
            for k in range(self.M):
                for i in range(self.nu):
                    self.model.addConstr(
                        self.t_abs[k, i] >= self.u[k, i], name=f"l1_{k}_{i}"
                    )

        # Soft position constraints
        if self.soft_pos_enabled:
            pos_slack_penalty = getattr(mpc_params, "POSITION_SLACK_PENALTY", 1e5)
            self.pos_slack_penalty = pos_slack_penalty
            for k in range(self.N + 1):
                # X position: |x| <= bound + slack
                self.model.addConstr(
                    self.x[k, 0] - self.s_pos[k, 0] <= self.position_bounds,
                    name=f"spc_x_p_{k}",
                )
                self.model.addConstr(
                    -self.x[k, 0] - self.s_pos[k, 0] <= self.position_bounds,
                    name=f"spc_x_n_{k}",
                )
                # Y position: |y| <= bound + slack
                self.model.addConstr(
                    self.x[k, 1] - self.s_pos[k, 1] <= self.position_bounds,
                    name=f"spc_y_p_{k}",
                )
                self.model.addConstr(
                    -self.x[k, 1] - self.s_pos[k, 1] <= self.position_bounds,
                    name=f"spc_y_n_{k}",
                )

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

        self.dyn_constrs = []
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
        self.switch_constrs_k0 = []

        if self.R_switch > 0:
            for i in range(self.nu):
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

        # 4. Soft Velocity Constraints
        # |v| <= max_v + s_vel  =>  v - s <= max_v  AND  -v - s <= max_v
        self.vel_constrs = {}
        for k in range(self.N + 1):
            # VX (Index 3)
            self.vel_constrs[k, 0, "pos"] = self.model.addConstr(
                self.x[k, 3] - self.s_vel[k, 0] <= self.max_velocity,
                name=f"vc_x_p_{k}",
            )
            self.vel_constrs[k, 0, "neg"] = self.model.addConstr(
                -self.x[k, 3] - self.s_vel[k, 0] <= self.max_velocity,
                name=f"vc_x_n_{k}",
            )

            # VY (Index 4)
            self.vel_constrs[k, 1, "pos"] = self.model.addConstr(
                self.x[k, 4] - self.s_vel[k, 1] <= self.max_velocity,
                name=f"vc_y_p_{k}",
            )
            self.vel_constrs[k, 1, "neg"] = self.model.addConstr(
                -self.x[k, 4] - self.s_vel[k, 1] <= self.max_velocity,
                name=f"vc_y_n_{k}",
            )

    def update_velocity_limits(
        self, max_velocity: float, max_angular_velocity: float
    ) -> None:
        """
        Update velocity constraint limits (Override for Soft Constraints).
        """
        self.max_velocity = max_velocity
        self.max_angular_velocity = max_angular_velocity

        if not hasattr(self, "x"):
            return

        for k in range(self.N + 1):
            # Update Angular Velocity Bounds (Hard Constraint)
            self.x[k, 5].lb = -max_angular_velocity  # type: ignore
            self.x[k, 5].ub = max_angular_velocity  # type: ignore

            # Update Linear Velocity Soft Constraint RHS
            self.vel_constrs[k, 0, "pos"].RHS = max_velocity
            self.vel_constrs[k, 0, "neg"].RHS = max_velocity
            self.vel_constrs[k, 1, "pos"].RHS = max_velocity
            self.vel_constrs[k, 1, "neg"].RHS = max_velocity

        self.model.update()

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
        # NOTE: Reverted to continuous 0-1 scaling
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
        """
        Compute optimal control action.

        Args:
            x_current: Current state [x, y, vx, vy, theta, omega]
            x_target: Target state [x, y, vx, vy, theta, omega] (fallback if
                trajectory None)
            previous_thrusters: Previous control action
            x_target_trajectory: Optional reference trajectory of shape
                (N+1, 6)
        """
        # Prepare targets using common BaseMPC logic
        x_curr_mpc, targets_mpc, x_targ_mpc = self.prepare_targets(
            x_current, x_target, x_target_trajectory
        )

        # Linearize
        A, B = self.linearize_dynamics(x_curr_mpc)

        # Update Model
        # Constraint updates use the FIRST target or Trajectory[0] for
        # linearization reference?
        # Actually constraints usually use x_curr.
        # The _update_model_constraints inputs x_curr_mpc.
        # x_target passed to update_model_constraints is mainly for naming or
        # special constraints? Let's check `_update_model_constraints` impl.
        # It uses `x_curr_mpc` for Init constraints.
        # It doesn't seem to use x_target for constraints, only cost function
        # uses it.
        # Wait, `get_control_action` calls
        # `_update_model_constraints(x_curr_mpc=x_target...` in original code?
        # Line 231: `self._update_model_constraints(x_curr_mpc, A, B,
        # previous_thrusters)`
        # Wait, line 231 passes `x_curr_mpc` as first arg.
        # x_curr_mpc, ...)`
        # So it sets Init constraint to x_current. Correct.

        self._update_model_constraints(x_curr_mpc, A, B, previous_thrusters)

        # Update Objective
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
            # Get target for this step. If horizon exceeds trajectory, hold
            # last point.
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

        # Thrust cost: L1 (fuel-optimal) or L2 (smooth)
        if self.fuel_optimal_enabled:
            # L1 norm: sum(t_abs) - promotes sparse control
            for k in range(self.M):
                for i in range(self.nu):
                    obj.add(self.t_abs[k, i] * self.R_thrust_l1)
        elif self.R_thrust > 0:
            # L2 norm: sum(u²) - promotes smooth control
            for k in range(self.M):
                for i in range(self.nu):
                    obj.add(self.u[k, i] * self.u[k, i] * self.R_thrust)

        # Add Soft Velocity Constraint Penalty
        # High penalty to enforce constraints unless impossible
        SLACK_PENALTY = 1e6
        for k in range(self.N + 1):
            obj.add(self.s_vel[k, 0] * SLACK_PENALTY)
            obj.add(self.s_vel[k, 1] * SLACK_PENALTY)

        # Add Soft Position Constraint Penalty
        if self.soft_pos_enabled:
            for k in range(self.N + 1):
                obj.add(self.s_pos[k, 0] * self.pos_slack_penalty)
                obj.add(self.s_pos[k, 1] * self.pos_slack_penalty)

        self.model.setObjective(obj, GRB.MINIMIZE)

        # Explicitly update model to batch all changes before solve
        self.model.update()

        # Warm-start
        self.apply_warm_start(self.u, self.x)

        # Solve with profiling
        start_time = time.time()
        try:
            with mpc_profiler.measure("pwm_mpc.optimize"):
                self.model.optimize()
            solve_time = time.time() - start_time
            status = self.model.Status
        except Exception as e:
            solve_time = time.time() - start_time
            status = -1
            logger.error(f"Solver Error: {e}")

        # Check if we have a valid solution (SolCount > 0)
        # Even if status is TIME_LIMIT, we might not have a solution yet.
        if (
            status in [GRB.OPTIMAL, GRB.TIME_LIMIT, GRB.SUBOPTIMAL, 9]
            and self.model.SolCount > 0
        ):
            # --- DIFFERENCE FROM BINARY ---
            # Return continuous values [0, 1]
            u_opt = np.zeros(8, dtype=np.float64)  # Float array
            for i in range(8):
                val = self.u[0, i].X
                # Clip to [0, 1] just in case
                u_opt[i] = max(0.0, min(1.0, val))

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
            return self._get_fallback_control(x_curr_mpc, x_targ_mpc), {
                "status": status,
                "solve_time": solve_time,
                "solver_fallback": True,
                "status_name": "FAIL",
            }
