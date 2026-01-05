"""
Unit tests for MPC controller (refactored).

Tests the BinaryMPC and BaseMPC classes which provide Model Predictive Control
for satellite thruster systems using linearized dynamics.
"""

from unittest.mock import MagicMock

import numpy as np
import pytest

from src.satellite_control.control.binary_mpc import BinaryMPC


class TestMPCControllerInitialization:
    """Test MPC controller initialization."""

    def test_default_initialization(self):
        """Test that MPC controller can be initialized with default parameters."""
        mpc = BinaryMPC()

        # Check that key attributes are initialized
        assert mpc.total_mass > 0
        assert mpc.moment_of_inertia > 0
        assert mpc.N > 0  # Prediction horizon
        assert mpc.M > 0  # Control horizon
        assert mpc.dt > 0
        assert mpc.nx == 6  # State dimension
        assert mpc.nu == 8  # Control dimension

    def test_custom_parameters_initialization(self):
        """Test initialization with custom satellite and MPC parameters."""
        satellite_params = {
            "mass": 25.0,
            "inertia": 0.35,
            "thruster_positions": {i: (0.145, 0.145) for i in range(1, 9)},
            "thruster_directions": {i: (1.0, 0.0) for i in range(1, 9)},
            "thruster_forces": {i: 0.5 for i in range(1, 9)},
        }

        mpc_params = {
            "prediction_horizon": 20,
            "control_horizon": 15,
            "dt": 0.05,
            "Q_pos": 1000.0,
            "Q_vel": 2000.0,
            "Q_ang": 1500.0,
            "Q_angvel": 1800.0,
            "R_thrust": 2.0,
            "R_switch": 5.0,
            "max_velocity": 0.2,
            "max_angular_velocity": np.pi,
            "position_bounds": 5.0,
            "solver_time_limit": 0.1,
            "damping_zone": 0.3,
            "velocity_threshold": 0.02,
            "max_velocity_weight": 5000.0,
        }

        mpc = BinaryMPC(satellite_params, mpc_params)

        assert mpc.total_mass == 25.0
        assert mpc.moment_of_inertia == 0.35
        assert mpc.N == 20
        assert mpc.M == 15
        assert mpc.dt == 0.05
        # R_thrust is not stored directly as a property in previous implementation logic
        # but R_switch is.
        assert mpc.R_switch == 5.0

    def test_thruster_precomputation(self):
        """Test that thruster forces and torques are precomputed."""
        mpc = BinaryMPC()

        # Check that body frame forces are computed
        assert mpc.body_frame_forces.shape == (8, 2)
        assert mpc.thruster_torques.shape == (8,)

        # Check that forces are non-zero for at least some thrusters
        assert np.any(mpc.body_frame_forces != 0)


class TestLinearizationAndDynamics:
    """Test linearization of satellite dynamics."""

    def test_linearize_dynamics_at_zero_angle(self):
        """Test linearization around zero angle."""
        mpc = BinaryMPC()

        # State: [x, y, theta, vx, vy, omega] in MPC internal format
        x_current = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])

        A, B = mpc.linearize_dynamics(x_current)

        # Check matrix dimensions
        assert A.shape == (6, 6)
        assert B.shape == (6, 8)

        # Check A is identity + simple integrator structure
        assert A[0, 0] == 1.0
        assert A[0, 3] == mpc.dt  # x += vx * dt
        assert A[1, 4] == mpc.dt  # y += vy * dt
        assert A[2, 5] == mpc.dt  # theta += omega * dt

    def test_linearize_dynamics_at_nonzero_angle(self):
        """Test linearization at non-zero angle (affects B matrix)."""
        mpc = BinaryMPC()

        # State at 45 degrees
        x_current = np.array([1.0, 1.0, np.pi / 4, 0.1, 0.1, 0.0])

        A, B = mpc.linearize_dynamics(x_current)

        # A matrix should have same structure regardless of angle
        assert A.shape == (6, 6)
        assert A[0, 3] == mpc.dt

        # B matrix should reflect body-to-world frame rotation
        # Check that B is non-zero
        assert np.any(B != 0)

    def test_linearization_caching(self):
        """Test that linearization results are cached."""
        mpc = BinaryMPC()

        x_current = np.array([0.0, 0.0, 0.5, 0.0, 0.0, 0.0])

        # First call - cache miss
        A1, B1 = mpc.linearize_dynamics(x_current)

        # Check cache is populated
        assert len(mpc._linearization_cache) > 0

        # Second call - cache hit (same quantized angle)
        A2, B2 = mpc.linearize_dynamics(x_current)

        # Should return cached values
        assert np.array_equal(A1, A2)
        assert np.array_equal(B1, B2)


class TestStateFormatConversion:
    """Test state format conversion (implicit in get_control_action)."""

    def test_get_control_action_runs(self):
        """Test that get_control_action runs without error."""
        mpc = BinaryMPC()

        # Setup mocks to avoid Gurobi solve
        mpc.model = MagicMock()
        mpc.model.Status = 2  # OPTIMAL
        mpc.model.SolCount = 1  # Has a solution
        mpc.model.optimize = MagicMock()

        # Mock Variables
        mpc.u = {}
        for k in range(mpc.M):
            for i in range(mpc.nu):
                var = MagicMock()
                var.X = 0.0
                mpc.u[k, i] = var

        # Mock state variables (for state trajectory warm-start)
        mpc.x = {}
        for k in range(mpc.N + 1):
            for i in range(mpc.nx):
                var = MagicMock()
                var.X = 0.0
                mpc.x[k, i] = var

        # Mock Constraints map (so update doesn't fail)
        mpc.dyn_constrs_map = {}
        for k in range(mpc.M):
            for i in range(mpc.nx):
                mpc.dyn_constrs_map[(k, i)] = MagicMock()

        mpc.init_constrs = [MagicMock() for _ in range(mpc.nx)]
        if mpc.R_switch > 0:
            mpc.switch_constrs_k0 = [(MagicMock(), MagicMock()) for _ in range(mpc.nu)]

        # Simulation format: [x, y, vx, vy, theta, omega]
        x_sim = np.array([1.0, 2.0, 0.1, 0.2, np.pi / 4, 0.05])
        x_target_sim = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])

        # Call get_control_action
        u_optimal, info = mpc.get_control_action(x_sim, x_target_sim)

        # Verify output structure
        assert u_optimal is not None
        assert len(u_optimal) == 8


class TestFallbackControl:
    """Test fallback controller when MPC fails."""

    def test_fallback_control_logic(self):
        """Test fallback control logic."""
        mpc = BinaryMPC()

        # MPC format: [x, y, theta, vx, vy, omega]
        # x_current needs to align with fallback logic

        # Case 1: Positive X error
        x_current = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        x_target = np.array([1.0, 0.0, 0.0, 0.0, 0.0, 0.0])

        # Fallback expects MPC format inputs as per implementation
        u_fallback = mpc._get_fallback_control(x_current, x_target)

        # Should have some activation
        assert np.any(u_fallback != 0)


class TestPerformanceTracking:
    """Test performance statistics tracking."""

    def test_solve_time_tracking(self):
        """Test that solve times are tracked."""
        mpc = BinaryMPC()

        # Manually add solve times
        mpc.solve_times = [0.01, 0.02, 0.03]

        stats = mpc.get_performance_stats()

        assert "mean_solve_time" in stats
        assert stats["mean_solve_time"] == pytest.approx(0.02)


if __name__ == "__main__":
    pytest.main([__file__, "-v"])
