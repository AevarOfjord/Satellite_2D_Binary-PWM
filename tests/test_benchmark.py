"""
Performance benchmark tests for MPC components.

Run with: pytest tests/test_benchmark.py --benchmark-only
"""

import time

import numpy as np
import pytest

# Check if pytest-benchmark is available
try:
    import pytest_benchmark  # noqa: F401

    BENCHMARK_AVAILABLE = True
except ImportError:
    BENCHMARK_AVAILABLE = False


@pytest.mark.skipif(not BENCHMARK_AVAILABLE, reason="pytest-benchmark not installed")
class TestMPCBenchmarks:
    """Benchmark tests for MPC solver performance."""

    @pytest.fixture
    def pwm_mpc(self):
        """Create a PWMMPC instance for benchmarking."""
        from src.satellite_control.control.pwm_mpc import PWMMPC

        return PWMMPC()

    @pytest.fixture
    def sample_state(self):
        """Sample state vector for testing."""
        # Simulation format: [x, y, vx, vy, theta, omega]
        return np.array([0.5, 0.3, 0.01, 0.02, 0.1, 0.001])

    @pytest.fixture
    def target_state(self):
        """Sample target state for testing."""
        return np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])

    def test_mpc_solve_time(self, benchmark, pwm_mpc, sample_state, target_state):
        """Benchmark MPC solve time.

        This test tracks the solver performance over time.
        Target: < 5ms per solve for real-time control.
        """

        def solve():
            u, info = pwm_mpc.get_control_action(sample_state, target_state)
            return u

        result = benchmark(solve)
        assert result is not None
        assert len(result) == 8

    def test_linearization_time(self, benchmark, pwm_mpc, sample_state):
        """Benchmark dynamics linearization time."""
        from src.satellite_control.utils.state_converter import StateConverter

        x_mpc = StateConverter.sim_to_mpc(sample_state)

        def linearize():
            return pwm_mpc.linearize_dynamics(x_mpc)

        result = benchmark(linearize)
        assert result is not None


@pytest.mark.skipif(not BENCHMARK_AVAILABLE, reason="pytest-benchmark not installed")
class TestStateConverterBenchmarks:
    """Benchmark tests for state converter."""

    def test_sim_to_mpc_conversion(self, benchmark):
        """Benchmark state format conversion."""
        from src.satellite_control.utils.state_converter import StateConverter

        sim_state = np.array([1.0, 2.0, 0.1, 0.2, 0.5, 0.01])

        result = benchmark(StateConverter.sim_to_mpc, sim_state)
        assert result is not None
        assert len(result) == 6

    def test_trajectory_conversion(self, benchmark):
        """Benchmark trajectory conversion (100 points)."""
        from src.satellite_control.utils.state_converter import StateConverter

        trajectory = np.random.randn(100, 6)

        result = benchmark(StateConverter.sim_to_mpc_trajectory, trajectory)
        assert result is not None
        assert result.shape == (100, 6)


@pytest.mark.skipif(not BENCHMARK_AVAILABLE, reason="pytest-benchmark not installed")
class TestThrusterManagerBenchmarks:
    """Benchmark tests for thruster manager."""

    @pytest.fixture
    def thruster_manager(self):
        """Create ThrusterManager instance."""
        from src.satellite_control.core.thruster_manager import ThrusterManager

        return ThrusterManager(num_thrusters=8)

    def test_set_thruster_pattern(self, benchmark, thruster_manager):
        """Benchmark thruster pattern update."""
        pattern = np.array([0.5, 0.3, 0.0, 1.0, 0.8, 0.2, 0.0, 0.6])

        def update_pattern():
            thruster_manager.set_thruster_pattern(pattern, simulation_time=0.0)

        benchmark(update_pattern)


# ============================================================================
# Regression Detection Tests
# ============================================================================


class TestMPCRegressionDetection:
    """
    Tests to detect performance regressions in MPC solver.

    These tests fail if MPC solve time exceeds thresholds, alerting to
    performance degradation.
    """

    # Thresholds (in seconds)
    # Based on baseline measurements: p50=10.3ms, p95=12ms, max=12.4ms
    # Set thresholds with ~50% margin to detect significant regressions
    MPC_SOLVE_THRESHOLD_P50 = 0.015  # 15ms median (baseline ~10ms)
    MPC_SOLVE_THRESHOLD_P95 = 0.030  # 30ms 95th percentile
    MPC_SOLVE_THRESHOLD_MAX = 0.050  # 50ms max (control interval)

    @pytest.fixture
    def pwm_mpc(self):
        """Create a PWMMPC instance."""
        from src.satellite_control.control.pwm_mpc import PWMMPC

        return PWMMPC()

    def test_mpc_solve_time_within_threshold(self, pwm_mpc):
        """
        Test that MPC solve time stays within acceptable bounds.

        Runs 20 solves and checks statistics against thresholds.
        This detects regressions that would break real-time control.
        """
        # Sample states - varying positions and angles
        np.random.seed(42)

        solve_times = []
        for i in range(20):
            # Generate realistic state variations
            x_current = np.array(
                [
                    0.5 * np.random.randn(),  # x
                    0.5 * np.random.randn(),  # y
                    0.05 * np.random.randn(),  # vx
                    0.05 * np.random.randn(),  # vy
                    np.random.uniform(-np.pi, np.pi),  # theta
                    0.1 * np.random.randn(),  # omega
                ]
            )
            x_target = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])

            start = time.perf_counter()
            u, info = pwm_mpc.get_control_action(x_current, x_target)
            elapsed = time.perf_counter() - start

            solve_times.append(elapsed)

            # Verify solution is valid
            assert u is not None
            assert len(u) == 8
            assert all(0.0 <= v <= 1.0 for v in u)

        # Calculate statistics
        solve_times = np.array(solve_times)
        p50 = np.percentile(solve_times, 50)
        p95 = np.percentile(solve_times, 95)
        max_time = np.max(solve_times)

        # Report stats for debugging
        print("\nMPC Solve Time Stats (20 iterations):")
        print(
            f"  Median (p50): {p50*1000:.2f}ms "
            f"(threshold: {self.MPC_SOLVE_THRESHOLD_P50*1000:.0f}ms)"
        )
        print(
            f"  P95: {p95*1000:.2f}ms "
            f"(threshold: {self.MPC_SOLVE_THRESHOLD_P95*1000:.0f}ms)"
        )
        print(
            f"  Max: {max_time*1000:.2f}ms "
            f"(threshold: {self.MPC_SOLVE_THRESHOLD_MAX*1000:.0f}ms)"
        )

        # Assert thresholds
        assert p50 < self.MPC_SOLVE_THRESHOLD_P50, (
            f"MPC median solve time {p50*1000:.2f}ms exceeds threshold "
            f"{self.MPC_SOLVE_THRESHOLD_P50*1000:.0f}ms"
        )
        assert p95 < self.MPC_SOLVE_THRESHOLD_P95, (
            f"MPC p95 solve time {p95*1000:.2f}ms exceeds threshold "
            f"{self.MPC_SOLVE_THRESHOLD_P95*1000:.0f}ms"
        )
        assert max_time < self.MPC_SOLVE_THRESHOLD_MAX, (
            f"MPC max solve time {max_time*1000:.2f}ms exceeds threshold "
            f"{self.MPC_SOLVE_THRESHOLD_MAX*1000:.0f}ms"
        )

    def test_mpc_trajectory_following_performance(self, pwm_mpc):
        """
        Test MPC performance with trajectory following.

        Trajectory mode may be slower due to additional computations.
        """
        x_current = np.array([0.5, 0.3, 0.01, 0.02, 0.5, 0.01])
        x_target = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])

        # Create a simple trajectory
        N = pwm_mpc.N
        trajectory = np.zeros((N + 1, 6))
        for k in range(N + 1):
            alpha = k / N
            trajectory[k] = (1 - alpha) * x_current + alpha * x_target

        solve_times = []
        for _ in range(10):
            start = time.perf_counter()
            u, info = pwm_mpc.get_control_action(
                x_current, x_target, x_target_trajectory=trajectory
            )
            elapsed = time.perf_counter() - start
            solve_times.append(elapsed)

        max_time = max(solve_times)

        # Trajectory mode allowed slightly more time
        trajectory_threshold = self.MPC_SOLVE_THRESHOLD_MAX * 1.2  # 20% margin

        assert max_time < trajectory_threshold, (
            f"MPC trajectory solve time {max_time*1000:.2f}ms exceeds threshold "
            f"{trajectory_threshold*1000:.0f}ms"
        )

    @pytest.mark.slow
    def test_mpc_memory_stability_long_run(self, pwm_mpc):
        """
        Test that MPC doesn't leak memory over many iterations.

        Marked slow - runs 100 solves and checks memory growth.
        """
        import sys

        x_current = np.array([0.5, 0.3, 0.01, 0.02, 0.5, 0.01])
        x_target = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])

        # Get initial reference count of MPC model
        initial_refcount = sys.getrefcount(pwm_mpc.model)

        for i in range(100):
            u, info = pwm_mpc.get_control_action(x_current, x_target)

            # Vary state slightly each iteration
            x_current = x_current + 0.001 * np.random.randn(6)

        final_refcount = sys.getrefcount(pwm_mpc.model)

        # Reference count should not grow significantly
        refcount_growth = final_refcount - initial_refcount
        assert refcount_growth < 10, (
            f"Model reference count grew by {refcount_growth} over 100 solves - "
            "possible memory leak"
        )

        # Solve times should remain stable
        recent_times = (
            pwm_mpc.solve_times[-20:]
            if len(pwm_mpc.solve_times) >= 20
            else pwm_mpc.solve_times
        )
        if len(recent_times) >= 2:
            time_std = np.std(recent_times)
            assert time_std < 0.010, (  # 10ms std dev max
                f"Solve time variance {time_std*1000:.2f}ms is too high - "
                "performance may be degrading"
            )
