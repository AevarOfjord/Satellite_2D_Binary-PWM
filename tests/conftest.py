"""
Pytest configuration and shared fixtures.

This file provides common fixtures and configuration for all tests.
"""

import sys
from pathlib import Path
from unittest.mock import MagicMock

import matplotlib.pyplot as plt
import numpy as np
import pytest

# Add project root to path
project_root = Path(__file__).parent.parent
sys.path.insert(0, str(project_root))

# Import after path setup
from src.satellite_control.config import SatelliteConfig  # noqa: E402
from src.satellite_control.control.gurobi_compat import can_start_gurobi_env  # noqa: E402


# ============================================================================
# Configuration Reset Fixture
# ============================================================================


@pytest.fixture(autouse=True)
def fresh_config():
    """
    Reset SatelliteConfig to clean state before AND after each test.

    This fixture addresses the mutable class attribute anti-pattern by
    ensuring tests don't pollute each other's state.
    """
    SatelliteConfig.reset()
    yield SatelliteConfig
    SatelliteConfig.reset()


# ============================================================================
# Configuration Fixtures
# ============================================================================


@pytest.fixture
def satellite_params():
    """Provide standard satellite parameters for testing."""
    return {
        "mass": 23.09,
        "inertia": 0.312,
        "size": 0.29,
        "thruster_forces": [0.45] * 8,
        "thruster_positions": {
            1: (0.145, 0.145),
            2: (0.145, -0.145),
            3: (-0.145, -0.145),
            4: (-0.145, 0.145),
            5: (0.145, 0.0),
            6: (0.0, -0.145),
            7: (-0.145, 0.0),
            8: (0.0, 0.145),
        },
        "thruster_directions": {
            1: (-1, 0),
            2: (0, 1),
            3: (1, 0),
            4: (0, -1),
            5: (0, -1),
            6: (1, 0),
            7: (0, 1),
            8: (-1, 0),
        },
        "damping_linear": 0.60,
        "damping_angular": 0.035,
    }


@pytest.fixture
def mpc_params():
    """Provide standard MPC parameters for testing."""
    return {
        "prediction_horizon": 15,
        "control_horizon": 12,
        "dt": 0.06,
        "q_position": 1000.0,
        "q_velocity": 1750.0,
        "q_angle": 1000.0,
        "q_angular_velocity": 1500.0,
        "r_thrust": 1.0,
        "r_switch": 0.0,
        "max_velocity": 0.15,
        "max_angular_velocity": np.pi / 2,
        "position_bounds": 3.0,
        "solver_time_limit": 0.05,
    }


# ============================================================================
# State Fixtures
# ============================================================================


@pytest.fixture
def zero_state():
    """Provide a zero state vector."""
    return np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])


@pytest.fixture
def sample_state():
    """Provide a sample non-zero state."""
    return np.array([1.0, 0.5, np.pi / 4, 0.1, 0.05, 0.1])


@pytest.fixture
def target_state():
    """Provide a typical target state."""
    return np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])


# ============================================================================
# Mock Fixtures
# ============================================================================


@pytest.fixture
def mock_gurobi_model():
    """Provide a mock Gurobi model for testing without solver."""
    model = MagicMock()
    model.status = 2  # OPTIMAL
    model.ObjVal = 0.0
    model.Runtime = 0.01

    # Mock variables
    mock_vars = []
    for _i in range(8):  # 8 thrusters
        var = MagicMock()
        var.X = 0.0  # Solution value
        mock_vars.append(var)

    model.getVars.return_value = mock_vars
    model.optimize.return_value = None

    return model


@pytest.fixture
def mock_motion_capture():
    """Provide mock motion capture data."""
    data = MagicMock()
    data.position = (0.0, 0.0)
    data.orientation = 0.0
    data.timestamp = 0.0
    return data


# ============================================================================
# Test Data Fixtures
# ============================================================================


@pytest.fixture
def thruster_command_valid():
    """Provide a valid thruster command."""
    return np.array([1, 0, 1, 0, 1, 0, 1, 0])


@pytest.fixture
def thruster_command_all_on():
    """Provide an all-thrusters-on command."""
    return np.array([1, 1, 1, 1, 1, 1, 1, 1])


@pytest.fixture
def thruster_command_all_off():
    """Provide an all-thrusters-off command."""
    return np.array([0, 0, 0, 0, 0, 0, 0, 0])


# ============================================================================
# File/Path Fixtures
# ============================================================================


@pytest.fixture
def temp_data_dir(tmp_path):
    """Provide a temporary directory for test data."""
    data_dir = tmp_path / "test_data"
    data_dir.mkdir()
    return data_dir


@pytest.fixture
def sample_csv_data(temp_data_dir):
    """Create a sample CSV file for testing visualization."""
    import pandas as pd

    data = {
        "Step": [0, 1, 2],
        "Control_Time": [0.0, 0.06, 0.12],
        "Current_X": [0.0, 0.1, 0.2],
        "Current_Y": [0.0, 0.05, 0.1],
        "Current_Yaw": [0.0, 0.1, 0.2],
        "Target_X": [1.0, 1.0, 1.0],
        "Target_Y": [1.0, 1.0, 1.0],
        "Target_Yaw": [0.0, 0.0, 0.0],
        "Command_Vector": ["[0,0,0,0,0,0,0,0]"] * 3,
    }

    df = pd.DataFrame(data)
    csv_path = temp_data_dir / "test_data.csv"
    df.to_csv(csv_path, index=False)

    return csv_path


# ============================================================================
# Pytest Configuration Hooks
# ============================================================================


def pytest_configure(config):
    """Configure pytest with custom settings."""
    config.addinivalue_line("markers", "unit: mark test as a unit test")
    config.addinivalue_line("markers", "integration: mark test as an integration test")
    config.addinivalue_line("markers", "hardware: mark test as requiring hardware")
    config.addinivalue_line("markers", "slow: mark test as slow running")
    config.addinivalue_line(
        "markers",
        "requires_gurobi: mark test as requiring a working Gurobi installation",
    )


def pytest_collection_modifyitems(config, items):
    """Modify test collection to add markers automatically."""
    solver_test_paths = {
        "tests/e2e/test_simulation_runner.py",
        "tests/test_benchmark.py",
        "tests/test_factories.py",
        "tests/test_integration_missions.py",
        "tests/test_mpc_controller.py",
    }
    gurobi_ready = can_start_gurobi_env()

    for item in items:
        # Add 'unit' marker to tests in test_unit_* files
        if "test_unit_" in item.nodeid:
            item.add_marker(pytest.mark.unit)

        # Add 'integration' marker to tests in test_integration_* files
        if "test_integration_" in item.nodeid:
            item.add_marker(pytest.mark.integration)

        # Add 'hardware' marker to hardware tests
        if "hardware" in item.nodeid.lower():
            item.add_marker(pytest.mark.hardware)

        item_path = item.nodeid.split("::", 1)[0]
        if item_path in solver_test_paths:
            item.add_marker(pytest.mark.requires_gurobi)

        if not gurobi_ready and "requires_gurobi" in item.keywords:
            item.add_marker(
                pytest.mark.skip(
                    reason="requires a working local Gurobi installation and license"
                )
            )


@pytest.fixture(autouse=True)
def cleanup_matplotlib():
    """Automatically close all matplotlib figures after each test."""
    yield
    plt.close("all")
