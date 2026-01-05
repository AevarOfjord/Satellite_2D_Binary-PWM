"""
MPC Runner Module

Encapsulates the high-level control loop logic:
1. State measurement (with noise)
2. MPC solver invocation
3. Control action processing (handling limits, fallbacks)
"""

import time
import numpy as np
from typing import Tuple, Dict, Any, Optional
import logging

from src.satellite_control.control.base_mpc import BaseMPC

logger = logging.getLogger(__name__)


class MPCRunner:
    """
    Executes the MPC control strategy.

    Decoupled from simulation physics loop. Manages its own state including
    previous thruster commands and command history for warm-start.
    """

    def __init__(self, controller: BaseMPC, state_validator=None):
        """
        Args:
            controller: Instance of configured MPC controller (Binary/PWM)
            state_validator: Optional validator to apply sensor noise
        """
        self.controller = controller
        self.state_validator = state_validator

        # Internal state management
        self.previous_thrusters = np.zeros(8, dtype=np.float64)
        self.command_history: list = []
        self.call_count = 0

    def compute_control_action(
        self,
        true_state: np.ndarray,
        target_state: np.ndarray,
        previous_thrusters: np.ndarray,
        target_trajectory: Optional[np.ndarray] = None,
    ) -> Tuple[np.ndarray, Dict[str, Any], float, float]:
        """
        Compute the next control action based on current state.

        Returns:
            Tuple of:
            - thruster_action (np.ndarray): The computed command [8,]
            - mpc_info (dict): Solver metadata
            - mpc_computation_time (float): Time taken in seconds
            - command_sent_time (float): Timestamp when command was finalized
        """

        # 1. Apply Sensor Noise (Simulate OptiTrack/IMU imperfections)
        if self.state_validator:
            # Note: validator logic expects lists or arrays?
            # Simulation.get_noisy_state does:
            # return self.state_validator.apply_sensor_noise(true_state)
            measured_state = self.state_validator.apply_sensor_noise(true_state)
        else:
            measured_state = true_state

        # 2. Run Controller
        start_compute_time = time.time()

        try:
            thruster_action, mpc_info = self.controller.get_control_action(
                measured_state,
                target_state,
                previous_thrusters,
                x_target_trajectory=target_trajectory,
            )
        except TypeError:
            # Fallback for controllers that don't accept trajectory
            # yet
            logger.warning(
                "Controller does not support trajectory! " "Falling back to setpoint."
            )
            thruster_action, mpc_info = self.controller.get_control_action(
                measured_state, target_state, previous_thrusters
            )

        end_compute_time = time.time()
        mpc_computation_time = end_compute_time - start_compute_time
        command_sent_time = end_compute_time

        # 3. Post-process Action
        if thruster_action is not None:
            # Ensure shape is 1D [8,]
            if thruster_action.ndim == 2:
                thruster_action = thruster_action[0, :]

            # Validate size - must be 8 thrusters
            if len(thruster_action) != 8:
                logger.error(
                    f"Invalid thruster array size {len(thruster_action)}, "
                    "expected 8. Defaulting to zero thrust."
                )
                thruster_action = np.zeros(8, dtype=np.float64)
            else:
                # Enforce bounds
                thruster_action = np.clip(thruster_action, 0.0, 1.0).astype(np.float64)
        else:
            # Fallback if controller failed completely (should return
            # fallback though)
            thruster_action = np.zeros(8, dtype=np.float64)
            logger.error("Controller returned None! Defaulting to zero thrust.")

        # Update internal state
        self.previous_thrusters = thruster_action.copy()
        self.command_history.append(thruster_action.copy())
        self.call_count += 1

        return (
            thruster_action,
            mpc_info,
            mpc_computation_time,
            command_sent_time,
        )

    def reset(self) -> None:
        """Reset runner state for a new simulation run."""
        self.previous_thrusters = np.zeros(8, dtype=np.float64)
        self.command_history.clear()
        self.call_count = 0

    def get_previous_thrusters(self) -> np.ndarray:
        """Get last commanded thruster pattern for MPC warm-start."""
        return self.previous_thrusters.copy()
