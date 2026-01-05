"""
Standard Model Predictive Control for Satellite Thruster System

Standard Gurobi implementation for reliable satellite control.
Uses scalar constraint generation and standard variable management.
"""

from src.satellite_control.config import SatelliteConfig


class SatelliteMPC:
    """
    Factory class for Satellite MPC Controller.

    Dispatches to either BinaryMPC (standard) or PWMMPC (continuous)
    based on configuration.
    """

    def __new__(cls, *args, **kwargs):
        """
        Factory method to return appropriate MPC instance.
        """
        # Determine MPC type from config or kwargs
        mpc_type = "BINARY"

        # Check if mpc_params passed in kwargs
        if "mpc_params" in kwargs and kwargs["mpc_params"] is not None:
            params = kwargs["mpc_params"]
            if hasattr(params, "mpc_type"):
                mpc_type = params.mpc_type
            else:
                mpc_type = params.get("mpc_type", "BINARY")
        else:
            # Check global config
            # Use new AppConfig if available
            try:
                mpc_type = SatelliteConfig.get_app_config().mpc.mpc_type
            except Exception:
                mpc_type = getattr(SatelliteConfig, "MPC_TYPE", "BINARY")

        if mpc_type == "PWM":
            from src.satellite_control.control.pwm_mpc import PWMMPC

            if SatelliteConfig.VERBOSE_MPC:
                print("SatelliteMPC Factory: Initializing PWM (Continuous) MPC")
            return PWMMPC(*args, **kwargs)
        else:
            from src.satellite_control.control.binary_mpc import BinaryMPC

            if SatelliteConfig.VERBOSE_MPC:
                print("SatelliteMPC Factory: Initializing Binary (Standard) MPC")
            return BinaryMPC(*args, **kwargs)
