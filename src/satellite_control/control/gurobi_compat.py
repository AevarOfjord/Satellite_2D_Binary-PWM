"""
Helpers for optional Gurobi support.

This keeps solver imports out of the package's hard import path so the project
can be installed and inspected without a local Gurobi setup.
"""

from __future__ import annotations

from functools import lru_cache

GUROBI_IMPORT_ERROR: Exception | None = None

try:
    import gurobipy as gp
    from gurobipy import GRB

    GUROBI_AVAILABLE = True
except Exception as exc:  # pragma: no cover - depends on local environment
    gp = None
    GRB = None
    GUROBI_AVAILABLE = False
    GUROBI_IMPORT_ERROR = exc


def require_gurobi() -> None:
    """Raise a clear runtime error when solver support is unavailable."""
    if GUROBI_AVAILABLE:
        return

    raise RuntimeError(
        "Gurobi support is optional and is not available in this environment. "
        "Install it with `pip install -e \".[gurobi]\"` or `pip install "
        "gurobipy`, then provide your own license via `GRB_LICENSE_FILE` or "
        "a local `gurobi.lic` file."
    ) from GUROBI_IMPORT_ERROR


@lru_cache(maxsize=1)
def can_start_gurobi_env() -> bool:
    """Return True only when Gurobi is importable and a license can start."""
    if not GUROBI_AVAILABLE:
        return False

    env = None
    try:
        env = gp.Env(empty=True)
        env.setParam("OutputFlag", 0)
        env.start()
        return True
    except Exception:
        return False
    finally:
        if env is not None:
            try:
                env.dispose()
            except Exception:
                pass
