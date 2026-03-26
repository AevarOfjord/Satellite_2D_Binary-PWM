Satellite Thruster Control System
=================================

Model Predictive Control system for satellite thruster control with MuJoCo physics simulation.

.. toctree::
   :maxdepth: 2
   :caption: User Guide

   ARCHITECTURE
   DEVELOPMENT_GUIDE
   TESTING_GUIDE
   TROUBLESHOOTING

.. toctree::
   :maxdepth: 2
   :caption: API Reference

   api/modules

.. toctree::
   :maxdepth: 1
   :caption: Additional Documentation

   SIMULATION_LOOP
   CSV_FORMAT
   PHYSICS_COMPARISON


Quick Start
-----------

Installation
^^^^^^^^^^^^

.. code-block:: bash

   # Clone repository
   git clone https://github.com/AevarOfjord/Satellite_2D_Binary-PWM.git
   cd Satellite_2D_Binary-PWM

   # Create virtual environment
   python -m venv venv
   source venv/bin/activate

   # Install base package
   pip install -e .

   # Optional: install solver-backed simulation support
   pip install -e ".[gurobi]"

   # Optional: install development tooling
   pip install -e ".[dev]"

Running a Simulation
^^^^^^^^^^^^^^^^^^^^

.. code-block:: bash

   satellite-sim run


Key Components
--------------

**MPC Controllers**
   - ``PWMMPC``: Continuous PWM controller with L1 fuel-optimal mode
   - ``BinaryMPC``: Binary (on/off) thruster controller

**Simulation**
   - ``SatelliteMPCLinearizedSimulation``: Main simulation class
   - ``ThrusterManager``: Thruster valve physics

**Testing**
   - ``MonteCarloRunner``: Statistical analysis framework


Indices and tables
==================

* :ref:`genindex`
* :ref:`modindex`
* :ref:`search`
