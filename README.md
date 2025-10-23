# Rotor Dynamics Toolkit

Numerical and analytical rotor models (momentum theory + blade element theory) that feed the rest of the flight-control stack.

## Goals
- Derive thrust/torque **coefficients** for rotor/prop combinations using:
  - Momentum theory (hover + axial inflow)
  - Blade element theory (section lift/drag, induced velocity)
- Produce reusable parameter sets for:
  - `dynamic_models/` (first-principles quadrotor plant)
  - `AeroDynControlRig/` (OpenGL simulator + INS loop)
  - `ThrustStand/` (validation against physical measurements)
- Maintain lookup tables and scripts for sweeping RPM, pitch, and air density.

## Planned Layout

```
rotorDynamics/
├── docs/           # Derivations, validation notes, references
├── scripts/        # Python/Julia/MATLAB tooling for coefficient sweeps
├── datasets/       # CSV/JSON lookup tables (Ct, Cq, power curves)
├── src/            # C/C++ modules exportable to dynamic_models/AeroDyn
└── tests/          # Unit/regression tests against thrust stand data
```

## Connections
- `AeroDynControlRig/` consumes the generated coefficients for real-time simulation.
- `dynamic_models/` uses the same data to stay in sync with the rig.
- `ThrustStand/` supplies measurement data to validate/update the theoretical models.
- `DroneTestRig/` is the mechanical platform for hardware-in-the-loop tests of the modelled propulsion system.

*Under active construction. Contributions and experimental data welcome.*
