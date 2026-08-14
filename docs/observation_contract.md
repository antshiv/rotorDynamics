# Rotor Observation Contract

`rotorDynamics` uses one steady-state observation format for physical tests and
simulation. The source changes; the dimensions and signs do not.

## CSV schema

```csv
schema_version,source,run_id,propeller_id,diameter_m,angular_speed_rad_s,air_density_kg_m3,axial_velocity_m_s,thrust_n,torque_nm,electrical_power_w,temperature_c
1,thrust_stand,run-001,prop-10x45,0.254,628.3185307,1.225,0.0,4.92,0.081,145.0,21.4
1,openfoam,case-001,prop-10x45,0.254,628.3185307,1.225,0.0,4.76,0.078,,
```

Required fitting fields are `diameter_m`, `angular_speed_rad_s`,
`air_density_kg_m3`, `thrust_n`, and `torque_nm`. Empty optional fields remain
empty rather than being replaced with zero.

## Coordinate and sign contract

- SI units are mandatory.
- Angular speed is a non-negative magnitude in radians per second.
- Thrust is positive in the rotor's declared positive axis.
- Torque is the non-negative shaft reaction magnitude. Rotation direction is a
  separate vehicle-geometry property.
- Air density belongs to each observation; it must not be assumed later.
- A steady-state observation is accepted only after rotor speed and measured
  loads have settled under a documented criterion.

## Provenance

Each exported dataset should travel with a manifest containing:

- Git commit and tool or firmware version.
- Propeller geometry revision and material.
- Motor, ESC, supply voltage, and sensor calibration identifiers for rig data.
- Mesh, turbulence model, boundary conditions, convergence residuals, and
  solver version for CFD data.
- Raw artifact checksum.

The fitted coefficients are derived artifacts. Raw observations remain the
authority and must never be overwritten by a fit.
