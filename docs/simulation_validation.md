# Simulation And Rig Validation

The objective is not to make OpenFOAM part of the embedded runtime. It is to
produce independent evidence that can improve or reject the reduced C model.

## Closed-loop artifact flow

```text
blade specification
  |---> parametric geometry ---> OpenFOAM fields and integrated loads
  |---> momentum/BEMT model --------------------------|
                                                       v
                                  fitted C_T/C_Q and residuals
                                                       |
                                                       v
                              quadratic plant coefficients
                                                       |
                                                       v
                       dynamic_models truth plant and sensors
                                                       |
                                                       v
                         AHRS/INS -> controller -> mixer
                              ^                      |
                              |______________________|
```

The blade specification is the common source for analytical and geometric
representations. CAD-derived mass properties and CFD-derived aerodynamic loads
become inputs to the dynamic model. Inverse design may vary the specification
to meet a target response, but the runtime plant never invents geometry.

`dynamic_models` uses `T=k_T*omega^2` and `Q=k_Q*omega^2`; those dimensional
coefficients are not the dimensionless `C_T/C_Q` stored here. Use
`rd_static_coefficients_to_quadratic_plant()` at that boundary.

## Fidelity ladder

1. Actuator-disk momentum theory checks disk loading, induced velocity, and
   ideal power analytically.
2. The static coefficient model provides the inexpensive plant contract used by
   `dynamic_models`.
3. Blade Element Momentum Theory will predict section loads from geometry and
   airfoil polars across advance ratio.
4. OpenFOAM evaluates selected operating points where three-dimensional flow,
   wake interaction, or the simple model needs investigation.
5. Structural FEA consumes pressure and inertial loads to check blade stress,
   deflection, and modal separation.
6. `ThrustStand` measurements determine whether either simulation represents the
   manufactured propeller, motor, ESC, and operating environment.

## Tool boundaries

- OpenFOAM exports integrated thrust and torque plus its case manifest using the
  observation contract.
- FEA consumes geometry and load fields. It returns structural limits and, when
  necessary, deformed geometry; it does not run in the flight controller.
- openEMS is an electromagnetic tool for antennas, coupling, interconnects, and
  enclosure effects. It is not an aerodynamic solver and remains outside the
  rotor coefficient pipeline.
- `rotorDynamics` fits reduced parameters and reports residuals without hiding
  disagreement between sources.

## Acceptance comparisons

Always compare simulation and rig results at the same diameter, speed, density,
and axial inflow. Report at minimum:

- Thrust and torque error by operating point.
- Coefficient drift across speed and advance ratio.
- Power residual and propulsive efficiency where axial inflow is non-zero.
- Mesh-independence evidence for CFD.
- Measurement uncertainty and repeated-run spread for the rig.

A prettier pressure field is not validation. The integrated loads, convergence,
provenance, and disagreement with physical measurements are the evidence.
