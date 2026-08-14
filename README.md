# rotorDynamics

Pure-C reduced-order rotor models and identification contracts that connect
analytical theory, open-source simulation, physical thrust-stand evidence, and
the flight-control plant.

The repository is the propulsion-model boundary. OpenFOAM and physical rigs can
produce observations; embedded and desktop applications consume the same small C
ABI. High-fidelity solvers are validation tools, not runtime dependencies.

## Current capabilities

- Ideal actuator-disk hover calculations from momentum theory.
- Dimensionally explicit static propeller equations:
  `T = C_T rho n^2 D^4` and `Q = C_Q rho n^2 D^5`.
- Least-squares recovery of `C_T` and `C_Q` from steady-state observations.
- Explicit conversion from dimensionless `C_T/C_Q` to the `T=k_T omega^2` and
  `Q=k_Q omega^2` coefficients consumed by `dynamic_models`.
- One SI-unit observation contract for OpenFOAM, thrust stands, and reference
  datasets.
- Checked projection of OpenFOAM force and moment vectors onto an explicit unit
  rotor axis without hiding coordinate-sign errors.
- Fail-closed input checking, analytical tests, synthetic coefficient recovery,
  strict compiler warnings, and sanitizer CI.

## Build and test

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
ctest --test-dir build --output-on-failure
```

For local memory and undefined-behavior checks:

```bash
cmake -S . -B build-sanitize -DRD_ENABLE_SANITIZERS=ON
cmake --build build-sanitize --parallel
ctest --test-dir build-sanitize --output-on-failure
```

## Repository layout

```
rotorDynamics/
├── include/rotor/  # Stable public C contracts
├── src/            # Runtime models and parameter identification
├── tests/          # Analytical and recovery gates
└── docs/           # Artifact and cross-tool validation contracts
```

## Connections
- `dynamic_models/` consumes the reduced rotor provider for the rigid-body plant.
- `AeroDynControlRig/` consumes the same provider for interactive simulation.
- `ThrustStand/` exports physical observations using
  [`docs/observation_contract.md`](docs/observation_contract.md).
- OpenFOAM exports selected CFD operating points through that same contract.
- Structural FEA consumes aerodynamic loads and returns limits or deformed
  geometry; it does not become part of the embedded ABI.
- `DroneTestRig/` supplies later system-level and hardware-in-the-loop evidence.

See [`docs/simulation_validation.md`](docs/simulation_validation.md) for the
fidelity ladder and evidence requirements.

The first OpenFOAM/ParaView workflow is documented in
[`cfd/openfoam/README.md`](cfd/openfoam/README.md). It intentionally separates
the tested artifact contract from the future geometry-specific solver case.

## Next numerical layer

Blade Element Momentum Theory is the next model. It will add blade geometry,
airfoil polar interpolation, induced-flow iteration, and tip-loss corrections
behind the same public rotor boundary. The present coefficient model remains the
cheap baseline and fallback rather than being deleted.
