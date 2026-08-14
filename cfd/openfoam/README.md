# OpenFOAM Rotor Workflow

OpenFOAM is an offline evidence provider for `rotorDynamics`. ParaView inspects
the field solution; integrated force and moment data become versioned numerical
observations consumed by the C model.

## Toolchain gate

Use one recorded OpenFOAM release for every comparison. The initial target is
OpenFOAM Foundation v14 on Ubuntu 24.04. Confirm the tools before creating a
rotor case:

```bash
foamVersion
foamRun -help
checkMesh -help
paraFoam -help
paraview --version
```

Run one unmodified official tutorial first. This verifies the installation,
solver environment, case permissions, and ParaView reader independently of our
rotor geometry.

## Geometry-specific case layout

The first real case will use this shape:

```text
cases/<propeller-id>/<run-id>/
|-- 0/                         # Initial and boundary fields
|-- constant/
|   |-- geometry/rotor.stl     # Immutable geometry revision
|   |-- physicalProperties
|   `-- ...
|-- system/
|   |-- blockMeshDict
|   |-- snappyHexMeshDict
|   |-- controlDict
|   |-- fvSchemes
|   `-- fvSolution
|-- manifest.json
`-- rotor.foam                 # ParaView marker
```

Do not create a generic case and later rename it after a propeller. Geometry,
diameter, rotation axis, centre of rotation, angular speed, air density, mesh
settings, and solver version belong to the case before it runs.

## Required case stages

```bash
blockMesh
surfaceFeatureExtract
snappyHexMesh -overwrite
checkMesh -allGeometry -allTopology
foamRun
```

The exact solver and rotating-region method are geometry decisions. Begin with a
steady multiple-reference-frame case to establish the mesh and integrated loads.
Use a transient sliding mesh only when the steady approximation has a measured
limitation worth the additional cost.

Include [`system/rotorLoads.fragment`](system/rotorLoads.fragment) inside the
`functions` dictionary in `controlDict`. The `rotor` patch name, centre of
rotation, density, and axis must match the manifest.

## ParaView inspection

```bash
touch rotor.foam
paraview rotor.foam
```

Inspect at minimum:

1. Surface mesh and boundary-layer refinement around the blade.
2. Pressure on both blade surfaces.
3. Velocity magnitude slices through the rotor disk and wake.
4. Streamlines seeded upstream and behind the blade.
5. Vorticity or Q-criterion structures near the tip and wake.
6. Time history and convergence of integrated axial force and moment.

ParaView is an investigative surface. The numerical artifact is the load history
under `postProcessing/rotorLoads/`, together with the case manifest and raw-case
checksum.

## Acceptance before fitting

A CFD observation is not accepted until:

- `checkMesh` reports no fatal topology or geometry errors.
- Residuals and integrated loads have reached a documented steady criterion.
- Axial force and moment signs agree with the declared rotor axis.
- At least three mesh densities demonstrate an acceptable load sensitivity.
- The raw case, manifest, geometry revision, and extracted observation remain
  traceable to one another.

The accepted global vectors are projected through
`rd_cfd_project_axial_load()`. Only then are thrust and torque placed into the
canonical observation schema and fitted by `rd_fit_static_coefficients()`.
