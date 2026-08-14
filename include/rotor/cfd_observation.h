#ifndef ROTOR_DYNAMICS_CFD_OBSERVATION_H
#define ROTOR_DYNAMICS_CFD_OBSERVATION_H

#include "rotor/rotor_model.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    double force_n[3];
    double moment_nm[3];
    double rotor_axis[3];
} rd_cfd_integrated_load_t;

typedef struct {
    double axial_force_n;
    double axial_moment_nm;
} rd_cfd_axial_load_t;

/* Project OpenFOAM global loads onto a declared unit rotor axis. */
rd_status_t rd_cfd_project_axial_load(
    const rd_cfd_integrated_load_t *integrated_load,
    rd_cfd_axial_load_t *axial_load);

#ifdef __cplusplus
}
#endif

#endif
