#ifndef ROTOR_DYNAMICS_SYSTEM_IDENTIFICATION_H
#define ROTOR_DYNAMICS_SYSTEM_IDENTIFICATION_H

#include <stddef.h>

#include "rotor/rotor_model.h"

#ifdef __cplusplus
extern "C" {
#endif

/* One steady-state observation from a rig, CFD case, or trusted reference. */
typedef struct {
    double angular_speed_rad_s;
    double air_density_kg_m3;
    double thrust_n;
    double torque_nm;
} rd_static_observation_t;

typedef struct {
    rd_static_coefficients_t coefficients;
    double thrust_rmse_n;
    double torque_rmse_nm;
    size_t observation_count;
} rd_static_fit_t;

/* Fit C_T and C_Q independently by least squares through the physical origin. */
rd_status_t rd_fit_static_coefficients(
    const rd_static_observation_t *observations,
    size_t observation_count,
    double rotor_diameter_m,
    rd_static_fit_t *fit);

#ifdef __cplusplus
}
#endif

#endif
