#ifndef ROTOR_DYNAMICS_ROTOR_MODEL_H
#define ROTOR_DYNAMICS_ROTOR_MODEL_H

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    RD_STATUS_OK = 0,
    RD_STATUS_NULL_POINTER,
    RD_STATUS_INVALID_ARGUMENT,
    RD_STATUS_INSUFFICIENT_DATA,
    RD_STATUS_SINGULAR_FIT
} rd_status_t;

typedef struct {
    double diameter_m;
    double thrust_coefficient;
    double torque_coefficient;
} rd_static_coefficients_t;

typedef struct {
    double angular_speed_rad_s;
    double axial_velocity_m_s;
    double air_density_kg_m3;
} rd_operating_point_t;

typedef struct {
    double thrust_n;
    double torque_nm;
    double shaft_power_w;
    double advance_ratio;
} rd_rotor_output_t;

typedef struct {
    double thrust_n;
    double disk_area_m2;
    double disk_loading_pa;
    double induced_velocity_m_s;
    double ideal_power_w;
} rd_momentum_hover_t;

typedef struct {
    double thrust_n_per_rad_s_squared;
    double torque_nm_per_rad_s_squared;
} rd_quadratic_plant_coefficients_t;

/* Evaluate T=C_T*rho*n^2*D^4 and Q=C_Q*rho*n^2*D^5, with n in rev/s. */
rd_status_t rd_static_coefficients_evaluate(
    const rd_static_coefficients_t *coefficients,
    const rd_operating_point_t *operating_point,
    rd_rotor_output_t *output);

/* Ideal actuator-disk hover reference for a requested positive thrust. */
rd_status_t rd_momentum_hover_from_thrust(
    double thrust_n,
    double rotor_diameter_m,
    double air_density_kg_m3,
    rd_momentum_hover_t *output);

/* Convert dimensionless C_T/C_Q into T=k_T*omega^2 and Q=k_Q*omega^2. */
rd_status_t rd_static_coefficients_to_quadratic_plant(
    const rd_static_coefficients_t *coefficients,
    double air_density_kg_m3,
    rd_quadratic_plant_coefficients_t *plant_coefficients);

const char *rd_status_string(rd_status_t status);

#ifdef __cplusplus
}
#endif

#endif
