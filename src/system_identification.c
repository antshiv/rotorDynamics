#include "rotor/system_identification.h"

#include <float.h>
#include <math.h>

static const double RD_PI = 3.14159265358979323846;

rd_status_t rd_fit_static_coefficients(
    const rd_static_observation_t *observations,
    size_t observation_count,
    double rotor_diameter_m,
    rd_static_fit_t *fit)
{
    double sum_thrust_xy = 0.0;
    double sum_thrust_xx = 0.0;
    double sum_torque_xy = 0.0;
    double sum_torque_xx = 0.0;
    double thrust_squared_error = 0.0;
    double torque_squared_error = 0.0;
    double diameter_squared;
    double diameter_fourth;
    size_t i;

    if (observations == NULL || fit == NULL) {
        return RD_STATUS_NULL_POINTER;
    }
    if (observation_count < 2U) {
        return RD_STATUS_INSUFFICIENT_DATA;
    }
    if (!isfinite(rotor_diameter_m) || rotor_diameter_m <= 0.0) {
        return RD_STATUS_INVALID_ARGUMENT;
    }

    diameter_squared = rotor_diameter_m * rotor_diameter_m;
    diameter_fourth = diameter_squared * diameter_squared;

    for (i = 0U; i < observation_count; ++i) {
        double revolutions_per_second;
        double thrust_basis;
        double torque_basis;

        if (!isfinite(observations[i].angular_speed_rad_s) ||
            observations[i].angular_speed_rad_s <= 0.0 ||
            !isfinite(observations[i].air_density_kg_m3) ||
            observations[i].air_density_kg_m3 <= 0.0 ||
            !isfinite(observations[i].thrust_n) || observations[i].thrust_n < 0.0 ||
            !isfinite(observations[i].torque_nm) || observations[i].torque_nm < 0.0) {
            return RD_STATUS_INVALID_ARGUMENT;
        }

        revolutions_per_second = observations[i].angular_speed_rad_s / (2.0 * RD_PI);
        thrust_basis = observations[i].air_density_kg_m3 *
            revolutions_per_second * revolutions_per_second * diameter_fourth;
        torque_basis = thrust_basis * rotor_diameter_m;
        sum_thrust_xy += thrust_basis * observations[i].thrust_n;
        sum_thrust_xx += thrust_basis * thrust_basis;
        sum_torque_xy += torque_basis * observations[i].torque_nm;
        sum_torque_xx += torque_basis * torque_basis;
    }

    if (sum_thrust_xx <= DBL_MIN || sum_torque_xx <= DBL_MIN) {
        return RD_STATUS_SINGULAR_FIT;
    }

    fit->coefficients.diameter_m = rotor_diameter_m;
    fit->coefficients.thrust_coefficient = sum_thrust_xy / sum_thrust_xx;
    fit->coefficients.torque_coefficient = sum_torque_xy / sum_torque_xx;
    fit->observation_count = observation_count;

    for (i = 0U; i < observation_count; ++i) {
        rd_operating_point_t operating_point = {
            observations[i].angular_speed_rad_s,
            0.0,
            observations[i].air_density_kg_m3
        };
        rd_rotor_output_t prediction;
        double thrust_error;
        double torque_error;
        rd_status_t status = rd_static_coefficients_evaluate(
            &fit->coefficients, &operating_point, &prediction);

        if (status != RD_STATUS_OK) {
            return status;
        }
        thrust_error = prediction.thrust_n - observations[i].thrust_n;
        torque_error = prediction.torque_nm - observations[i].torque_nm;
        thrust_squared_error += thrust_error * thrust_error;
        torque_squared_error += torque_error * torque_error;
    }

    fit->thrust_rmse_n = sqrt(thrust_squared_error / (double)observation_count);
    fit->torque_rmse_nm = sqrt(torque_squared_error / (double)observation_count);
    return RD_STATUS_OK;
}
