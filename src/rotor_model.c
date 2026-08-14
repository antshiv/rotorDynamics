#include "rotor/rotor_model.h"

#include <math.h>

static const double RD_PI = 3.14159265358979323846;

static int rd_is_positive_finite(double value)
{
    return isfinite(value) && value > 0.0;
}

rd_status_t rd_static_coefficients_evaluate(
    const rd_static_coefficients_t *coefficients,
    const rd_operating_point_t *operating_point,
    rd_rotor_output_t *output)
{
    double revolutions_per_second;
    double n_squared;
    double diameter_squared;
    double diameter_fourth;

    if (coefficients == NULL || operating_point == NULL || output == NULL) {
        return RD_STATUS_NULL_POINTER;
    }
    if (!rd_is_positive_finite(coefficients->diameter_m) ||
        !isfinite(coefficients->thrust_coefficient) ||
        !isfinite(coefficients->torque_coefficient) ||
        coefficients->thrust_coefficient < 0.0 ||
        coefficients->torque_coefficient < 0.0 ||
        !isfinite(operating_point->angular_speed_rad_s) ||
        operating_point->angular_speed_rad_s < 0.0 ||
        !isfinite(operating_point->axial_velocity_m_s) ||
        !rd_is_positive_finite(operating_point->air_density_kg_m3)) {
        return RD_STATUS_INVALID_ARGUMENT;
    }

    revolutions_per_second = operating_point->angular_speed_rad_s / (2.0 * RD_PI);
    n_squared = revolutions_per_second * revolutions_per_second;
    diameter_squared = coefficients->diameter_m * coefficients->diameter_m;
    diameter_fourth = diameter_squared * diameter_squared;

    output->thrust_n = coefficients->thrust_coefficient *
        operating_point->air_density_kg_m3 * n_squared * diameter_fourth;
    output->torque_nm = coefficients->torque_coefficient *
        operating_point->air_density_kg_m3 * n_squared * diameter_fourth *
        coefficients->diameter_m;
    output->shaft_power_w = output->torque_nm * operating_point->angular_speed_rad_s;
    output->advance_ratio = revolutions_per_second > 0.0
        ? operating_point->axial_velocity_m_s /
            (revolutions_per_second * coefficients->diameter_m)
        : 0.0;

    return RD_STATUS_OK;
}

rd_status_t rd_momentum_hover_from_thrust(
    double thrust_n,
    double rotor_diameter_m,
    double air_density_kg_m3,
    rd_momentum_hover_t *output)
{
    double radius_m;

    if (output == NULL) {
        return RD_STATUS_NULL_POINTER;
    }
    if (!rd_is_positive_finite(thrust_n) ||
        !rd_is_positive_finite(rotor_diameter_m) ||
        !rd_is_positive_finite(air_density_kg_m3)) {
        return RD_STATUS_INVALID_ARGUMENT;
    }

    radius_m = 0.5 * rotor_diameter_m;
    output->thrust_n = thrust_n;
    output->disk_area_m2 = RD_PI * radius_m * radius_m;
    output->disk_loading_pa = thrust_n / output->disk_area_m2;
    output->induced_velocity_m_s = sqrt(
        thrust_n / (2.0 * air_density_kg_m3 * output->disk_area_m2));
    output->ideal_power_w = thrust_n * output->induced_velocity_m_s;

    return RD_STATUS_OK;
}

rd_status_t rd_static_coefficients_to_quadratic_plant(
    const rd_static_coefficients_t *coefficients,
    double air_density_kg_m3,
    rd_quadratic_plant_coefficients_t *plant_coefficients)
{
    double diameter_squared;
    double diameter_fourth;
    double angular_frequency_scale;

    if (coefficients == NULL || plant_coefficients == NULL) {
        return RD_STATUS_NULL_POINTER;
    }
    if (!rd_is_positive_finite(coefficients->diameter_m) ||
        !rd_is_positive_finite(air_density_kg_m3) ||
        !isfinite(coefficients->thrust_coefficient) ||
        !isfinite(coefficients->torque_coefficient) ||
        coefficients->thrust_coefficient < 0.0 ||
        coefficients->torque_coefficient < 0.0) {
        return RD_STATUS_INVALID_ARGUMENT;
    }

    diameter_squared = coefficients->diameter_m * coefficients->diameter_m;
    diameter_fourth = diameter_squared * diameter_squared;
    angular_frequency_scale = 1.0 / (4.0 * RD_PI * RD_PI);
    plant_coefficients->thrust_n_per_rad_s_squared =
        coefficients->thrust_coefficient * air_density_kg_m3 * diameter_fourth *
        angular_frequency_scale;
    plant_coefficients->torque_nm_per_rad_s_squared =
        coefficients->torque_coefficient * air_density_kg_m3 * diameter_fourth *
        coefficients->diameter_m * angular_frequency_scale;
    return RD_STATUS_OK;
}

const char *rd_status_string(rd_status_t status)
{
    switch (status) {
    case RD_STATUS_OK:
        return "ok";
    case RD_STATUS_NULL_POINTER:
        return "null pointer";
    case RD_STATUS_INVALID_ARGUMENT:
        return "invalid argument";
    case RD_STATUS_INSUFFICIENT_DATA:
        return "insufficient data";
    case RD_STATUS_SINGULAR_FIT:
        return "singular fit";
    default:
        return "unknown status";
    }
}
