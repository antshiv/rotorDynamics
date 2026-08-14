#include "rotor/cfd_observation.h"
#include "rotor/rotor_model.h"
#include "rotor/system_identification.h"

#include <math.h>
#include <stdio.h>

static int failures = 0;

static void expect_near(const char *name, double actual, double expected, double tolerance)
{
    if (!isfinite(actual) || fabs(actual - expected) > tolerance) {
        fprintf(stderr, "FAIL %s: actual=%.12g expected=%.12g tolerance=%.3g\n",
                name, actual, expected, tolerance);
        failures += 1;
    }
}

static void expect_status(const char *name, rd_status_t actual, rd_status_t expected)
{
    if (actual != expected) {
        fprintf(stderr, "FAIL %s: actual=%s expected=%s\n",
                name, rd_status_string(actual), rd_status_string(expected));
        failures += 1;
    }
}

static void test_momentum_hover(void)
{
    rd_momentum_hover_t output;
    rd_status_t status = rd_momentum_hover_from_thrust(10.0, 0.254, 1.225, &output);
    double expected_area = 3.14159265358979323846 * 0.127 * 0.127;
    double expected_velocity = sqrt(10.0 / (2.0 * 1.225 * expected_area));

    expect_status("momentum status", status, RD_STATUS_OK);
    expect_near("disk area", output.disk_area_m2, expected_area, 1e-12);
    expect_near("induced velocity", output.induced_velocity_m_s, expected_velocity, 1e-12);
    expect_near("ideal power", output.ideal_power_w, 10.0 * expected_velocity, 1e-10);
}

static void test_coefficient_model(void)
{
    rd_static_coefficients_t coefficients = {0.254, 0.105, 0.012};
    rd_operating_point_t point = {628.3185307179587, 0.0, 1.225};
    rd_rotor_output_t output;
    rd_quadratic_plant_coefficients_t plant;
    rd_status_t status = rd_static_coefficients_evaluate(&coefficients, &point, &output);
    double expected_thrust = 0.105 * 1.225 * 10000.0 * pow(0.254, 4.0);
    double expected_torque = 0.012 * 1.225 * 10000.0 * pow(0.254, 5.0);

    expect_status("coefficient status", status, RD_STATUS_OK);
    expect_near("coefficient thrust", output.thrust_n, expected_thrust, 1e-10);
    expect_near("coefficient torque", output.torque_nm, expected_torque, 1e-12);
    expect_near("shaft power", output.shaft_power_w,
                expected_torque * point.angular_speed_rad_s, 1e-9);
    expect_status("plant coefficient conversion",
                  rd_static_coefficients_to_quadratic_plant(
                      &coefficients, point.air_density_kg_m3, &plant),
                  RD_STATUS_OK);
    expect_near("plant thrust equivalence",
                plant.thrust_n_per_rad_s_squared *
                    point.angular_speed_rad_s * point.angular_speed_rad_s,
                output.thrust_n, 1e-12);
    expect_near("plant torque equivalence",
                plant.torque_nm_per_rad_s_squared *
                    point.angular_speed_rad_s * point.angular_speed_rad_s,
                output.torque_nm, 1e-12);
}

static void test_exact_identification(void)
{
    const rd_static_coefficients_t truth = {0.3048, 0.112, 0.014};
    const double speeds[] = {250.0, 400.0, 550.0, 700.0, 850.0};
    rd_static_observation_t observations[5];
    rd_static_fit_t fit;
    size_t i;

    for (i = 0U; i < 5U; ++i) {
        rd_operating_point_t point = {speeds[i], 0.0, 1.18 + 0.01 * (double)i};
        rd_rotor_output_t output;
        expect_status("fixture evaluation",
                      rd_static_coefficients_evaluate(&truth, &point, &output),
                      RD_STATUS_OK);
        observations[i].angular_speed_rad_s = point.angular_speed_rad_s;
        observations[i].air_density_kg_m3 = point.air_density_kg_m3;
        observations[i].thrust_n = output.thrust_n;
        observations[i].torque_nm = output.torque_nm;
    }

    expect_status("fit status",
                  rd_fit_static_coefficients(observations, 5U, truth.diameter_m, &fit),
                  RD_STATUS_OK);
    expect_near("identified C_T", fit.coefficients.thrust_coefficient,
                truth.thrust_coefficient, 1e-14);
    expect_near("identified C_Q", fit.coefficients.torque_coefficient,
                truth.torque_coefficient, 1e-14);
    expect_near("thrust RMSE", fit.thrust_rmse_n, 0.0, 1e-12);
    expect_near("torque RMSE", fit.torque_rmse_nm, 0.0, 1e-12);
}

static void test_invalid_inputs(void)
{
    rd_momentum_hover_t hover;
    rd_static_fit_t fit;
    rd_static_observation_t observation = {100.0, 1.225, 1.0, 0.1};

    expect_status("zero diameter", rd_momentum_hover_from_thrust(1.0, 0.0, 1.225, &hover),
                  RD_STATUS_INVALID_ARGUMENT);
    expect_status("too few observations",
                  rd_fit_static_coefficients(&observation, 1U, 0.2, &fit),
                  RD_STATUS_INSUFFICIENT_DATA);
    expect_status("null output", rd_momentum_hover_from_thrust(1.0, 0.2, 1.225, NULL),
                  RD_STATUS_NULL_POINTER);
    expect_status("null plant coefficients",
                  rd_static_coefficients_to_quadratic_plant(NULL, 1.225, NULL),
                  RD_STATUS_NULL_POINTER);
}

static void test_cfd_axis_projection(void)
{
    const rd_cfd_integrated_load_t load = {
        {1.0, -2.0, -8.0},
        {0.02, -0.01, -0.3},
        {0.0, 0.0, -1.0}
    };
    rd_cfd_integrated_load_t invalid_load = load;
    rd_cfd_axial_load_t axial_load;

    expect_status("CFD load projection",
                  rd_cfd_project_axial_load(&load, &axial_load),
                  RD_STATUS_OK);
    expect_near("CFD axial force", axial_load.axial_force_n, 8.0, 1e-12);
    expect_near("CFD axial moment", axial_load.axial_moment_nm, 0.3, 1e-12);

    invalid_load.rotor_axis[2] = -2.0;
    expect_status("CFD non-unit axis rejected",
                  rd_cfd_project_axial_load(&invalid_load, &axial_load),
                  RD_STATUS_INVALID_ARGUMENT);
    expect_status("CFD null load rejected",
                  rd_cfd_project_axial_load(NULL, &axial_load),
                  RD_STATUS_NULL_POINTER);
}

int main(void)
{
    test_momentum_hover();
    test_coefficient_model();
    test_exact_identification();
    test_invalid_inputs();
    test_cfd_axis_projection();

    if (failures != 0) {
        fprintf(stderr, "%d rotorDynamics test(s) failed\n", failures);
        return 1;
    }
    printf("rotorDynamics: all tests passed\n");
    return 0;
}
