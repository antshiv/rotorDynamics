#include "rotor/cfd_observation.h"

#include <math.h>

static int rd_vector_is_finite(const double vector[3])
{
    return isfinite(vector[0]) && isfinite(vector[1]) && isfinite(vector[2]);
}

static double rd_dot(const double left[3], const double right[3])
{
    return left[0] * right[0] + left[1] * right[1] + left[2] * right[2];
}

rd_status_t rd_cfd_project_axial_load(
    const rd_cfd_integrated_load_t *integrated_load,
    rd_cfd_axial_load_t *axial_load)
{
    double axis_norm_squared;

    if (integrated_load == NULL || axial_load == NULL) {
        return RD_STATUS_NULL_POINTER;
    }
    if (!rd_vector_is_finite(integrated_load->force_n) ||
        !rd_vector_is_finite(integrated_load->moment_nm) ||
        !rd_vector_is_finite(integrated_load->rotor_axis)) {
        return RD_STATUS_INVALID_ARGUMENT;
    }

    axis_norm_squared = rd_dot(integrated_load->rotor_axis,
                               integrated_load->rotor_axis);
    if (fabs(axis_norm_squared - 1.0) > 1e-9) {
        return RD_STATUS_INVALID_ARGUMENT;
    }

    axial_load->axial_force_n = rd_dot(integrated_load->force_n,
                                       integrated_load->rotor_axis);
    axial_load->axial_moment_nm = rd_dot(integrated_load->moment_nm,
                                        integrated_load->rotor_axis);
    return RD_STATUS_OK;
}
