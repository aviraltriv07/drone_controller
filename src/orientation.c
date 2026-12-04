#include "orientation.h"

#include <math.h>
#include <string.h>

#define PI_F 3.14159265358979323846f
#define RAD_TO_DEG (180.0f / PI_F)
#define DEG_TO_RAD (PI_F / 180.0f)

static float wrap_degrees(float angle)
{
    while (angle > 180.0f) {
        angle -= 360.0f;
    }
    while (angle < -180.0f) {
        angle += 360.0f;
    }
    return angle;
}

static bool calculate_magnetic_heading(const orientation_t *angles,
                                       const calibrated_sample_t *sample,
                                       float declination_deg,
                                       float *heading_deg)
{
    if (!sample->mag_valid || heading_deg == NULL) {
        return false;
    }

    const float roll = angles->roll_deg * DEG_TO_RAD;
    const float pitch = angles->pitch_deg * DEG_TO_RAD;
    const float mx = sample->mag_ut[0];
    const float my = sample->mag_ut[1];
    const float mz = sample->mag_ut[2];
    const float horizontal_x = mx * cosf(pitch) + mz * sinf(pitch);
    const float horizontal_y =
        mx * sinf(roll) * sinf(pitch) + my * cosf(roll) -
        mz * sinf(roll) * cosf(pitch);
    const float field_magnitude = sqrtf(mx * mx + my * my + mz * mz);

    if (field_magnitude < 15.0f || field_magnitude > 100.0f ||
        (fabsf(horizontal_x) + fabsf(horizontal_y)) < 1.0e-3f) {
        return false;
    }

    *heading_deg =
        wrap_degrees(atan2f(-horizontal_y, horizontal_x) * RAD_TO_DEG +
                     declination_deg);
    return true;
}

void orientation_init(orientation_filter_t *filter,
                      float time_constant_seconds,
                      float magnetic_declination_deg)
{
    if (filter == NULL) {
        return;
    }
    memset(filter, 0, sizeof(*filter));
    filter->time_constant_seconds =
        time_constant_seconds > 0.0f ? time_constant_seconds : 0.5f;
    filter->magnetic_declination_deg = magnetic_declination_deg;
}

esp_err_t orientation_update(orientation_filter_t *filter,
                             const calibrated_sample_t *sample,
                             float delta_time_seconds,
                             orientation_t *orientation)
{
    if (filter == NULL || sample == NULL || orientation == NULL ||
        delta_time_seconds <= 0.0f || delta_time_seconds > 0.2f) {
        return ESP_ERR_INVALID_ARG;
    }

    orientation_t *angles = &filter->angles;
    const float ax = sample->accel_g[0];
    const float ay = sample->accel_g[1];
    const float az = sample->accel_g[2];
    const float accel_magnitude = sqrtf(ax * ax + ay * ay + az * az);
    const float accel_roll_deg = atan2f(ay, az) * RAD_TO_DEG;
    const float accel_pitch_deg =
        atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;

    if (!angles->initialized) {
        angles->roll_deg = accel_roll_deg;
        angles->pitch_deg = accel_pitch_deg;
        float initial_heading_deg = 0.0f;
        const bool initial_heading_valid =
            calculate_magnetic_heading(angles, sample,
                                       filter->magnetic_declination_deg,
                                       &initial_heading_deg);
        if (initial_heading_valid) {
            angles->yaw_deg = initial_heading_deg;
            filter->magnetic_reference_initialized = true;
        } else {
            angles->yaw_deg = 0.0f;
        }
        angles->initialized = true;
    } else {
        const float alpha =
            filter->time_constant_seconds /
            (filter->time_constant_seconds + delta_time_seconds);
        const float predicted_roll =
            angles->roll_deg + sample->gyro_dps[0] * delta_time_seconds;
        const float predicted_pitch =
            angles->pitch_deg + sample->gyro_dps[1] * delta_time_seconds;

        if (accel_magnitude >= 0.75f && accel_magnitude <= 1.25f) {
            angles->roll_deg = wrap_degrees(
                predicted_roll +
                (1.0f - alpha) *
                    wrap_degrees(accel_roll_deg - predicted_roll));
            angles->pitch_deg =
                alpha * predicted_pitch + (1.0f - alpha) * accel_pitch_deg;
        } else {
            angles->roll_deg = wrap_degrees(predicted_roll);
            angles->pitch_deg = predicted_pitch;
        }

        angles->yaw_deg =
            wrap_degrees(angles->yaw_deg +
                         sample->gyro_dps[2] * delta_time_seconds);
    }

    float magnetic_heading_deg = 0.0f;
    const bool magnetic_heading_valid =
        calculate_magnetic_heading(angles, sample,
                                   filter->magnetic_declination_deg,
                                   &magnetic_heading_deg);
    if (magnetic_heading_valid && !filter->magnetic_reference_initialized) {
        /* On first valid compass sample, acquire its reference without waiting. */
        angles->yaw_deg = magnetic_heading_deg;
        filter->magnetic_reference_initialized = true;
    } else if (magnetic_heading_valid) {
        const float alpha =
            filter->time_constant_seconds /
            (filter->time_constant_seconds + delta_time_seconds);
        const float yaw_error =
            wrap_degrees(magnetic_heading_deg - angles->yaw_deg);
        angles->yaw_deg = wrap_degrees(
            angles->yaw_deg + (1.0f - alpha) * yaw_error);
    }
    angles->magnetic_heading_used = magnetic_heading_valid;
    *orientation = *angles;
    return ESP_OK;
}
