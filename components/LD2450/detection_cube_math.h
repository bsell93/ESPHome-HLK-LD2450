#pragma once

#include <cmath>
#include <cstdint>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace esphome::ld2450
{

    /**
     * @brief Runtime parameters for the virtual detection cube filter.
     *
     * Distances are stored in millimeters. Vertical limits use millimeters above (+up) and below (+down) the sensor.
     * When vertical_up_mm or vertical_down_mm is negative, vertical filtering is disabled.
     */
    struct DetectionCubeParams
    {
        int32_t left_mm{0};
        int32_t right_mm{0};
        int32_t near_mm{0};
        int32_t far_mm{0};
        /// @brief Maximum height above the sensor; values < 0 disable vertical filtering.
        int32_t vertical_up_mm{-1};
        /// @brief Maximum depth below the sensor; values < 0 disable vertical filtering.
        int32_t vertical_down_mm{-1};
        int32_t margin_mm{250};
        float mount_tilt_deg{0.0f};
        float vertical_half_fov_deg{35.0f};
        bool strict_vertical{false};
        bool enabled{false};
    };

    inline bool detection_cube_vertical_enabled(const DetectionCubeParams &params)
    {
        return params.vertical_up_mm >= 0 && params.vertical_down_mm >= 0;
    }

    /**
     * @brief Computes the vertical extent of the radar beam at the given forward distance.
     *
     * @param forward_mm Distance along the sensor Y axis in millimeters.
     * @param mount_tilt_deg Mount tilt in degrees; positive means the sensor is tilted downward.
     * @param vertical_half_fov_deg Half of the vertical field of view in degrees.
     * @param z_top_mm Output: highest point of the beam (most upward).
     * @param z_bottom_mm Output: lowest point of the beam (most downward).
     */
    inline void detection_cube_beam_vertical_extent_mm(float forward_mm, float mount_tilt_deg, float vertical_half_fov_deg,
                                                       float &z_top_mm, float &z_bottom_mm)
    {
        const float y_m = forward_mm / 1000.0f;
        const float tilt_rad = mount_tilt_deg * static_cast<float>(M_PI) / 180.0f;
        const float half_fov_rad = vertical_half_fov_deg * static_cast<float>(M_PI) / 180.0f;

        const float center_elevation_rad = -tilt_rad;
        const float top_elevation_rad = center_elevation_rad + half_fov_rad;
        const float bottom_elevation_rad = center_elevation_rad - half_fov_rad;

        z_top_mm = y_m * tanf(top_elevation_rad) * 1000.0f;
        z_bottom_mm = y_m * tanf(bottom_elevation_rad) * 1000.0f;
    }

    inline bool detection_cube_horizontal_inside(int32_t x_mm, int32_t y_mm, const DetectionCubeParams &params,
                                                 int32_t margin_mm)
    {
        return x_mm >= -(params.left_mm + margin_mm) && x_mm <= (params.right_mm + margin_mm) &&
               y_mm >= (params.near_mm - margin_mm) && y_mm <= (params.far_mm + margin_mm);
    }

    inline bool detection_cube_vertical_accepts(float z_top_mm, float z_bottom_mm, const DetectionCubeParams &params,
                                                int32_t margin_mm)
    {
        const float up_limit = static_cast<float>(params.vertical_up_mm + margin_mm);
        const float down_limit = static_cast<float>(params.vertical_down_mm + margin_mm);

        if (params.strict_vertical)
        {
            return z_bottom_mm >= -down_limit && z_top_mm <= up_limit;
        }

        return z_bottom_mm <= up_limit && z_top_mm >= -down_limit;
    }

    inline bool detection_cube_vertical_should_clear(float z_top_mm, float z_bottom_mm, const DetectionCubeParams &params,
                                                     int32_t margin_mm)
    {
        const float up_limit = static_cast<float>(params.vertical_up_mm + margin_mm);
        const float down_limit = static_cast<float>(params.vertical_down_mm + margin_mm);

        if (params.strict_vertical)
        {
            return z_bottom_mm < -down_limit || z_top_mm > up_limit;
        }

        return z_bottom_mm > up_limit || z_top_mm < -down_limit;
    }

    /**
     * @brief Returns true if the target should be tracked (update_values).
     */
    inline bool detection_cube_accepts_target(int16_t x_mm, int16_t y_mm, bool is_present,
                                              const DetectionCubeParams &params)
    {
        if (!params.enabled)
            return true;

        const int32_t margin = is_present ? params.margin_mm : 0;

        if (!detection_cube_horizontal_inside(x_mm, y_mm, params, margin))
            return false;

        if (!detection_cube_vertical_enabled(params))
            return true;

        float z_top = 0.0f;
        float z_bottom = 0.0f;
        detection_cube_beam_vertical_extent_mm(static_cast<float>(y_mm), params.mount_tilt_deg,
                                               params.vertical_half_fov_deg, z_top, z_bottom);

        return detection_cube_vertical_accepts(z_top, z_bottom, params, margin);
    }

    /**
     * @brief Returns true if the target lies outside the cube including the configured margin (clear target).
     */
    inline bool detection_cube_should_clear(int16_t x_mm, int16_t y_mm, const DetectionCubeParams &params)
    {
        if (!params.enabled)
            return false;

        const int32_t margin = params.margin_mm;

        if (x_mm < -(params.left_mm + margin) || x_mm > (params.right_mm + margin) ||
            y_mm < (params.near_mm - margin) || y_mm > (params.far_mm + margin))
            return true;

        if (detection_cube_vertical_enabled(params))
        {
            float z_top = 0.0f;
            float z_bottom = 0.0f;
            detection_cube_beam_vertical_extent_mm(static_cast<float>(y_mm), params.mount_tilt_deg,
                                                   params.vertical_half_fov_deg, z_top, z_bottom);
            if (detection_cube_vertical_should_clear(z_top, z_bottom, params, margin))
                return true;
        }

        return false;
    }

} // namespace esphome::ld2450