#include "../components/LD2450/detection_cube_math.h"

#include <cassert>
#include <cmath>
#include <cstdio>

using esphome::ld2450::DetectionCubeParams;
using esphome::ld2450::detection_cube_accepts_target;
using esphome::ld2450::detection_cube_beam_vertical_extent_mm;
using esphome::ld2450::detection_cube_should_clear;

static DetectionCubeParams make_horizontal_cube()
{
    DetectionCubeParams p{};
    p.enabled = true;
    p.left_mm = 2500;
    p.right_mm = 1800;
    p.near_mm = 100;
    p.far_mm = 3800;
    p.margin_mm = 250;
    return p;
}

int main()
{
    DetectionCubeParams cube = make_horizontal_cube();

    assert(detection_cube_accepts_target(0, 1000, false, cube));
    assert(!detection_cube_accepts_target(3000, 1000, false, cube));
    assert(detection_cube_accepts_target(-2600, 1000, true, cube));
    assert(detection_cube_should_clear(3000, 1000, cube));

    cube.vertical_up_mm = 2000;
    cube.vertical_down_mm = 500;
    cube.mount_tilt_deg = 15.0f;

    float z_top = 0.0f;
    float z_bottom = 0.0f;
    detection_cube_beam_vertical_extent_mm(2000.0f, cube.mount_tilt_deg, cube.vertical_half_fov_deg, z_top, z_bottom);
    assert(z_bottom < z_top);

    assert(detection_cube_accepts_target(0, 2000, false, cube));

    cube.strict_vertical = true;
    assert(!detection_cube_accepts_target(0, 2000, false, cube));
    assert(detection_cube_accepts_target(0, 300, false, cube));

    std::printf("host_detection_cube_test: OK\n");
    return 0;
}