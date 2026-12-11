#pragma once

#include "nogravity/dynamics/rigid_body.hpp"
#include <cstdint>
#include <vector>

namespace nogravity {

enum class JointType : std::uint8_t {
    Distance = 0,
    Spherical = 1,
    Hinge = 2,
    Slider = 3,
    Gear = 4
};

struct Joint {
    std::uint32_t id = 0;
    JointType type = JointType::Distance;
    std::uint32_t body_a = 0;
    std::uint32_t body_b = 0;

    Vec3 local_anchor_a{0, 0, 0};
    Vec3 local_anchor_b{0, 0, 0};
    Vec3 local_axis_a{0, 0, 1};
    Vec3 local_axis_b{0, 0, 1};
    Quat reference_rel_quat = Quat::identity(); // For Slider rotation lock

    // Distance parameters
    Real rest_length = 1.0;
    Real compliance = 0.0;       // 0 = rigid; >0 = XPBD-like compliance (m/N)
    Real damping = 0.0;

    // Hinge / Slider motor & limits
    bool enable_limits = false;
    Real lower_limit = 0.0;
    Real upper_limit = 0.0;
    bool enable_motor = false;
    Real motor_target_vel = 0.0; // rad/s for Hinge, m/s for Slider
    Real motor_max_force = 0.0;  // N*m for Hinge, N for Slider

    // Slider optional spring along slide axis
    Real slider_spring_k = 0.0;
    Real slider_spring_damping = 0.0;
    Real slider_spring_rest = 0.0;

    // Gear parameters: omega_A . axis_A + gear_ratio * (omega_B . axis_B) = 0
    Real gear_ratio = 1.0;

    // Stabilization
    Real baumgarte = 0.2;

    // Warm-start / diagnostic accumulated impulses
    Vec3 accum_linear_impulse{0, 0, 0};
    Vec3 accum_angular_impulse{0, 0, 0};
    Real accum_scalar_impulse = 0.0;
    Real accum_motor_impulse = 0.0;
    Real accum_limit_impulse = 0.0;

    // Precomputed step state (internal)
    Vec3 r_a{0, 0, 0};
    Vec3 r_b{0, 0, 0};
    Vec3 n_world{0, 0, 0};
    Vec3 t1_world{0, 0, 0};
    Vec3 t2_world{0, 0, 0};
    Vec3 axis_a_w{0, 0, 0};
    Vec3 axis_b_w{0, 0, 0};
    Mat3 k_lin = Mat3::identity();
    Real k_scalar = 0.0;
    Real k_motor = 0.0;
    Vec3 pos_bias{0, 0, 0};
    Vec3 ang_bias{0, 0, 0};
    Real scalar_bias = 0.0;
    Real gamma = 0.0;
    bool limit_active_low = false;
    bool limit_active_high = false;
    Real limit_bias = 0.0;
};

struct SpringDamper {
    std::uint32_t id = 0;
    std::uint32_t body_a = 0;
    std::uint32_t body_b = 0;
    Vec3 local_anchor_a{0, 0, 0};
    Vec3 local_anchor_b{0, 0, 0};
    Real rest_length = 1.0;
    Real stiffness = 100.0; // N/m
    Real damping = 5.0;     // N*s/m
};

void prepare_joint(Joint& j, RigidBody& a, RigidBody& b, Real dt);
void warm_start_joint(Joint& j, RigidBody& a, RigidBody& b);
void solve_joint_velocity(Joint& j, RigidBody& a, RigidBody& b);

} // namespace nogravity
