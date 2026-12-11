#include "nogravity/nogravity.hpp"
#include <cassert>
#include <cmath>
#include <iostream>

using namespace nogravity;

#define CHECK(cond) do { \
    if (!(cond)) { \
        std::cerr << "FAIL [" << __FILE__ << ":" << __LINE__ << "]: " #cond "\n"; \
        return 1; \
    } \
} while (0)

#define CHECK_NEAR(a, b, tol) do { \
    double _va = (a), _vb = (b); \
    if (std::abs(_va - _vb) > (tol)) { \
        std::cerr << "FAIL [" << __FILE__ << ":" << __LINE__ << "]: " \
                  << #a << " (" << _va << ") != " << #b << " (" << _vb \
                  << ") tol=" << (tol) << "\n"; \
        return 1; \
    } \
} while (0)

int main() {
    // 1. Quaternion & Mat3 sanity
    {
        Quat q = Quat::from_axis_angle({0, 0, 1}, kHalfPi);
        Vec3 v = q.rotate({1, 0, 0});
        CHECK_NEAR(v.x, 0.0, 1e-10);
        CHECK_NEAR(v.y, 1.0, 1e-10);
        CHECK_NEAR(v.z, 0.0, 1e-10);

        Mat3 M = {{{4, 1, 0}, {1, 3, 1}, {0, 1, 2}}};
        Vec3 x_true{1.5, -2.0, 3.25};
        Vec3 b = M * x_true;
        Vec3 x_sol = M.solve(b);
        CHECK_NEAR(x_sol.x, x_true.x, 1e-10);
        CHECK_NEAR(x_sol.y, x_true.y, 1e-10);
        CHECK_NEAR(x_sol.z, x_true.z, 1e-10);
    }

    // 2. Exact slider-crank analytical kinematics
    {
        double r = 0.043, L = 0.145;
        auto s_tdc = math::solve_slider_crank(r, L, 0.0, 100.0);
        CHECK_NEAR(s_tdc.piston_pos, r + L, 1e-12);
        CHECK_NEAR(s_tdc.piston_vel, 0.0, 1e-12);

        auto s_bdc = math::solve_slider_crank(r, L, kPi, 100.0);
        CHECK_NEAR(s_bdc.piston_pos, L - r, 1e-12);
        CHECK_NEAR(s_bdc.piston_vel, 0.0, 1e-10);

        auto s_90 = math::solve_slider_crank(r, L, kHalfPi, 100.0);
        CHECK_NEAR(s_90.piston_pos, std::sqrt(L * L - r * r), 1e-12);
        CHECK(s_90.piston_vel < -4.0);
    }

    // 3. Momentum conservation in elastic sphere-sphere collision
    {
        PhysicsWorld w;
        w.gravity = {0, 0, 0};
        w.settings.substeps = 4;
        w.settings.velocity_iterations = 20;
        auto a = w.add_sphere({-2, 0, 0}, 0.5, 2.0);
        auto b = w.add_sphere({2, 0, 0}, 0.5, 3.0);
        w.get_body(a)->vel = {4.0, 0, 0};
        w.get_body(b)->vel = {-1.0, 0, 0};
        w.get_body(a)->restitution = 1.0;
        w.get_body(b)->restitution = 1.0;
        w.get_body(a)->linear_damping = 0.0;
        w.get_body(b)->linear_damping = 0.0;

        Vec3 p0 = w.total_linear_momentum();
        double e0 = w.total_kinetic_energy();
        for (int i = 0; i < 120; ++i) w.step(1.0 / 120.0);
        Vec3 p1 = w.total_linear_momentum();
        double e1 = w.total_kinetic_energy();

        CHECK_NEAR(p1.x, p0.x, 1e-6);
        CHECK_NEAR(e1, e0, 0.05);
        CHECK(w.get_body(a)->vel.x < 0.0);
        CHECK(w.get_body(b)->vel.x > 0.0);
    }

    // 4. Box stacking stability on static ground plane
    {
        PhysicsWorld w;
        w.settings.substeps = 4;
        w.settings.velocity_iterations = 25;
        w.add_plane({0, 1, 0}, 0.0);
        auto b1 = w.add_box({0, 0.5, 0}, {0.5, 0.5, 0.5}, 2.0);
        auto b2 = w.add_box({0.05, 1.5, 0}, {0.45, 0.5, 0.45}, 1.5);
        for (int i = 0; i < 180; ++i) w.step(1.0 / 60.0);
        CHECK_NEAR(w.get_body(b1)->pos.y, 0.5, 0.02);
        CHECK_NEAR(w.get_body(b2)->pos.y, 1.5, 0.03);
        CHECK(w.get_body(b2)->vel.length() < 0.05);
    }

    // 5. Dynamic 3D rigid-body Slider-Crank linkage using Hinge + Distance + Slider joints
    {
        PhysicsWorld w;
        w.gravity = {0, 0, 0};
        w.settings.substeps = 8;
        w.settings.velocity_iterations = 40;

        const double r = 0.5;
        const double L = 1.8;

        auto frame = w.add_box({0, 0, 0}, {0.2, 0.2, 0.2}, 0.0, BodyType::Static);
        auto crank = w.add_box({0, 0, 0}, {0.1, 0.3, 0.1}, 2.0);
        auto piston = w.add_box({0, r + L, 0}, {0.2, 0.2, 0.2}, 0.5);

        w.get_body(frame)->collision_mask = 0;
        w.get_body(crank)->collision_mask = 0;
        w.get_body(piston)->collision_mask = 0;
        w.get_body(crank)->angular_damping = 0.0;
        w.get_body(piston)->linear_damping = 0.0;

        // Hinge crank to frame at origin around Z axis, driven by motor at 10 rad/s
        auto hinge_id = w.add_hinge_joint(frame, crank, {0, 0, 0}, {0, 0, 1});
        auto* hj = w.get_joint(hinge_id);
        hj->enable_motor = true;
        hj->motor_target_vel = 10.0;
        hj->motor_max_force = 500.0;

        // Slider piston along +Y axis
        w.add_slider_joint(frame, piston, {0, r + L, 0}, {0, 1, 0});

        // Connecting rod: DistanceJoint from crankpin (0, r, 0) in crank local to piston center (0, 0, 0)
        w.add_distance_joint(crank, piston, {0, r, 0}, {0, 0, 0}, L, 0.0);

        for (int i = 0; i < 60; ++i) w.step(1.0 / 120.0);

        // Extract crank angle around Z
        Vec3 crank_pin = w.get_body(crank)->local_to_world({0, r, 0});
        double theta = std::atan2(-crank_pin.x, crank_pin.y); // angle from +Y toward -X? Wait: verify distance!
        double pin_to_piston = (w.get_body(piston)->pos - crank_pin).length();
        CHECK_NEAR(pin_to_piston, L, 0.015);
        CHECK_NEAR(w.get_body(piston)->pos.x, 0.0, 0.01);
        CHECK_NEAR(w.get_body(crank)->ang_vel.z, 10.0, 0.2);
        (void)theta;
    }

    // 6. GearJoint 2:1 timing ratio (crankshaft to camshaft)
    {
        PhysicsWorld w;
        w.gravity = {0, 0, 0};
        w.settings.substeps = 4;
        w.settings.velocity_iterations = 30;
        auto frame = w.add_box({0, 0, 0}, {0.2, 0.2, 0.2}, 0.0, BodyType::Static);
        auto crank = w.add_sphere({0, 0, 0}, 0.3, 4.0);
        auto cam = w.add_sphere({1, 0, 0}, 0.3, 1.0);
        w.get_body(frame)->collision_mask = 0;
        w.get_body(crank)->collision_mask = 0;
        w.get_body(cam)->collision_mask = 0;
        w.get_body(crank)->angular_damping = 0.0;
        w.get_body(cam)->angular_damping = 0.0;

        auto h1 = w.add_hinge_joint(frame, crank, {0, 0, 0}, {0, 0, 1});
        w.add_hinge_joint(frame, cam, {1, 0, 0}, {0, 0, 1});
        // omega_crank + (-2.0) * omega_cam = 0  =>  omega_cam = 0.5 * omega_crank
        w.add_gear_joint(crank, cam, {0, 0, 1}, {0, 0, 1}, -2.0);

        w.get_joint(h1)->enable_motor = true;
        w.get_joint(h1)->motor_target_vel = 20.0;
        w.get_joint(h1)->motor_max_force = 200.0;

        for (int i = 0; i < 60; ++i) w.step(1.0 / 60.0);

        CHECK_NEAR(w.get_body(crank)->ang_vel.z, 20.0, 0.1);
        CHECK_NEAR(w.get_body(cam)->ang_vel.z, 10.0, 0.1);
    }

    std::cout << "test_math_dynamics: ALL PASSED\n";
    return 0;
}
