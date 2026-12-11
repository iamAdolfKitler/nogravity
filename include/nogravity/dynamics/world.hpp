#pragma once

#include "nogravity/dynamics/collision.hpp"
#include "nogravity/dynamics/joints.hpp"
#include "nogravity/dynamics/rigid_body.hpp"
#include <cstdint>
#include <functional>
#include <vector>

namespace nogravity {

struct SolverSettings {
    int velocity_iterations = 20;
    int substeps = 4;
    Real baumgarte = 0.2;
    Real penetration_slop = 0.001;
    Real restitution_velocity_threshold = 0.5;
};

class PhysicsWorld {
public:
    Vec3 gravity{0.0, -9.80665, 0.0};
    SolverSettings settings{};

    // Optional per-substep callback (e.g., to apply engine combustion torque or aero forces)
    std::function<void(PhysicsWorld&, Real sub_dt)> pre_substep_callback;

    std::uint32_t add_body(const RigidBody& body);
    std::uint32_t add_sphere(const Vec3& pos, Real radius, Real mass, BodyType type = BodyType::Dynamic);
    std::uint32_t add_box(const Vec3& pos, const Vec3& half_extents, Real mass, BodyType type = BodyType::Dynamic);
    std::uint32_t add_capsule(const Vec3& pos, Real radius, Real height, Real mass, BodyType type = BodyType::Dynamic);
    std::uint32_t add_plane(const Vec3& normal, Real offset = 0.0);

    std::uint32_t add_distance_joint(std::uint32_t a, std::uint32_t b,
                                     const Vec3& local_a, const Vec3& local_b,
                                     Real rest_length = -1.0, Real compliance = 0.0);
    std::uint32_t add_spherical_joint(std::uint32_t a, std::uint32_t b, const Vec3& world_anchor);
    std::uint32_t add_hinge_joint(std::uint32_t a, std::uint32_t b,
                                  const Vec3& world_anchor, const Vec3& world_axis);
    std::uint32_t add_slider_joint(std::uint32_t a, std::uint32_t b,
                                   const Vec3& world_anchor, const Vec3& world_axis);
    std::uint32_t add_gear_joint(std::uint32_t a, std::uint32_t b,
                                 const Vec3& axis_a_local, const Vec3& axis_b_local, Real ratio);
    std::uint32_t add_spring_damper(std::uint32_t a, std::uint32_t b,
                                    const Vec3& local_a, const Vec3& local_b,
                                    Real stiffness, Real damping, Real rest_length = -1.0);

    RigidBody* get_body(std::uint32_t id);
    const RigidBody* get_body(std::uint32_t id) const;
    Joint* get_joint(std::uint32_t id);
    const Joint* get_joint(std::uint32_t id) const;

    std::vector<RigidBody>& bodies() { return bodies_; }
    const std::vector<RigidBody>& bodies() const { return bodies_; }
    std::vector<Joint>& joints() { return joints_; }
    const std::vector<Joint>& joints() const { return joints_; }
    const std::vector<ContactManifold>& contacts() const { return manifolds_; }

    void step(Real dt);

    Real total_kinetic_energy() const;
    Vec3 total_linear_momentum() const;
    void clear();

private:
    void step_sub(Real sub_dt);

    std::vector<RigidBody> bodies_;
    std::vector<Joint> joints_;
    std::vector<SpringDamper> springs_;
    std::vector<ContactManifold> manifolds_;
};

} // namespace nogravity
