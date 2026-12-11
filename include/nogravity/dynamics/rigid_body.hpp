#pragma once

#include "nogravity/core/math.hpp"
#include "nogravity/core/types.hpp"
#include <cstdint>

namespace nogravity {

enum class BodyType : std::uint8_t {
    Dynamic = 0,
    Static = 1,
    Kinematic = 2
};

enum class ShapeType : std::uint8_t {
    None = 0,
    Sphere = 1,
    Box = 2,
    Capsule = 3,
    Plane = 4
};

struct CollisionShape {
    ShapeType type = ShapeType::None;
    Real radius = 0.5;                // Sphere, Capsule
    Real height = 1.0;                // Capsule segment length along local Y
    Vec3 half_extents{0.5, 0.5, 0.5}; // Box
    Vec3 plane_normal{0.0, 1.0, 0.0}; // Plane (world normal if static, or local normal)
    Real plane_offset = 0.0;          // Plane d: n.x = d

    static CollisionShape sphere(Real r) {
        CollisionShape s;
        s.type = ShapeType::Sphere;
        s.radius = r;
        return s;
    }

    static CollisionShape box(const Vec3& half_ext) {
        CollisionShape s;
        s.type = ShapeType::Box;
        s.half_extents = half_ext;
        return s;
    }

    static CollisionShape capsule(Real r, Real segment_height) {
        CollisionShape s;
        s.type = ShapeType::Capsule;
        s.radius = r;
        s.height = segment_height;
        return s;
    }

    static CollisionShape plane(const Vec3& normal, Real offset = 0.0) {
        CollisionShape s;
        s.type = ShapeType::Plane;
        s.plane_normal = normal.normalized();
        s.plane_offset = offset;
        return s;
    }
};

struct RigidBody {
    std::uint32_t id = 0;
    BodyType type = BodyType::Dynamic;
    CollisionShape shape{};

    // Transform & Velocities
    Vec3 pos{0, 0, 0};
    Quat quat = Quat::identity();
    Vec3 vel{0, 0, 0};
    Vec3 ang_vel{0, 0, 0};

    // Mass & Inertia
    Real mass = 1.0;
    Real inv_mass = 1.0;
    Mat3 inertia_local = Mat3::identity();
    Mat3 inv_inertia_local = Mat3::identity();
    Mat3 inv_inertia_world = Mat3::identity();

    // Force/Torque accumulators (cleared after step)
    Vec3 force{0, 0, 0};
    Vec3 torque{0, 0, 0};

    // Material & Damping
    Real restitution = 0.2;
    Real friction = 0.5;
    Real linear_damping = 0.01;
    Real angular_damping = 0.01;
    Real gravity_scale = 1.0;

    // Collision filtering
    std::uint32_t collision_layer = 1;
    std::uint32_t collision_mask = 0xFFFFFFFFu;

    void set_mass_and_inertia(Real m, const Mat3& inertia) {
        if (type != BodyType::Dynamic || m <= 0.0) {
            mass = 0.0;
            inv_mass = 0.0;
            inertia_local = Mat3::zero();
            inv_inertia_local = Mat3::zero();
            inv_inertia_world = Mat3::zero();
            return;
        }
        mass = m;
        inv_mass = 1.0 / m;
        inertia_local = inertia;
        inv_inertia_local = inertia.inverse();
        update_inertia_world();
    }

    void set_auto_inertia(Real m) {
        if (type != BodyType::Dynamic || m <= 0.0) {
            set_mass_and_inertia(0.0, Mat3::zero());
            return;
        }
        Mat3 I = Mat3::identity();
        switch (shape.type) {
            case ShapeType::Sphere:
                I = math::inertia_sphere(m, shape.radius);
                break;
            case ShapeType::Box:
                I = math::inertia_box(m, shape.half_extents);
                break;
            case ShapeType::Capsule:
                I = math::inertia_capsule_y(m, shape.radius, shape.height);
                break;
            default:
                I = Mat3::diagonal(m * 0.4, m * 0.4, m * 0.4);
                break;
        }
        set_mass_and_inertia(m, I);
    }

    void set_static() {
        type = BodyType::Static;
        inv_mass = 0.0;
        inv_inertia_local = Mat3::zero();
        inv_inertia_world = Mat3::zero();
        vel = {0, 0, 0};
        ang_vel = {0, 0, 0};
    }

    void set_kinematic() {
        type = BodyType::Kinematic;
        inv_mass = 0.0;
        inv_inertia_local = Mat3::zero();
        inv_inertia_world = Mat3::zero();
    }

    void update_inertia_world() {
        if (type != BodyType::Dynamic) {
            inv_inertia_world = Mat3::zero();
            return;
        }
        Mat3 R = quat.to_mat3();
        inv_inertia_world = R * inv_inertia_local * R.transposed();
    }

    Vec3 local_to_world(const Vec3& local_p) const {
        return pos + quat.rotate(local_p);
    }

    Vec3 world_to_local(const Vec3& world_p) const {
        return quat.unrotate(world_p - pos);
    }

    Vec3 velocity_at_world_point(const Vec3& world_p) const {
        return vel + ang_vel.cross(world_p - pos);
    }

    void apply_force(const Vec3& f) {
        if (type == BodyType::Dynamic) force += f;
    }

    void apply_force_at_world_point(const Vec3& f, const Vec3& world_p) {
        if (type == BodyType::Dynamic) {
            force += f;
            torque += (world_p - pos).cross(f);
        }
    }

    void apply_torque(const Vec3& t) {
        if (type == BodyType::Dynamic) torque += t;
    }

    void apply_impulse_at_rel(const Vec3& impulse, const Vec3& r) {
        if (type != BodyType::Dynamic) return;
        vel += impulse * inv_mass;
        ang_vel += inv_inertia_world * r.cross(impulse);
    }

    Real kinetic_energy() const {
        if (type != BodyType::Dynamic) return 0.0;
        Mat3 R = quat.to_mat3();
        Mat3 I_world = R * inertia_local * R.transposed();
        return 0.5 * mass * vel.length_sq() + 0.5 * ang_vel.dot(I_world * ang_vel);
    }

    AABB compute_aabb() const {
        switch (shape.type) {
            case ShapeType::Sphere: {
                Vec3 r(shape.radius);
                return {pos - r, pos + r};
            }
            case ShapeType::Box: {
                Mat3 R = quat.to_mat3();
                Vec3 e = shape.half_extents;
                Vec3 world_e{
                    std::abs(R.m[0][0]) * e.x + std::abs(R.m[0][1]) * e.y + std::abs(R.m[0][2]) * e.z,
                    std::abs(R.m[1][0]) * e.x + std::abs(R.m[1][1]) * e.y + std::abs(R.m[1][2]) * e.z,
                    std::abs(R.m[2][0]) * e.x + std::abs(R.m[2][1]) * e.y + std::abs(R.m[2][2]) * e.z
                };
                return {pos - world_e, pos + world_e};
            }
            case ShapeType::Capsule: {
                Vec3 axis = quat.rotate({0.0, 0.5 * shape.height, 0.0});
                Vec3 a = pos - axis;
                Vec3 b = pos + axis;
                Vec3 mn{std::min(a.x, b.x) - shape.radius, std::min(a.y, b.y) - shape.radius, std::min(a.z, b.z) - shape.radius};
                Vec3 mx{std::max(a.x, b.x) + shape.radius, std::max(a.y, b.y) + shape.radius, std::max(a.z, b.z) + shape.radius};
                return {mn, mx};
            }
            case ShapeType::Plane: {
                constexpr Real big = 1e6;
                return {{-big, -big, -big}, {big, big, big}};
            }
            default:
                return {pos, pos};
        }
    }
};

} // namespace nogravity
