#include "nogravity/dynamics/world.hpp"
#include "nogravity/core/math.hpp"
#include <algorithm>
#include <cmath>

namespace nogravity {

std::uint32_t PhysicsWorld::add_body(const RigidBody& body) {
    RigidBody b = body;
    b.id = static_cast<std::uint32_t>(bodies_.size());
    b.update_inertia_world();
    bodies_.push_back(b);
    return b.id;
}

std::uint32_t PhysicsWorld::add_sphere(const Vec3& pos, Real radius, Real mass, BodyType type) {
    RigidBody b;
    b.type = type;
    b.pos = pos;
    b.shape = CollisionShape::sphere(radius);
    if (type == BodyType::Dynamic) b.set_auto_inertia(mass);
    else if (type == BodyType::Static) b.set_static();
    else b.set_kinematic();
    return add_body(b);
}

std::uint32_t PhysicsWorld::add_box(const Vec3& pos, const Vec3& half_extents, Real mass, BodyType type) {
    RigidBody b;
    b.type = type;
    b.pos = pos;
    b.shape = CollisionShape::box(half_extents);
    if (type == BodyType::Dynamic) b.set_auto_inertia(mass);
    else if (type == BodyType::Static) b.set_static();
    else b.set_kinematic();
    return add_body(b);
}

std::uint32_t PhysicsWorld::add_capsule(const Vec3& pos, Real radius, Real height, Real mass, BodyType type) {
    RigidBody b;
    b.type = type;
    b.pos = pos;
    b.shape = CollisionShape::capsule(radius, height);
    if (type == BodyType::Dynamic) b.set_auto_inertia(mass);
    else if (type == BodyType::Static) b.set_static();
    else b.set_kinematic();
    return add_body(b);
}

std::uint32_t PhysicsWorld::add_plane(const Vec3& normal, Real offset) {
    RigidBody b;
    b.type = BodyType::Static;
    b.shape = CollisionShape::plane(normal, offset);
    b.set_static();
    return add_body(b);
}

std::uint32_t PhysicsWorld::add_distance_joint(std::uint32_t a, std::uint32_t b,
                                               const Vec3& local_a, const Vec3& local_b,
                                               Real rest_length, Real compliance) {
    Joint j;
    j.id = static_cast<std::uint32_t>(joints_.size());
    j.type = JointType::Distance;
    j.body_a = a;
    j.body_b = b;
    j.local_anchor_a = local_a;
    j.local_anchor_b = local_b;
    if (rest_length < 0.0 && a < bodies_.size() && b < bodies_.size()) {
        Vec3 pa = bodies_[a].local_to_world(local_a);
        Vec3 pb = bodies_[b].local_to_world(local_b);
        j.rest_length = (pb - pa).length();
    } else {
        j.rest_length = std::max(0.0, rest_length);
    }
    j.compliance = compliance;
    joints_.push_back(j);
    return j.id;
}

std::uint32_t PhysicsWorld::add_spherical_joint(std::uint32_t a, std::uint32_t b, const Vec3& world_anchor) {
    Joint j;
    j.id = static_cast<std::uint32_t>(joints_.size());
    j.type = JointType::Spherical;
    j.body_a = a;
    j.body_b = b;
    if (a < bodies_.size()) j.local_anchor_a = bodies_[a].world_to_local(world_anchor);
    if (b < bodies_.size()) j.local_anchor_b = bodies_[b].world_to_local(world_anchor);
    joints_.push_back(j);
    return j.id;
}

std::uint32_t PhysicsWorld::add_hinge_joint(std::uint32_t a, std::uint32_t b,
                                            const Vec3& world_anchor, const Vec3& world_axis) {
    Joint j;
    j.id = static_cast<std::uint32_t>(joints_.size());
    j.type = JointType::Hinge;
    j.body_a = a;
    j.body_b = b;
    Vec3 ax = world_axis.normalized();
    if (a < bodies_.size()) {
        j.local_anchor_a = bodies_[a].world_to_local(world_anchor);
        j.local_axis_a = bodies_[a].quat.unrotate(ax).normalized();
    }
    if (b < bodies_.size()) {
        j.local_anchor_b = bodies_[b].world_to_local(world_anchor);
        j.local_axis_b = bodies_[b].quat.unrotate(ax).normalized();
    }
    joints_.push_back(j);
    return j.id;
}

std::uint32_t PhysicsWorld::add_slider_joint(std::uint32_t a, std::uint32_t b,
                                             const Vec3& world_anchor, const Vec3& world_axis) {
    Joint j;
    j.id = static_cast<std::uint32_t>(joints_.size());
    j.type = JointType::Slider;
    j.body_a = a;
    j.body_b = b;
    Vec3 ax = world_axis.normalized();
    if (a < bodies_.size() && b < bodies_.size()) {
        j.local_anchor_a = bodies_[a].world_to_local(world_anchor);
        j.local_anchor_b = bodies_[b].world_to_local(world_anchor);
        j.local_axis_a = bodies_[a].quat.unrotate(ax).normalized();
        j.local_axis_b = bodies_[b].quat.unrotate(ax).normalized();
        j.reference_rel_quat = (bodies_[a].quat.conjugate() * bodies_[b].quat).normalized();
    }
    joints_.push_back(j);
    return j.id;
}

std::uint32_t PhysicsWorld::add_gear_joint(std::uint32_t a, std::uint32_t b,
                                           const Vec3& axis_a_local, const Vec3& axis_b_local, Real ratio) {
    Joint j;
    j.id = static_cast<std::uint32_t>(joints_.size());
    j.type = JointType::Gear;
    j.body_a = a;
    j.body_b = b;
    j.local_axis_a = axis_a_local.normalized();
    j.local_axis_b = axis_b_local.normalized();
    j.gear_ratio = ratio;
    joints_.push_back(j);
    return j.id;
}

std::uint32_t PhysicsWorld::add_spring_damper(std::uint32_t a, std::uint32_t b,
                                              const Vec3& local_a, const Vec3& local_b,
                                              Real stiffness, Real damping, Real rest_length) {
    SpringDamper s;
    s.id = static_cast<std::uint32_t>(springs_.size());
    s.body_a = a;
    s.body_b = b;
    s.local_anchor_a = local_a;
    s.local_anchor_b = local_b;
    s.stiffness = stiffness;
    s.damping = damping;
    if (rest_length < 0.0 && a < bodies_.size() && b < bodies_.size()) {
        Vec3 pa = bodies_[a].local_to_world(local_a);
        Vec3 pb = bodies_[b].local_to_world(local_b);
        s.rest_length = (pb - pa).length();
    } else {
        s.rest_length = std::max(0.0, rest_length);
    }
    springs_.push_back(s);
    return s.id;
}

RigidBody* PhysicsWorld::get_body(std::uint32_t id) {
    return id < bodies_.size() ? &bodies_[id] : nullptr;
}
const RigidBody* PhysicsWorld::get_body(std::uint32_t id) const {
    return id < bodies_.size() ? &bodies_[id] : nullptr;
}
Joint* PhysicsWorld::get_joint(std::uint32_t id) {
    return id < joints_.size() ? &joints_[id] : nullptr;
}
const Joint* PhysicsWorld::get_joint(std::uint32_t id) const {
    return id < joints_.size() ? &joints_[id] : nullptr;
}

void PhysicsWorld::clear() {
    bodies_.clear();
    joints_.clear();
    springs_.clear();
    manifolds_.clear();
}

Real PhysicsWorld::total_kinetic_energy() const {
    Real ke = 0.0;
    for (const auto& b : bodies_) ke += b.kinetic_energy();
    return ke;
}

Vec3 PhysicsWorld::total_linear_momentum() const {
    Vec3 p{0, 0, 0};
    for (const auto& b : bodies_) {
        if (b.type == BodyType::Dynamic) p += b.vel * b.mass;
    }
    return p;
}

void PhysicsWorld::step(Real dt) {
    if (dt <= 0.0) return;
    const int substeps = std::max(1, settings.substeps);
    const Real sub_dt = dt / static_cast<Real>(substeps);

    for (int s = 0; s < substeps; ++s) {
        step_sub(sub_dt);
    }

    // Clear user-applied forces/torques after all substeps
    for (auto& b : bodies_) {
        b.force = {0, 0, 0};
        b.torque = {0, 0, 0};
    }
}

void PhysicsWorld::step_sub(Real sub_dt) {
    if (pre_substep_callback) {
        pre_substep_callback(*this, sub_dt);
    }

    // 1. Compute spring-damper forces (temporarily added, removed or integrated directly)
    std::vector<Vec3> spring_f(bodies_.size(), Vec3{0, 0, 0});
    std::vector<Vec3> spring_t(bodies_.size(), Vec3{0, 0, 0});
    for (const auto& s : springs_) {
        if (s.body_a >= bodies_.size() || s.body_b >= bodies_.size()) continue;
        const RigidBody& a = bodies_[s.body_a];
        const RigidBody& b = bodies_[s.body_b];
        Vec3 pa = a.local_to_world(s.local_anchor_a);
        Vec3 pb = b.local_to_world(s.local_anchor_b);
        Vec3 d = pb - pa;
        Real len = d.length();
        Vec3 n = len > 1e-12 ? (d / len) : Vec3{0, 1, 0};
        Vec3 dv = b.velocity_at_world_point(pb) - a.velocity_at_world_point(pa);
        Real f_mag = s.stiffness * (len - s.rest_length) + s.damping * dv.dot(n);
        Vec3 f = n * f_mag;
        if (a.type == BodyType::Dynamic) {
            spring_f[s.body_a] += f;
            spring_t[s.body_a] += (pa - a.pos).cross(f);
        }
        if (b.type == BodyType::Dynamic) {
            spring_f[s.body_b] -= f;
            spring_t[s.body_b] -= (pb - b.pos).cross(f);
        }
    }

    // 2. Integrate velocities from gravity, external forces, springs, and damping
    for (std::size_t i = 0; i < bodies_.size(); ++i) {
        RigidBody& b = bodies_[i];
        if (b.type != BodyType::Dynamic) continue;
        b.update_inertia_world();

        Vec3 total_f = b.force + spring_f[i] + gravity * (b.mass * b.gravity_scale);
        Vec3 total_t = b.torque + spring_t[i];

        b.vel += (total_f * b.inv_mass) * sub_dt;
        // Include gyroscopic torque term? Semi-implicit: ang_vel += I^-1 * (T - w x (I*w)) * dt
        Mat3 R = b.quat.to_mat3();
        Mat3 I_world = R * b.inertia_local * R.transposed();
        Vec3 gyro = b.ang_vel.cross(I_world * b.ang_vel);
        b.ang_vel += (b.inv_inertia_world * (total_t - gyro)) * sub_dt;

        if (b.linear_damping > 0.0) {
            b.vel *= std::exp(-b.linear_damping * sub_dt);
        }
        if (b.angular_damping > 0.0) {
            b.ang_vel *= std::exp(-b.angular_damping * sub_dt);
        }
    }

    // 3. Collision detection
    detect_collisions(bodies_, manifolds_);

    // Precompute contact solver data
    struct PreparedContact {
        std::uint32_t a, b;
        Real restitution, friction;
        struct Pt {
            Vec3 ra, rb, n, t1, t2;
            Real kn, kt1, kt2;
            Real bias;
            Real accum_n = 0, accum_t1 = 0, accum_t2 = 0;
        };
        std::vector<Pt> pts;
    };

    std::vector<PreparedContact> pcontacts;
    pcontacts.reserve(manifolds_.size());

    for (const auto& m : manifolds_) {
        if (m.points.empty()) continue;
        const RigidBody& ba = bodies_[m.body_a];
        const RigidBody& bb = bodies_[m.body_b];
        PreparedContact pc;
        pc.a = m.body_a;
        pc.b = m.body_b;
        pc.restitution = m.restitution;
        pc.friction = m.friction;
        pc.pts.reserve(m.points.size());

        for (const auto& cp : m.points) {
            PreparedContact::Pt pt;
            pt.ra = cp.position - ba.pos;
            pt.rb = cp.position - bb.pos;
            pt.n = cp.normal;
            math::build_orthonormal_basis(pt.n, pt.t1, pt.t2);

            auto eff_mass = [&](const Vec3& dir) {
                Vec3 rax = pt.ra.cross(dir);
                Vec3 rbx = pt.rb.cross(dir);
                Real k = ba.inv_mass + bb.inv_mass
                       + rax.dot(ba.inv_inertia_world * rax)
                       + rbx.dot(bb.inv_inertia_world * rbx);
                return k > 1e-18 ? 1.0 / k : 0.0;
            };

            pt.kn = eff_mass(pt.n);
            pt.kt1 = eff_mass(pt.t1);
            pt.kt2 = eff_mass(pt.t2);

            Vec3 dv = (bb.vel + bb.ang_vel.cross(pt.rb)) - (ba.vel + ba.ang_vel.cross(pt.ra));
            Real vn = dv.dot(pt.n);
            Real rest_bias = (-vn > settings.restitution_velocity_threshold) ? (m.restitution * vn) : 0.0;
            Real pen = std::max(0.0, cp.penetration - settings.penetration_slop);
            pt.bias = -(settings.baumgarte / sub_dt) * pen + rest_bias;
            pc.pts.push_back(pt);
        }
        pcontacts.push_back(std::move(pc));
    }

    // 4. Prepare & warm-start joints
    for (auto& j : joints_) {
        if (j.body_a >= bodies_.size() || j.body_b >= bodies_.size()) continue;
        prepare_joint(j, bodies_[j.body_a], bodies_[j.body_b], sub_dt);
        warm_start_joint(j, bodies_[j.body_a], bodies_[j.body_b]);
    }

    // 5. Projected Gauss-Seidel iterations
    const int iters = std::max(1, settings.velocity_iterations);
    for (int iter = 0; iter < iters; ++iter) {
        for (auto& j : joints_) {
            if (j.body_a >= bodies_.size() || j.body_b >= bodies_.size()) continue;
            solve_joint_velocity(j, bodies_[j.body_a], bodies_[j.body_b]);
        }

        for (auto& pc : pcontacts) {
            RigidBody& ba = bodies_[pc.a];
            RigidBody& bb = bodies_[pc.b];
            for (auto& pt : pc.pts) {
                // Normal impulse
                Vec3 dv = (bb.vel + bb.ang_vel.cross(pt.rb)) - (ba.vel + ba.ang_vel.cross(pt.ra));
                Real vn = dv.dot(pt.n);
                Real lambda_n = -(vn + pt.bias) * pt.kn;
                Real old_n = pt.accum_n;
                pt.accum_n = std::max(0.0, old_n + lambda_n);
                Real dn = pt.accum_n - old_n;
                Vec3 imp_n = pt.n * dn;
                ba.apply_impulse_at_rel(-imp_n, pt.ra);
                bb.apply_impulse_at_rel(imp_n, pt.rb);

                // Friction impulses (Coulomb cone approximation)
                dv = (bb.vel + bb.ang_vel.cross(pt.rb)) - (ba.vel + ba.ang_vel.cross(pt.ra));
                Real vt1 = dv.dot(pt.t1);
                Real vt2 = dv.dot(pt.t2);
                Real l1 = -vt1 * pt.kt1;
                Real l2 = -vt2 * pt.kt2;
                Real max_f = pc.friction * pt.accum_n;
                Real new_t1 = pt.accum_t1 + l1;
                Real new_t2 = pt.accum_t2 + l2;
                Real mag = std::sqrt(new_t1 * new_t1 + new_t2 * new_t2);
                if (mag > max_f && mag > 1e-18) {
                    Real scale = max_f / mag;
                    new_t1 *= scale;
                    new_t2 *= scale;
                }
                Real dt1 = new_t1 - pt.accum_t1;
                Real dt2 = new_t2 - pt.accum_t2;
                pt.accum_t1 = new_t1;
                pt.accum_t2 = new_t2;
                Vec3 imp_t = pt.t1 * dt1 + pt.t2 * dt2;
                ba.apply_impulse_at_rel(-imp_t, pt.ra);
                bb.apply_impulse_at_rel(imp_t, pt.rb);
            }
        }
    }

    // 6. Integrate positions and orientations
    for (auto& b : bodies_) {
        if (b.type == BodyType::Static) continue;
        b.pos += b.vel * sub_dt;
        b.quat.integrate(b.ang_vel, sub_dt);
        b.update_inertia_world();
    }
}

} // namespace nogravity
