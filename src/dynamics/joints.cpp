#include "nogravity/dynamics/joints.hpp"
#include "nogravity/core/math.hpp"
#include <algorithm>
#include <cmath>

namespace nogravity {

namespace {

inline Mat3 point_effective_mass(const RigidBody& a, const RigidBody& b, const Vec3& ra, const Vec3& rb) {
    Mat3 skew_ra = Mat3::skew(ra);
    Mat3 skew_rb = Mat3::skew(rb);
    Real im = a.inv_mass + b.inv_mass;
    Mat3 K = Mat3::diagonal(im, im, im)
           - skew_ra * a.inv_inertia_world * skew_ra
           - skew_rb * b.inv_inertia_world * skew_rb;
    return K;
}

inline Real directional_effective_mass(const RigidBody& a, const RigidBody& b,
                                       const Vec3& ra, const Vec3& rb, const Vec3& dir) {
    Vec3 ra_x_n = ra.cross(dir);
    Vec3 rb_x_n = rb.cross(dir);
    return a.inv_mass + b.inv_mass
         + ra_x_n.dot(a.inv_inertia_world * ra_x_n)
         + rb_x_n.dot(b.inv_inertia_world * rb_x_n);
}

inline void apply_lin_pair(RigidBody& a, RigidBody& b, const Vec3& ra, const Vec3& rb, const Vec3& p) {
    a.apply_impulse_at_rel(-p, ra);
    b.apply_impulse_at_rel(p, rb);
}

inline void apply_ang_pair(RigidBody& a, RigidBody& b, const Vec3& h) {
    if (a.type == BodyType::Dynamic) a.ang_vel -= a.inv_inertia_world * h;
    if (b.type == BodyType::Dynamic) b.ang_vel += b.inv_inertia_world * h;
}

} // namespace

void prepare_joint(Joint& j, RigidBody& a, RigidBody& b, Real dt) {
    if (dt <= 0.0) return;

    j.r_a = a.quat.rotate(j.local_anchor_a);
    j.r_b = b.quat.rotate(j.local_anchor_b);
    Vec3 p_a = a.pos + j.r_a;
    Vec3 p_b = b.pos + j.r_b;

    switch (j.type) {
        case JointType::Distance: {
            Vec3 d = p_b - p_a;
            Real len = d.length();
            j.n_world = len > 1e-12 ? (d / len) : Vec3{0.0, 1.0, 0.0};
            Real C = len - j.rest_length;
            Real k = directional_effective_mass(a, b, j.r_a, j.r_b, j.n_world);
            if (j.compliance > 0.0) {
                Real alpha = j.compliance / (dt * dt);
                Real beta_d = (j.damping > 0.0) ? (j.damping / dt) : 0.0;
                j.gamma = alpha + beta_d;
                j.k_scalar = (k + j.gamma > 1e-18) ? 1.0 / (k + j.gamma) : 0.0;
                j.scalar_bias = C / dt;
            } else {
                j.gamma = 0.0;
                j.k_scalar = (k > 1e-18) ? 1.0 / k : 0.0;
                j.scalar_bias = (j.baumgarte / dt) * C;
            }
            break;
        }
        case JointType::Spherical: {
            j.k_lin = point_effective_mass(a, b, j.r_a, j.r_b);
            j.pos_bias = (j.baumgarte / dt) * (p_b - p_a);
            break;
        }
        case JointType::Hinge: {
            j.k_lin = point_effective_mass(a, b, j.r_a, j.r_b);
            j.pos_bias = (j.baumgarte / dt) * (p_b - p_a);

            j.axis_a_w = a.quat.rotate(j.local_axis_a).normalized();
            j.axis_b_w = b.quat.rotate(j.local_axis_b).normalized();
            math::build_orthonormal_basis(j.axis_a_w, j.t1_world, j.t2_world);

            // Angular alignment error: axis_a x axis_b projected on t1, t2
            Vec3 cross_ab = j.axis_a_w.cross(j.axis_b_w);
            j.ang_bias = {
                (j.baumgarte / dt) * cross_ab.dot(j.t1_world),
                (j.baumgarte / dt) * cross_ab.dot(j.t2_world),
                0.0
            };

            Real k_m = j.axis_a_w.dot(a.inv_inertia_world * j.axis_a_w)
                     + j.axis_a_w.dot(b.inv_inertia_world * j.axis_a_w);
            j.k_motor = (k_m > 1e-18) ? 1.0 / k_m : 0.0;
            j.gamma = j.motor_max_force * dt;
            break;
        }
        case JointType::Slider: {
            j.axis_a_w = a.quat.rotate(j.local_axis_a).normalized();
            math::build_orthonormal_basis(j.axis_a_w, j.t1_world, j.t2_world);

            // Exact prismatic lever arm for A: p_b - pos_a
            j.r_a = p_b - a.pos;
            Vec3 d = p_b - p_a;

            j.pos_bias = {
                (j.baumgarte / dt) * d.dot(j.t1_world),
                (j.baumgarte / dt) * d.dot(j.t2_world),
                0.0
            };

            // Rotational error from reference relative quaternion:
            // q_rel = q_b * (q_a * ref_rel)^*
            Quat q_target = (a.quat * j.reference_rel_quat).normalized();
            Quat q_err = (b.quat * q_target.conjugate()).normalized();
            if (q_err.w < 0.0) { q_err.w = -q_err.w; q_err.x = -q_err.x; q_err.y = -q_err.y; q_err.z = -q_err.z; }
            j.ang_bias = (2.0 * j.baumgarte / dt) * Vec3{q_err.x, q_err.y, q_err.z};

            Real s = d.dot(j.axis_a_w);
            j.limit_active_low = j.enable_limits && (s <= j.lower_limit);
            j.limit_active_high = j.enable_limits && (s >= j.upper_limit);
            j.limit_bias = 0.0;
            if (j.limit_active_low) j.limit_bias = (j.baumgarte / dt) * (s - j.lower_limit);
            else if (j.limit_active_high) j.limit_bias = (j.baumgarte / dt) * (s - j.upper_limit);

            Real k_ax = directional_effective_mass(a, b, j.r_a, j.r_b, j.axis_a_w);
            j.k_motor = (k_ax > 1e-18) ? 1.0 / k_ax : 0.0;
            j.gamma = j.motor_max_force * dt;

            // Optional axial spring-damper along slide axis (applied as impulse-equivalent force)
            if (j.slider_spring_k > 0.0 || j.slider_spring_damping > 0.0) {
                Vec3 rel_v = b.velocity_at_world_point(p_b) - a.velocity_at_world_point(p_b);
                Real s_vel = rel_v.dot(j.axis_a_w);
                Real f_spring = -j.slider_spring_k * (s - j.slider_spring_rest) - j.slider_spring_damping * s_vel;
                apply_lin_pair(a, b, j.r_a, j.r_b, j.axis_a_w * (f_spring * dt));
            }
            break;
        }
        case JointType::Gear: {
            j.axis_a_w = a.quat.rotate(j.local_axis_a).normalized();
            j.axis_b_w = b.quat.rotate(j.local_axis_b).normalized();
            Real k = j.axis_a_w.dot(a.inv_inertia_world * j.axis_a_w)
                   + j.gear_ratio * j.gear_ratio * j.axis_b_w.dot(b.inv_inertia_world * j.axis_b_w);
            j.k_scalar = (k > 1e-18) ? 1.0 / k : 0.0;
            break;
        }
    }
}

void warm_start_joint(Joint& j, RigidBody& a, RigidBody& b) {
    switch (j.type) {
        case JointType::Distance:
            apply_lin_pair(a, b, j.r_a, j.r_b, j.n_world * j.accum_scalar_impulse);
            break;
        case JointType::Spherical:
            apply_lin_pair(a, b, j.r_a, j.r_b, j.accum_linear_impulse);
            break;
        case JointType::Hinge: {
            apply_lin_pair(a, b, j.r_a, j.r_b, j.accum_linear_impulse);
            Vec3 ang_p = j.t1_world * j.accum_angular_impulse.x
                       + j.t2_world * j.accum_angular_impulse.y
                       + j.axis_a_w * j.accum_motor_impulse;
            apply_ang_pair(a, b, ang_p);
            break;
        }
        case JointType::Slider: {
            Vec3 lin_p = j.t1_world * j.accum_linear_impulse.x
                       + j.t2_world * j.accum_linear_impulse.y
                       + j.axis_a_w * (j.accum_motor_impulse + j.accum_limit_impulse);
            apply_lin_pair(a, b, j.r_a, j.r_b, lin_p);
            apply_ang_pair(a, b, j.accum_angular_impulse);
            break;
        }
        case JointType::Gear: {
            if (a.type == BodyType::Dynamic) a.ang_vel += a.inv_inertia_world * (j.axis_a_w * j.accum_scalar_impulse);
            if (b.type == BodyType::Dynamic) b.ang_vel += b.inv_inertia_world * (j.axis_b_w * (j.gear_ratio * j.accum_scalar_impulse));
            break;
        }
    }
}

void solve_joint_velocity(Joint& j, RigidBody& a, RigidBody& b) {
    switch (j.type) {
        case JointType::Distance: {
            Vec3 dv = (b.vel + b.ang_vel.cross(j.r_b)) - (a.vel + a.ang_vel.cross(j.r_a));
            Real jv = dv.dot(j.n_world);
            Real lambda = -(jv + j.scalar_bias + j.gamma * j.accum_scalar_impulse) * j.k_scalar;
            j.accum_scalar_impulse += lambda;
            apply_lin_pair(a, b, j.r_a, j.r_b, j.n_world * lambda);
            break;
        }
        case JointType::Spherical: {
            Vec3 dv = (b.vel + b.ang_vel.cross(j.r_b)) - (a.vel + a.ang_vel.cross(j.r_a));
            Vec3 lambda = j.k_lin.solve(-(dv + j.pos_bias));
            j.accum_linear_impulse += lambda;
            apply_lin_pair(a, b, j.r_a, j.r_b, lambda);
            break;
        }
        case JointType::Hinge: {
            // 1. Point-to-point 3-DOF
            Vec3 dv = (b.vel + b.ang_vel.cross(j.r_b)) - (a.vel + a.ang_vel.cross(j.r_a));
            Vec3 lambda_lin = j.k_lin.solve(-(dv + j.pos_bias));
            j.accum_linear_impulse += lambda_lin;
            apply_lin_pair(a, b, j.r_a, j.r_b, lambda_lin);

            // 2. Angular alignment 2-DOF (t1, t2)
            Vec3 dw = b.ang_vel - a.ang_vel;
            Mat3 K_ang = a.inv_inertia_world + b.inv_inertia_world;
            Real a11 = j.t1_world.dot(K_ang * j.t1_world);
            Real a12 = j.t1_world.dot(K_ang * j.t2_world);
            Real a22 = j.t2_world.dot(K_ang * j.t2_world);
            Real rhs1 = -(dw.dot(j.t1_world) + j.ang_bias.x);
            Real rhs2 = -(dw.dot(j.t2_world) + j.ang_bias.y);
            Real det = a11 * a22 - a12 * a12;
            if (std::abs(det) > 1e-18) {
                Real l1 = (rhs1 * a22 - rhs2 * a12) / det;
                Real l2 = (a11 * rhs2 - a12 * rhs1) / det;
                j.accum_angular_impulse.x += l1;
                j.accum_angular_impulse.y += l2;
                apply_ang_pair(a, b, j.t1_world * l1 + j.t2_world * l2);
            }

            // 3. Optional motor along axis_a_w
            if (j.enable_motor) {
                Real w_rel = (b.ang_vel - a.ang_vel).dot(j.axis_a_w);
                Real lambda_m = (j.motor_target_vel - w_rel) * j.k_motor;
                Real old = j.accum_motor_impulse;
                // motor_max_force stores max_impulse = max_torque * dt during step? No, compute using world dt?
                // Wait: motor_max_force is max torque (N*m); we need dt-scaled clamp, passed via k_motor?
                // Actually let's store dt * motor_max_force in j.gamma during prepare_joint!
                Real max_imp = j.gamma;
                j.accum_motor_impulse = math::clamp(old + lambda_m, -max_imp, max_imp);
                Real d_imp = j.accum_motor_impulse - old;
                apply_ang_pair(a, b, j.axis_a_w * d_imp);
            }
            break;
        }
        case JointType::Slider: {
            // 1. 2-DOF lateral position lock (t1, t2)
            Vec3 dv = (b.vel + b.ang_vel.cross(j.r_b)) - (a.vel + a.ang_vel.cross(j.r_a));
            auto solve_dir = [&](const Vec3& dir, Real bias, Real& accum) {
                Real k = directional_effective_mass(a, b, j.r_a, j.r_b, dir);
                if (k <= 1e-18) return;
                Real lambda = -(dv.dot(dir) + bias) / k;
                accum += lambda;
                apply_lin_pair(a, b, j.r_a, j.r_b, dir * lambda);
                dv = (b.vel + b.ang_vel.cross(j.r_b)) - (a.vel + a.ang_vel.cross(j.r_a));
            };
            solve_dir(j.t1_world, j.pos_bias.x, j.accum_linear_impulse.x);
            solve_dir(j.t2_world, j.pos_bias.y, j.accum_linear_impulse.y);

            // 2. 3-DOF rotational lock
            Vec3 dw = b.ang_vel - a.ang_vel;
            Mat3 K_ang = a.inv_inertia_world + b.inv_inertia_world;
            Vec3 lambda_ang = K_ang.solve(-(dw + j.ang_bias));
            j.accum_angular_impulse += lambda_ang;
            apply_ang_pair(a, b, lambda_ang);

            // 3. Linear motor along axis_a_w
            if (j.enable_motor) {
                dv = (b.vel + b.ang_vel.cross(j.r_b)) - (a.vel + a.ang_vel.cross(j.r_a));
                Real v_rel = dv.dot(j.axis_a_w);
                Real lambda_m = (j.motor_target_vel - v_rel) * j.k_motor;
                Real old = j.accum_motor_impulse;
                Real max_imp = j.gamma;
                j.accum_motor_impulse = math::clamp(old + lambda_m, -max_imp, max_imp);
                Real d_imp = j.accum_motor_impulse - old;
                apply_lin_pair(a, b, j.r_a, j.r_b, j.axis_a_w * d_imp);
            }

            // 4. Linear limits along axis_a_w
            if (j.limit_active_low || j.limit_active_high) {
                dv = (b.vel + b.ang_vel.cross(j.r_b)) - (a.vel + a.ang_vel.cross(j.r_a));
                Real v_rel = dv.dot(j.axis_a_w);
                Real lambda_l = -(v_rel + j.limit_bias) * j.k_motor;
                Real old = j.accum_limit_impulse;
                if (j.limit_active_low) {
                    j.accum_limit_impulse = std::max(0.0, old + lambda_l);
                } else {
                    j.accum_limit_impulse = std::min(0.0, old + lambda_l);
                }
                Real d_imp = j.accum_limit_impulse - old;
                apply_lin_pair(a, b, j.r_a, j.r_b, j.axis_a_w * d_imp);
            } else {
                j.accum_limit_impulse = 0.0;
            }
            break;
        }
        case JointType::Gear: {
            Real jv = a.ang_vel.dot(j.axis_a_w) + j.gear_ratio * b.ang_vel.dot(j.axis_b_w);
            Real lambda = -jv * j.k_scalar;
            j.accum_scalar_impulse += lambda;
            if (a.type == BodyType::Dynamic) a.ang_vel += a.inv_inertia_world * (j.axis_a_w * lambda);
            if (b.type == BodyType::Dynamic) b.ang_vel += b.inv_inertia_world * (j.axis_b_w * (j.gear_ratio * lambda));
            break;
        }
    }
}

} // namespace nogravity
