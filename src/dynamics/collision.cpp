#include "nogravity/dynamics/collision.hpp"
#include "nogravity/core/math.hpp"
#include <algorithm>
#include <cmath>

namespace nogravity {

namespace {

bool sphere_sphere(const RigidBody& a, const RigidBody& b, ContactManifold& m) {
    Vec3 d = b.pos - a.pos;
    Real rsum = a.shape.radius + b.shape.radius;
    Real dist_sq = d.length_sq();
    if (dist_sq >= rsum * rsum) return false;
    Real dist = std::sqrt(dist_sq);
    Vec3 n = dist > 1e-12 ? (d / dist) : Vec3{0.0, 1.0, 0.0};
    ContactPoint cp;
    cp.normal = n;
    cp.penetration = rsum - dist;
    cp.position = a.pos + n * (a.shape.radius - 0.5 * cp.penetration);
    m.points.push_back(cp);
    return true;
}

bool sphere_plane(const RigidBody& s, const RigidBody& p, bool flip, ContactManifold& m) {
    Vec3 n = p.quat.rotate(p.shape.plane_normal).normalized();
    Real plane_d = n.dot(p.pos) + p.shape.plane_offset;
    Real dist = n.dot(s.pos) - plane_d;
    if (dist >= s.shape.radius) return false;
    ContactPoint cp;
    cp.penetration = s.shape.radius - dist;
    cp.normal = flip ? n : -n; // normal from A to B
    cp.position = s.pos - n * (s.shape.radius - 0.5 * cp.penetration);
    m.points.push_back(cp);
    return true;
}

bool sphere_box(const RigidBody& s, const RigidBody& b, bool flip, ContactManifold& m) {
    Vec3 rel_local = b.world_to_local(s.pos);
    Vec3 ext = b.shape.half_extents;
    Vec3 closest{
        math::clamp(rel_local.x, -ext.x, ext.x),
        math::clamp(rel_local.y, -ext.y, ext.y),
        math::clamp(rel_local.z, -ext.z, ext.z)
    };
    Vec3 delta = rel_local - closest;
    Real dist_sq = delta.length_sq();

    if (dist_sq >= s.shape.radius * s.shape.radius) return false;

    Vec3 normal_local;
    Real pen;
    if (dist_sq > 1e-18) {
        Real dist = std::sqrt(dist_sq);
        normal_local = delta / dist; // points from box to sphere
        pen = s.shape.radius - dist;
    } else {
        // Sphere center inside box: push out along closest face
        Real dx = ext.x - std::abs(rel_local.x);
        Real dy = ext.y - std::abs(rel_local.y);
        Real dz = ext.z - std::abs(rel_local.z);
        if (dx <= dy && dx <= dz) {
            normal_local = {rel_local.x >= 0 ? 1.0 : -1.0, 0.0, 0.0};
            closest.x = rel_local.x >= 0 ? ext.x : -ext.x;
            pen = s.shape.radius + dx;
        } else if (dy <= dz) {
            normal_local = {0.0, rel_local.y >= 0 ? 1.0 : -1.0, 0.0};
            closest.y = rel_local.y >= 0 ? ext.y : -ext.y;
            pen = s.shape.radius + dy;
        } else {
            normal_local = {0.0, 0.0, rel_local.z >= 0 ? 1.0 : -1.0};
            closest.z = rel_local.z >= 0 ? ext.z : -ext.z;
            pen = s.shape.radius + dz;
        }
    }

    Vec3 n_world = b.quat.rotate(normal_local); // from box to sphere
    ContactPoint cp;
    cp.normal = flip ? n_world : -n_world; // from A to B
    cp.penetration = pen;
    cp.position = b.local_to_world(closest);
    m.points.push_back(cp);
    return true;
}

bool sphere_capsule(const RigidBody& s, const RigidBody& c, bool flip, ContactManifold& m) {
    Vec3 axis = c.quat.rotate({0.0, 0.5 * c.shape.height, 0.0});
    Vec3 a = c.pos - axis;
    Vec3 b = c.pos + axis;
    Real t = 0.0;
    Vec3 closest = math::closest_point_segment(s.pos, a, b, t);
    Vec3 d = s.pos - closest; // from capsule to sphere
    Real rsum = s.shape.radius + c.shape.radius;
    Real dist_sq = d.length_sq();
    if (dist_sq >= rsum * rsum) return false;
    Real dist = std::sqrt(dist_sq);
    Vec3 n_c_to_s = dist > 1e-12 ? (d / dist) : Vec3{0.0, 1.0, 0.0};
    ContactPoint cp;
    cp.penetration = rsum - dist;
    cp.normal = flip ? n_c_to_s : -n_c_to_s;
    cp.position = closest + n_c_to_s * (c.shape.radius - 0.5 * cp.penetration);
    m.points.push_back(cp);
    return true;
}

bool capsule_plane(const RigidBody& c, const RigidBody& p, bool flip, ContactManifold& m) {
    Vec3 n = p.quat.rotate(p.shape.plane_normal).normalized();
    Real plane_d = n.dot(p.pos) + p.shape.plane_offset;
    Vec3 axis = c.quat.rotate({0.0, 0.5 * c.shape.height, 0.0});
    Vec3 ends[2] = {c.pos - axis, c.pos + axis};
    for (int i = 0; i < 2; ++i) {
        Real dist = n.dot(ends[i]) - plane_d;
        if (dist < c.shape.radius) {
            ContactPoint cp;
            cp.penetration = c.shape.radius - dist;
            cp.normal = flip ? n : -n;
            cp.position = ends[i] - n * (c.shape.radius - 0.5 * cp.penetration);
            m.points.push_back(cp);
        }
    }
    return !m.points.empty();
}

bool capsule_capsule(const RigidBody& a, const RigidBody& b, ContactManifold& m) {
    Vec3 ax_a = a.quat.rotate({0.0, 0.5 * a.shape.height, 0.0});
    Vec3 ax_b = b.quat.rotate({0.0, 0.5 * b.shape.height, 0.0});
    Real s = 0.0, t = 0.0;
    Vec3 c1, c2;
    math::closest_points_segments(a.pos - ax_a, a.pos + ax_a, b.pos - ax_b, b.pos + ax_b, s, t, c1, c2);
    Vec3 d = c2 - c1;
    Real rsum = a.shape.radius + b.shape.radius;
    Real dist_sq = d.length_sq();
    if (dist_sq >= rsum * rsum) return false;
    Real dist = std::sqrt(dist_sq);
    Vec3 n = dist > 1e-12 ? (d / dist) : Vec3{0.0, 1.0, 0.0};
    ContactPoint cp;
    cp.normal = n;
    cp.penetration = rsum - dist;
    cp.position = c1 + n * (a.shape.radius - 0.5 * cp.penetration);
    m.points.push_back(cp);
    return true;
}

bool capsule_box(const RigidBody& c, const RigidBody& b, bool flip, ContactManifold& m) {
    Vec3 ax = c.quat.rotate({0.0, 0.5 * c.shape.height, 0.0});
    Vec3 p0 = b.world_to_local(c.pos - ax);
    Vec3 p1 = b.world_to_local(c.pos + ax);
    Vec3 ext = b.shape.half_extents;

    // Sample segment & find closest point to box (refine by golden section / discrete + local Newton)
    Real best_t = 0.5;
    Real best_dist_sq = 1e30;
    constexpr int kSamples = 8;
    for (int i = 0; i <= kSamples; ++i) {
        Real t = static_cast<Real>(i) / kSamples;
        Vec3 pt = p0 + (p1 - p0) * t;
        Vec3 cl{
            math::clamp(pt.x, -ext.x, ext.x),
            math::clamp(pt.y, -ext.y, ext.y),
            math::clamp(pt.z, -ext.z, ext.z)
        };
        Real d2 = (pt - cl).length_sq();
        if (d2 < best_dist_sq) {
            best_dist_sq = d2;
            best_t = t;
        }
    }
    // Refine locally
    Real lo = std::max(0.0, best_t - 1.0 / kSamples);
    Real hi = std::min(1.0, best_t + 1.0 / kSamples);
    for (int iter = 0; iter < 8; ++iter) {
        Real m1 = lo + (hi - lo) / 3.0;
        Real m2 = hi - (hi - lo) / 3.0;
        auto eval = [&](Real t) {
            Vec3 pt = p0 + (p1 - p0) * t;
            Vec3 cl{math::clamp(pt.x, -ext.x, ext.x), math::clamp(pt.y, -ext.y, ext.y), math::clamp(pt.z, -ext.z, ext.z)};
            return (pt - cl).length_sq();
        };
        if (eval(m1) < eval(m2)) hi = m2; else lo = m1;
    }
    Real t = 0.5 * (lo + hi);
    Vec3 pt = p0 + (p1 - p0) * t;
    Vec3 cl{
        math::clamp(pt.x, -ext.x, ext.x),
        math::clamp(pt.y, -ext.y, ext.y),
        math::clamp(pt.z, -ext.z, ext.z)
    };
    Vec3 delta = pt - cl;
    Real dist_sq = delta.length_sq();
    if (dist_sq >= c.shape.radius * c.shape.radius) return false;

    Vec3 n_local;
    Real pen;
    if (dist_sq > 1e-18) {
        Real dist = std::sqrt(dist_sq);
        n_local = delta / dist;
        pen = c.shape.radius - dist;
    } else {
        Real dx = ext.x - std::abs(pt.x);
        Real dy = ext.y - std::abs(pt.y);
        Real dz = ext.z - std::abs(pt.z);
        if (dx <= dy && dx <= dz) {
            n_local = {pt.x >= 0 ? 1.0 : -1.0, 0, 0};
            pen = c.shape.radius + dx;
        } else if (dy <= dz) {
            n_local = {0, pt.y >= 0 ? 1.0 : -1.0, 0};
            pen = c.shape.radius + dy;
        } else {
            n_local = {0, 0, pt.z >= 0 ? 1.0 : -1.0};
            pen = c.shape.radius + dz;
        }
    }
    Vec3 n_world = b.quat.rotate(n_local); // from box to capsule
    ContactPoint cp;
    cp.normal = flip ? n_world : -n_world;
    cp.penetration = pen;
    cp.position = b.local_to_world(cl);
    m.points.push_back(cp);
    return true;
}

bool box_plane(const RigidBody& b, const RigidBody& p, bool flip, ContactManifold& m) {
    Vec3 n = p.quat.rotate(p.shape.plane_normal).normalized();
    Real plane_d = n.dot(p.pos) + p.shape.plane_offset;
    Mat3 R = b.quat.to_mat3();
    Vec3 e = b.shape.half_extents;

    for (int sx : {-1, 1}) {
        for (int sy : {-1, 1}) {
            for (int sz : {-1, 1}) {
                Vec3 corner_local{sx * e.x, sy * e.y, sz * e.z};
                Vec3 corner_world = b.pos + R * corner_local;
                Real dist = n.dot(corner_world) - plane_d;
                if (dist < 0.0) {
                    ContactPoint cp;
                    cp.penetration = -dist;
                    cp.normal = flip ? n : -n;
                    cp.position = corner_world - n * (0.5 * dist);
                    m.points.push_back(cp);
                }
            }
        }
    }
    return !m.points.empty();
}

// Clip polygon against a plane (n . x <= d)
std::vector<Vec3> clip_poly_plane(const std::vector<Vec3>& poly, const Vec3& n, Real d) {
    std::vector<Vec3> out;
    if (poly.empty()) return out;
    for (std::size_t i = 0; i < poly.size(); ++i) {
        const Vec3& a = poly[i];
        const Vec3& b = poly[(i + 1) % poly.size()];
        Real da = n.dot(a) - d;
        Real db = n.dot(b) - d;
        bool in_a = da <= 1e-9;
        bool in_b = db <= 1e-9;
        if (in_a && in_b) {
            out.push_back(b);
        } else if (in_a && !in_b) {
            Real t = da / (da - db);
            out.push_back(a + (b - a) * t);
        } else if (!in_a && in_b) {
            Real t = da / (da - db);
            out.push_back(a + (b - a) * t);
            out.push_back(b);
        }
    }
    return out;
}

bool box_box(const RigidBody& a, const RigidBody& b, ContactManifold& m) {
    Mat3 Ra = a.quat.to_mat3();
    Mat3 Rb = b.quat.to_mat3();
    Vec3 ea = a.shape.half_extents;
    Vec3 eb = b.shape.half_extents;
    Vec3 t_vec = b.pos - a.pos;

    Vec3 axesA[3] = {Ra.col(0), Ra.col(1), Ra.col(2)};
    Vec3 axesB[3] = {Rb.col(0), Rb.col(1), Rb.col(2)};

    Real min_pen = 1e30;
    Vec3 best_axis{0, 1, 0};
    int best_type = -1; // 0-2: face A, 3-5: face B, 6-14: edge-edge
    int best_idx = 0;

    auto project_box = [](const Vec3 axes[3], const Vec3& ext, const Vec3& axis) -> Real {
        return std::abs(axis.dot(axes[0])) * ext.x +
               std::abs(axis.dot(axes[1])) * ext.y +
               std::abs(axis.dot(axes[2])) * ext.z;
    };

    auto test_axis = [&](const Vec3& raw_axis, int type, int idx, Real bias = 1.0) -> bool {
        Real len_sq = raw_axis.length_sq();
        if (len_sq < 1e-12) return true; // parallel edges
        Vec3 axis = raw_axis / std::sqrt(len_sq);
        Real dist = std::abs(t_vec.dot(axis));
        Real ra = project_box(axesA, ea, axis);
        Real rb = project_box(axesB, eb, axis);
        Real pen = ra + rb - dist;
        if (pen < 0.0) return false;
        if (pen * bias < min_pen) {
            min_pen = pen;
            best_axis = (t_vec.dot(axis) >= 0.0) ? axis : -axis; // points from A to B
            best_type = type;
            best_idx = idx;
        }
        return true;
    };

    for (int i = 0; i < 3; ++i) {
        if (!test_axis(axesA[i], 0, i, 1.0)) return false;
    }
    for (int i = 0; i < 3; ++i) {
        if (!test_axis(axesB[i], 1, i, 1.0)) return false;
    }
    // Prefer face contacts slightly over edge-edge to avoid jitter on flat stacks
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            if (!test_axis(axesA[i].cross(axesB[j]), 2, i * 3 + j, 1.02)) return false;
        }
    }

    if (best_type == 2) {
        // Edge-edge contact
        int i = best_idx / 3;
        int j = best_idx % 3;
        Vec3 pa = a.pos;
        for (int k = 0; k < 3; ++k) {
            if (k != i) pa += axesA[k] * ((best_axis.dot(axesA[k]) > 0.0 ? 1.0 : -1.0) * ea[k]);
        }
        Vec3 pb = b.pos;
        for (int k = 0; k < 3; ++k) {
            if (k != j) pb += axesB[k] * ((best_axis.dot(axesB[k]) < 0.0 ? 1.0 : -1.0) * eb[k]);
        }
        Real s = 0, t = 0;
        Vec3 c1, c2;
        math::closest_points_segments(
            pa - axesA[i] * ea[i], pa + axesA[i] * ea[i],
            pb - axesB[j] * eb[j], pb + axesB[j] * eb[j],
            s, t, c1, c2);
        ContactPoint cp;
        cp.normal = best_axis;
        cp.penetration = min_pen;
        cp.position = 0.5 * (c1 + c2);
        m.points.push_back(cp);
        return true;
    }

    // Face-face clipping
    bool ref_is_A = (best_type == 0);
    const RigidBody& ref_body = ref_is_A ? a : b;
    const RigidBody& inc_body = ref_is_A ? b : a;
    const Vec3* ref_axes = ref_is_A ? axesA : axesB;
    const Vec3* inc_axes = ref_is_A ? axesB : axesA;
    const Vec3& ref_ext = ref_is_A ? ea : eb;
    const Vec3& inc_ext = ref_is_A ? eb : ea;

    // Outward normal of reference face pointing toward incident box
    Vec3 ref_normal = ref_is_A ? best_axis : -best_axis;
    int ref_axis = best_idx;

    // Find most anti-parallel incident face
    int inc_axis = 0;
    Real min_dot = 1e30;
    for (int k = 0; k < 3; ++k) {
        Real d = ref_normal.dot(inc_axes[k]);
        if (d < min_dot) { min_dot = d; inc_axis = k; }
        if (-d < min_dot) { min_dot = -d; inc_axis = k; }
    }
    Real inc_sign = (ref_normal.dot(inc_axes[inc_axis]) > 0.0) ? -1.0 : 1.0;
    Vec3 inc_center = inc_body.pos + inc_axes[inc_axis] * (inc_sign * inc_ext[inc_axis]);

    int u = (inc_axis + 1) % 3;
    int v = (inc_axis + 2) % 3;
    Vec3 du = inc_axes[u] * inc_ext[u];
    Vec3 dv = inc_axes[v] * inc_ext[v];
    std::vector<Vec3> poly = {
        inc_center - du - dv,
        inc_center + du - dv,
        inc_center + du + dv,
        inc_center - du + dv
    };

    // Clip against 4 side planes of reference face
    Vec3 ref_face_center = ref_body.pos + ref_normal * ref_ext[ref_axis];
    for (int k = 0; k < 3; ++k) {
        if (k == ref_axis) continue;
        Real ext_k = ref_ext[k];
        poly = clip_poly_plane(poly, ref_axes[k], ref_axes[k].dot(ref_face_center) + ext_k);
        poly = clip_poly_plane(poly, -ref_axes[k], -ref_axes[k].dot(ref_face_center) + ext_k);
        if (poly.empty()) break;
    }

    Real ref_plane_d = ref_normal.dot(ref_face_center);
    for (const Vec3& pt : poly) {
        Real pen = ref_plane_d - ref_normal.dot(pt);
        if (pen >= -1e-6) {
            ContactPoint cp;
            cp.normal = best_axis; // A to B
            cp.penetration = std::max(0.0, pen);
            cp.position = pt + ref_normal * (0.5 * cp.penetration);
            m.points.push_back(cp);
        }
    }
    if (m.points.empty()) {
        ContactPoint cp;
        cp.normal = best_axis;
        cp.penetration = min_pen;
        cp.position = 0.5 * (a.pos + b.pos);
        m.points.push_back(cp);
    }
    return true;
}

} // namespace

bool collide_pair(const RigidBody& a, const RigidBody& b, ContactManifold& manifold) {
    if (a.type != BodyType::Dynamic && b.type != BodyType::Dynamic) return false;
    if ((a.collision_layer & b.collision_mask) == 0 || (b.collision_layer & a.collision_mask) == 0) return false;
    if (a.shape.type == ShapeType::None || b.shape.type == ShapeType::None) return false;

    manifold.body_a = a.id;
    manifold.body_b = b.id;
    manifold.restitution = std::max(a.restitution, b.restitution);
    manifold.friction = std::sqrt(std::max(0.0, a.friction * b.friction));
    manifold.points.clear();

    ShapeType ta = a.shape.type;
    ShapeType tb = b.shape.type;

    if (ta == ShapeType::Sphere && tb == ShapeType::Sphere) return sphere_sphere(a, b, manifold);
    if (ta == ShapeType::Sphere && tb == ShapeType::Plane) return sphere_plane(a, b, false, manifold);
    if (ta == ShapeType::Plane && tb == ShapeType::Sphere) return sphere_plane(b, a, true, manifold);
    if (ta == ShapeType::Sphere && tb == ShapeType::Box) return sphere_box(a, b, false, manifold);
    if (ta == ShapeType::Box && tb == ShapeType::Sphere) return sphere_box(b, a, true, manifold);
    if (ta == ShapeType::Sphere && tb == ShapeType::Capsule) return sphere_capsule(a, b, false, manifold);
    if (ta == ShapeType::Capsule && tb == ShapeType::Sphere) return sphere_capsule(b, a, true, manifold);
    if (ta == ShapeType::Box && tb == ShapeType::Plane) return box_plane(a, b, false, manifold);
    if (ta == ShapeType::Plane && tb == ShapeType::Box) return box_plane(b, a, true, manifold);
    if (ta == ShapeType::Box && tb == ShapeType::Box) return box_box(a, b, manifold);
    if (ta == ShapeType::Capsule && tb == ShapeType::Plane) return capsule_plane(a, b, false, manifold);
    if (ta == ShapeType::Plane && tb == ShapeType::Capsule) return capsule_plane(b, a, true, manifold);
    if (ta == ShapeType::Capsule && tb == ShapeType::Capsule) return capsule_capsule(a, b, manifold);
    if (ta == ShapeType::Capsule && tb == ShapeType::Box) return capsule_box(a, b, false, manifold);
    if (ta == ShapeType::Box && tb == ShapeType::Capsule) return capsule_box(b, a, true, manifold);
    return false;
}

void detect_collisions(const std::vector<RigidBody>& bodies, std::vector<ContactManifold>& out_manifolds) {
    out_manifolds.clear();
    const std::size_t n = bodies.size();
    if (n < 2) return;

    struct Entry {
        std::size_t idx;
        AABB box;
    };
    std::vector<Entry> finite_entries;
    std::vector<std::size_t> infinite_planes;
    finite_entries.reserve(n);

    for (std::size_t i = 0; i < n; ++i) {
        if (bodies[i].shape.type == ShapeType::None) continue;
        if (bodies[i].shape.type == ShapeType::Plane) {
            infinite_planes.push_back(i);
        } else {
            finite_entries.push_back({i, bodies[i].compute_aabb()});
        }
    }

    std::sort(finite_entries.begin(), finite_entries.end(), [](const Entry& a, const Entry& b) {
        return a.box.min.x < b.box.min.x;
    });

    ContactManifold m;
    // Sweep and prune for finite shapes
    for (std::size_t i = 0; i < finite_entries.size(); ++i) {
        const auto& ea = finite_entries[i];
        const RigidBody& ba = bodies[ea.idx];
        for (std::size_t j = i + 1; j < finite_entries.size(); ++j) {
            const auto& eb = finite_entries[j];
            if (eb.box.min.x > ea.box.max.x) break;
            if (!ea.box.overlaps(eb.box)) continue;
            const RigidBody& bb = bodies[eb.idx];
            if (collide_pair(ba, bb, m)) {
                out_manifolds.push_back(std::move(m));
                m = ContactManifold{};
            }
        }
        // Check against planes
        for (std::size_t pidx : infinite_planes) {
            const RigidBody& bp = bodies[pidx];
            if (collide_pair(ba, bp, m)) {
                out_manifolds.push_back(std::move(m));
                m = ContactManifold{};
            }
        }
    }
}

} // namespace nogravity
