#pragma once

#include "nogravity/dynamics/rigid_body.hpp"
#include <cstdint>
#include <vector>

namespace nogravity {

struct ContactPoint {
    Vec3 position;     // World space contact position
    Vec3 normal;       // Unit normal from A to B
    Real penetration;  // Positive when overlapping
    Real normal_impulse = 0.0;
    Real tangent_impulse_1 = 0.0;
    Real tangent_impulse_2 = 0.0;
};

struct ContactManifold {
    std::uint32_t body_a = 0;
    std::uint32_t body_b = 0;
    Real restitution = 0.2;
    Real friction = 0.5;
    std::vector<ContactPoint> points;
};

void detect_collisions(const std::vector<RigidBody>& bodies, std::vector<ContactManifold>& out_manifolds);
bool collide_pair(const RigidBody& a, const RigidBody& b, ContactManifold& manifold);

} // namespace nogravity
