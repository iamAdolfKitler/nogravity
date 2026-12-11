#include "nogravity/nogravity_c.h"
#include "nogravity/nogravity.hpp"
#include <algorithm>
#include <cmath>

struct NoGravityWorld { nogravity::PhysicsWorld impl; };
struct NoGravityAero2D { nogravity::AeroTunnel2D impl; };
struct NoGravityAero3D { nogravity::AeroTunnel3D impl; };
struct NoGravityFluid2D { nogravity::Fluid2D impl; };
struct NoGravityEngine { nogravity::EngineSimulator impl; };

extern "C" {

NoGravityWorld* nogravity_world_create(void) { return new NoGravityWorld{}; }
void nogravity_world_destroy(NoGravityWorld* w) { delete w; }

void nogravity_world_set_gravity(NoGravityWorld* w, double gx, double gy, double gz) {
    if (w) w->impl.gravity = {gx, gy, gz};
}

void nogravity_world_set_solver(NoGravityWorld* w, int substeps, int velocity_iters) {
    if (w) {
        w->impl.settings.substeps = std::max(1, substeps);
        w->impl.settings.velocity_iterations = std::max(1, velocity_iters);
    }
}

void nogravity_world_step(NoGravityWorld* w, double dt) {
    if (w) w->impl.step(dt);
}

uint32_t nogravity_world_add_sphere(NoGravityWorld* w, double x, double y, double z, double r, double mass, int body_type) {
    if (!w) return 0;
    return w->impl.add_sphere({x, y, z}, r, mass, static_cast<nogravity::BodyType>(body_type));
}

uint32_t nogravity_world_add_box(NoGravityWorld* w, double x, double y, double z, double hx, double hy, double hz, double mass, int body_type) {
    if (!w) return 0;
    return w->impl.add_box({x, y, z}, {hx, hy, hz}, mass, static_cast<nogravity::BodyType>(body_type));
}

uint32_t nogravity_world_add_plane(NoGravityWorld* w, double nx, double ny, double nz, double offset) {
    if (!w) return 0;
    return w->impl.add_plane({nx, ny, nz}, offset);
}

uint32_t nogravity_world_add_hinge(NoGravityWorld* w, uint32_t a, uint32_t b, NoGravityVec3 anchor, NoGravityVec3 axis) {
    if (!w) return 0;
    return w->impl.add_hinge_joint(a, b, {anchor.x, anchor.y, anchor.z}, {axis.x, axis.y, axis.z});
}

uint32_t nogravity_world_add_slider(NoGravityWorld* w, uint32_t a, uint32_t b, NoGravityVec3 anchor, NoGravityVec3 axis) {
    if (!w) return 0;
    return w->impl.add_slider_joint(a, b, {anchor.x, anchor.y, anchor.z}, {axis.x, axis.y, axis.z});
}

uint32_t nogravity_world_add_distance_joint(NoGravityWorld* w, uint32_t a, uint32_t b, NoGravityVec3 local_a, NoGravityVec3 local_b, double rest_len) {
    if (!w) return 0;
    return w->impl.add_distance_joint(a, b, {local_a.x, local_a.y, local_a.z}, {local_b.x, local_b.y, local_b.z}, rest_len);
}

uint32_t nogravity_world_add_gear(NoGravityWorld* w, uint32_t a, uint32_t b, NoGravityVec3 axis_a, NoGravityVec3 axis_b, double ratio) {
    if (!w) return 0;
    return w->impl.add_gear_joint(a, b, {axis_a.x, axis_a.y, axis_a.z}, {axis_b.x, axis_b.y, axis_b.z}, ratio);
}

void nogravity_body_get_pose(const NoGravityWorld* w, uint32_t id, NoGravityVec3* out_pos, NoGravityQuat* out_quat) {
    if (!w) return;
    const auto* b = w->impl.get_body(id);
    if (!b) return;
    if (out_pos) *out_pos = {b->pos.x, b->pos.y, b->pos.z};
    if (out_quat) *out_quat = {b->quat.w, b->quat.x, b->quat.y, b->quat.z};
}

void nogravity_body_get_velocity(const NoGravityWorld* w, uint32_t id, NoGravityVec3* out_vel, NoGravityVec3* out_ang_vel) {
    if (!w) return;
    const auto* b = w->impl.get_body(id);
    if (!b) return;
    if (out_vel) *out_vel = {b->vel.x, b->vel.y, b->vel.z};
    if (out_ang_vel) *out_ang_vel = {b->ang_vel.x, b->ang_vel.y, b->ang_vel.z};
}

void nogravity_body_apply_force(NoGravityWorld* w, uint32_t id, double fx, double fy, double fz) {
    if (!w) return;
    if (auto* b = w->impl.get_body(id)) b->apply_force({fx, fy, fz});
}

void nogravity_body_apply_torque(NoGravityWorld* w, uint32_t id, double tx, double ty, double tz) {
    if (!w) return;
    if (auto* b = w->impl.get_body(id)) b->apply_torque({tx, ty, tz});
}

void nogravity_joint_set_motor(NoGravityWorld* w, uint32_t joint_id, int enable, double target_vel, double max_force) {
    if (!w) return;
    if (auto* j = w->impl.get_joint(joint_id)) {
        j->enable_motor = (enable != 0);
        j->motor_target_vel = target_vel;
        j->motor_max_force = max_force;
    }
}

NoGravityAero2D* nogravity_aero2d_create(double length_m, double height_m, int nx, int ny, double wind_speed_ms, int moving_ground) {
    nogravity::WindTunnelConfig2D cfg;
    cfg.length_m = length_m;
    cfg.height_m = height_m;
    cfg.nx = nx;
    cfg.ny = ny;
    cfg.wind_speed_ms = wind_speed_ms;
    cfg.moving_ground = (moving_ground != 0);
    return new NoGravityAero2D{nogravity::AeroTunnel2D(cfg)};
}

void nogravity_aero2d_destroy(NoGravityAero2D* t) { delete t; }

void nogravity_aero2d_add_car(NoGravityAero2D* t, int style, double x_front_m, double length_m, double height_m, double clearance_m, double ahmed_slant_deg) {
    if (t) t->impl.add_car_profile(static_cast<nogravity::CarBodyStyle>(style), x_front_m, length_m, height_m, clearance_m, ahmed_slant_deg);
}

void nogravity_aero2d_finalize(NoGravityAero2D* t) {
    if (t) t->impl.finalize_geometry();
}

void nogravity_aero2d_step_seconds(NoGravityAero2D* t, double dt) {
    if (t) t->impl.step_seconds(dt);
}

void nogravity_aero2d_step_lattice(NoGravityAero2D* t, int steps) {
    if (t) t->impl.step_lattice(steps);
}

int nogravity_aero2d_telemetry(const NoGravityAero2D* t, NoGravityAeroTelemetry2D* out_tel) {
    if (!t || !out_tel) return 0;
    auto m = t->impl.telemetry();
    *out_tel = {m.physical_time_s, m.reynolds_number, m.dynamic_pressure_pa, m.drag_n_per_m, m.lift_n_per_m, m.cd, m.cl, m.max_speed_ms};
    return 1;
}

void nogravity_aero2d_sample_velocity(const NoGravityAero2D* t, double x_m, double y_m, double* out_ux, double* out_uy) {
    if (!t) return;
    auto v = t->impl.velocity_ms(x_m, y_m);
    if (out_ux) *out_ux = v.x;
    if (out_uy) *out_uy = v.y;
}

double nogravity_aero2d_sample_cp(const NoGravityAero2D* t, double x_m, double y_m) {
    return t ? t->impl.pressure_coeff(x_m, y_m) : 0.0;
}

int nogravity_aero2d_copy_speed_field(const NoGravityAero2D* t, float* out_buf, size_t max_floats) {
    if (!t || !out_buf) return 0;
    const auto& lbm = t->impl.solver();
    size_t total = static_cast<size_t>(lbm.nx()) * lbm.ny();
    if (max_floats < total) return 0;
    double scale = t->impl.config().wind_speed_ms / t->impl.config().u_lattice;
    for (int y = 0; y < lbm.ny(); ++y) {
        for (int x = 0; x < lbm.nx(); ++x) {
            out_buf[static_cast<size_t>(y) * lbm.nx() + x] = static_cast<float>(lbm.speed(x, y) * scale);
        }
    }
    return static_cast<int>(total);
}

int nogravity_aero2d_export_vtk(const NoGravityAero2D* t, const char* path) {
    return (t && path && t->impl.export_vtk(path)) ? 1 : 0;
}

int nogravity_aero2d_export_ppm(const NoGravityAero2D* t, const char* path, int mode) {
    return (t && path && t->impl.export_ppm(path, mode)) ? 1 : 0;
}

NoGravityAero3D* nogravity_aero3d_create(double length_m, double height_m, double width_m, int nx, int ny, int nz, double wind_speed_ms, int moving_ground) {
    nogravity::WindTunnelConfig3D cfg;
    cfg.length_m = length_m;
    cfg.height_m = height_m;
    cfg.width_m = width_m;
    cfg.nx = nx;
    cfg.ny = ny;
    cfg.nz = nz;
    cfg.wind_speed_ms = wind_speed_ms;
    cfg.moving_ground = (moving_ground != 0);
    return new NoGravityAero3D{nogravity::AeroTunnel3D(cfg)};
}

void nogravity_aero3d_destroy(NoGravityAero3D* t) { delete t; }

void nogravity_aero3d_add_car(NoGravityAero3D* t, int style, double x_front_m, double length_m, double width_m, double height_m, double clearance_m) {
    if (t) t->impl.add_car_sdf(static_cast<nogravity::CarBodyStyle>(style), x_front_m, length_m, width_m, height_m, clearance_m);
}

int nogravity_aero3d_load_stl(NoGravityAero3D* t, const char* stl_path, double x_front_m, double clearance_m, double target_length_m) {
    if (!t || !stl_path) return 0;
    nogravity::TriangleMesh mesh;
    if (!mesh.load_stl(stl_path)) return 0;
    nogravity::AABB box = mesh.compute_aabb();
    double cur_len = std::max(1e-6, box.max.x - box.min.x);
    if (target_length_m > 0.0) mesh.scale(target_length_m / cur_len);
    box = mesh.compute_aabb();
    nogravity::Vec3 c = box.center();
    double z_mid = 0.5 * t->impl.config().width_m;
    mesh.translate({x_front_m - box.min.x, clearance_m - box.min.y, z_mid - c.z});
    t->impl.voxelize_mesh(mesh);
    return 1;
}

void nogravity_aero3d_finalize(NoGravityAero3D* t) {
    if (t) t->impl.finalize_geometry();
}

void nogravity_aero3d_step_seconds(NoGravityAero3D* t, double dt) {
    if (t) t->impl.step_seconds(dt);
}

void nogravity_aero3d_step_lattice(NoGravityAero3D* t, int steps) {
    if (t) t->impl.step_lattice(steps);
}

int nogravity_aero3d_telemetry(const NoGravityAero3D* t, NoGravityAeroTelemetry3D* out_tel) {
    if (!t || !out_tel) return 0;
    auto m = t->impl.telemetry();
    *out_tel = {m.physical_time_s, m.reynolds_number, m.dynamic_pressure_pa,
                m.force_n.x, m.force_n.y, m.force_n.z, m.cd, m.cl, m.cs, m.frontal_area_m2};
    return 1;
}

int nogravity_aero3d_export_vtk(const NoGravityAero3D* t, const char* path) {
    return (t && path && t->impl.export_vtk(path)) ? 1 : 0;
}

NoGravityFluid2D* nogravity_fluid2d_create(int nx, int ny, double dx_m, double inlet_velocity, int boundary_mode) {
    nogravity::FluidConfig2D cfg;
    cfg.nx = nx;
    cfg.ny = ny;
    cfg.dx = dx_m;
    cfg.inlet_velocity = inlet_velocity;
    cfg.boundary_mode = static_cast<nogravity::DomainBoundaryMode>(boundary_mode);
    return new NoGravityFluid2D{nogravity::Fluid2D(cfg)};
}

void nogravity_fluid2d_destroy(NoGravityFluid2D* f) { delete f; }

void nogravity_fluid2d_set_solid_circle(NoGravityFluid2D* f, double wx, double wy, double r_m) {
    if (f) f->impl.set_solid_circle(wx, wy, r_m);
}

void nogravity_fluid2d_add_dye(NoGravityFluid2D* f, double wx, double wy, double r_m, double amount) {
    if (f) f->impl.add_dye(wx, wy, r_m, amount);
}

void nogravity_fluid2d_step(NoGravityFluid2D* f, double dt) {
    if (f) f->impl.step(dt);
}

void nogravity_fluid2d_sample_velocity(const NoGravityFluid2D* f, double wx, double wy, double* out_ux, double* out_uy) {
    if (!f) return;
    auto v = f->impl.sample_velocity(wx, wy);
    if (out_ux) *out_ux = v.x;
    if (out_uy) *out_uy = v.y;
}

NoGravityEngine* nogravity_engine_create(int num_cylinders, double bore_m, double stroke_m, double conrod_m, double compression_ratio) {
    nogravity::EngineSpec spec;
    spec.num_cylinders = std::max(1, num_cylinders);
    spec.bore_m = bore_m;
    spec.stroke_m = stroke_m;
    spec.conrod_length_m = conrod_m;
    spec.compression_ratio = compression_ratio;
    if (num_cylinders == 1) spec.crank_phase_deg = {0.0};
    else if (num_cylinders == 2) spec.crank_phase_deg = {0.0, 360.0};
    else if (num_cylinders == 4) spec.crank_phase_deg = {0.0, 540.0, 180.0, 360.0};
    else {
        spec.crank_phase_deg.resize(static_cast<size_t>(num_cylinders));
        for (int i = 0; i < num_cylinders; ++i) spec.crank_phase_deg[static_cast<size_t>(i)] = (720.0 * i) / num_cylinders;
    }
    return new NoGravityEngine{nogravity::EngineSimulator(spec)};
}

void nogravity_engine_destroy(NoGravityEngine* e) { delete e; }
void nogravity_engine_reset(NoGravityEngine* e, double initial_rpm) { if (e) e->impl.reset(initial_rpm); }

void nogravity_engine_step(NoGravityEngine* e, double dt, double throttle, double spark_advance_deg, double load_torque_nm, double starter_torque_nm) {
    if (!e) return;
    nogravity::EngineControls ctrl;
    ctrl.throttle = throttle;
    ctrl.spark_advance_deg = spark_advance_deg;
    ctrl.load_torque_nm = load_torque_nm;
    ctrl.starter_torque_nm = starter_torque_nm;
    e->impl.step(dt, ctrl);
}

int nogravity_engine_telemetry(const NoGravityEngine* e, NoGravityEngineTelemetry* out_tel) {
    if (!e || !out_tel) return 0;
    auto t = e->impl.telemetry();
    *out_tel = {t.time_s, t.rpm, t.crank_angle_deg, t.intake_manifold_pressure_pa,
                t.indicated_torque_nm, t.friction_torque_nm, t.brake_torque_nm,
                t.brake_power_kw, t.fuel_flow_kg_s};
    return 1;
}

int nogravity_engine_cylinder_telemetry(const NoGravityEngine* e, int cyl_index, NoGravityCylinderTelemetry* out_cyl) {
    if (!e || !out_cyl) return 0;
    const auto& cyls = e->impl.cylinders();
    if (cyl_index < 0 || static_cast<size_t>(cyl_index) >= cyls.size()) return 0;
    const auto& c = cyls[static_cast<size_t>(cyl_index)];
    *out_cyl = {c.cycle_angle_deg, c.volume_m3, c.pressure_pa, c.temperature_k,
                c.piston_pos_m, c.piston_vel_ms, c.gas_torque_nm, c.intake_lift_norm, c.exhaust_lift_norm};
    return 1;
}

} // extern "C"
