#ifndef NOGRAVITY_C_H
#define NOGRAVITY_C_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(_WIN32)
  #ifdef NOGRAVITY_BUILDING_DLL
    #define NOGRAVITY_API __declspec(dllexport)
  #else
    #define NOGRAVITY_API __declspec(dllimport)
  #endif
#else
  #define NOGRAVITY_API __attribute__((visibility("default")))
#endif

typedef struct NoGravityWorld NoGravityWorld;
typedef struct NoGravityAero2D NoGravityAero2D;
typedef struct NoGravityAero3D NoGravityAero3D;
typedef struct NoGravityFluid2D NoGravityFluid2D;
typedef struct NoGravityEngine NoGravityEngine;

typedef struct { double x, y, z; } NoGravityVec3;
typedef struct { double w, x, y, z; } NoGravityQuat;

// -----------------------------------------------------------------------------
// Rigid-Body & Multibody Dynamics World
// -----------------------------------------------------------------------------
NOGRAVITY_API NoGravityWorld* nogravity_world_create(void);
NOGRAVITY_API void nogravity_world_destroy(NoGravityWorld* w);
NOGRAVITY_API void nogravity_world_set_gravity(NoGravityWorld* w, double gx, double gy, double gz);
NOGRAVITY_API void nogravity_world_set_solver(NoGravityWorld* w, int substeps, int velocity_iters);
NOGRAVITY_API void nogravity_world_step(NoGravityWorld* w, double dt);

NOGRAVITY_API uint32_t nogravity_world_add_sphere(NoGravityWorld* w, double x, double y, double z, double r, double mass, int body_type);
NOGRAVITY_API uint32_t nogravity_world_add_box(NoGravityWorld* w, double x, double y, double z, double hx, double hy, double hz, double mass, int body_type);
NOGRAVITY_API uint32_t nogravity_world_add_plane(NoGravityWorld* w, double nx, double ny, double nz, double offset);

NOGRAVITY_API uint32_t nogravity_world_add_hinge(NoGravityWorld* w, uint32_t a, uint32_t b, NoGravityVec3 anchor, NoGravityVec3 axis);
NOGRAVITY_API uint32_t nogravity_world_add_slider(NoGravityWorld* w, uint32_t a, uint32_t b, NoGravityVec3 anchor, NoGravityVec3 axis);
NOGRAVITY_API uint32_t nogravity_world_add_distance_joint(NoGravityWorld* w, uint32_t a, uint32_t b, NoGravityVec3 local_a, NoGravityVec3 local_b, double rest_len);
NOGRAVITY_API uint32_t nogravity_world_add_gear(NoGravityWorld* w, uint32_t a, uint32_t b, NoGravityVec3 axis_a, NoGravityVec3 axis_b, double ratio);

NOGRAVITY_API void nogravity_body_get_pose(const NoGravityWorld* w, uint32_t id, NoGravityVec3* out_pos, NoGravityQuat* out_quat);
NOGRAVITY_API void nogravity_body_get_velocity(const NoGravityWorld* w, uint32_t id, NoGravityVec3* out_vel, NoGravityVec3* out_ang_vel);
NOGRAVITY_API void nogravity_body_apply_force(NoGravityWorld* w, uint32_t id, double fx, double fy, double fz);
NOGRAVITY_API void nogravity_body_apply_torque(NoGravityWorld* w, uint32_t id, double tx, double ty, double tz);
NOGRAVITY_API void nogravity_joint_set_motor(NoGravityWorld* w, uint32_t joint_id, int enable, double target_vel, double max_force);

// -----------------------------------------------------------------------------
// 2D Car Wind Tunnel (LBM D2Q9 + Smagorinsky LES)
// -----------------------------------------------------------------------------
typedef struct {
    double physical_time_s;
    double reynolds_number;
    double dynamic_pressure_pa;
    double drag_n_per_m;
    double lift_n_per_m;
    double cd;
    double cl;
    double max_speed_ms;
} NoGravityAeroTelemetry2D;

NOGRAVITY_API NoGravityAero2D* nogravity_aero2d_create(double length_m, double height_m, int nx, int ny, double wind_speed_ms, int moving_ground);
NOGRAVITY_API void nogravity_aero2d_destroy(NoGravityAero2D* t);
NOGRAVITY_API void nogravity_aero2d_add_car(NoGravityAero2D* t, int style, double x_front_m, double length_m, double height_m, double clearance_m, double ahmed_slant_deg);
NOGRAVITY_API void nogravity_aero2d_finalize(NoGravityAero2D* t);
NOGRAVITY_API void nogravity_aero2d_step_seconds(NoGravityAero2D* t, double dt);
NOGRAVITY_API void nogravity_aero2d_step_lattice(NoGravityAero2D* t, int steps);
NOGRAVITY_API int nogravity_aero2d_telemetry(const NoGravityAero2D* t, NoGravityAeroTelemetry2D* out_tel);
NOGRAVITY_API void nogravity_aero2d_sample_velocity(const NoGravityAero2D* t, double x_m, double y_m, double* out_ux, double* out_uy);
NOGRAVITY_API double nogravity_aero2d_sample_cp(const NoGravityAero2D* t, double x_m, double y_m);
NOGRAVITY_API int nogravity_aero2d_copy_speed_field(const NoGravityAero2D* t, float* out_buf, size_t max_floats);
NOGRAVITY_API int nogravity_aero2d_export_vtk(const NoGravityAero2D* t, const char* path);
NOGRAVITY_API int nogravity_aero2d_export_ppm(const NoGravityAero2D* t, const char* path, int mode);

// -----------------------------------------------------------------------------
// 3D Car Wind Tunnel (LBM D3Q19 + STL Voxelizer)
// -----------------------------------------------------------------------------
typedef struct {
    double physical_time_s;
    double reynolds_number;
    double dynamic_pressure_pa;
    double drag_n;
    double lift_n;
    double side_n;
    double cd;
    double cl;
    double cs;
    double frontal_area_m2;
} NoGravityAeroTelemetry3D;

NOGRAVITY_API NoGravityAero3D* nogravity_aero3d_create(double length_m, double height_m, double width_m, int nx, int ny, int nz, double wind_speed_ms, int moving_ground);
NOGRAVITY_API void nogravity_aero3d_destroy(NoGravityAero3D* t);
NOGRAVITY_API void nogravity_aero3d_add_car(NoGravityAero3D* t, int style, double x_front_m, double length_m, double width_m, double height_m, double clearance_m);
NOGRAVITY_API int nogravity_aero3d_load_stl(NoGravityAero3D* t, const char* stl_path, double x_front_m, double clearance_m, double target_length_m);
NOGRAVITY_API void nogravity_aero3d_finalize(NoGravityAero3D* t);
NOGRAVITY_API void nogravity_aero3d_step_seconds(NoGravityAero3D* t, double dt);
NOGRAVITY_API void nogravity_aero3d_step_lattice(NoGravityAero3D* t, int steps);
NOGRAVITY_API int nogravity_aero3d_telemetry(const NoGravityAero3D* t, NoGravityAeroTelemetry3D* out_tel);
NOGRAVITY_API int nogravity_aero3d_export_vtk(const NoGravityAero3D* t, const char* path);

// -----------------------------------------------------------------------------
// 2D Incompressible Navier-Stokes Fluid Solver
// -----------------------------------------------------------------------------
NOGRAVITY_API NoGravityFluid2D* nogravity_fluid2d_create(int nx, int ny, double dx_m, double inlet_velocity, int boundary_mode);
NOGRAVITY_API void nogravity_fluid2d_destroy(NoGravityFluid2D* f);
NOGRAVITY_API void nogravity_fluid2d_set_solid_circle(NoGravityFluid2D* f, double wx, double wy, double r_m);
NOGRAVITY_API void nogravity_fluid2d_add_dye(NoGravityFluid2D* f, double wx, double wy, double r_m, double amount);
NOGRAVITY_API void nogravity_fluid2d_step(NoGravityFluid2D* f, double dt);
NOGRAVITY_API void nogravity_fluid2d_sample_velocity(const NoGravityFluid2D* f, double wx, double wy, double* out_ux, double* out_uy);

// -----------------------------------------------------------------------------
// Coupled Multi-Cylinder IC Engine Simulator
// -----------------------------------------------------------------------------
typedef struct {
    double time_s;
    double rpm;
    double crank_angle_deg;
    double intake_manifold_pressure_pa;
    double indicated_torque_nm;
    double friction_torque_nm;
    double brake_torque_nm;
    double brake_power_kw;
    double fuel_flow_kg_s;
} NoGravityEngineTelemetry;

typedef struct {
    double cycle_angle_deg;
    double volume_m3;
    double pressure_pa;
    double temperature_k;
    double piston_pos_m;
    double piston_vel_ms;
    double gas_torque_nm;
    double intake_lift_norm;
    double exhaust_lift_norm;
} NoGravityCylinderTelemetry;

NOGRAVITY_API NoGravityEngine* nogravity_engine_create(int num_cylinders, double bore_m, double stroke_m, double conrod_m, double compression_ratio);
NOGRAVITY_API void nogravity_engine_destroy(NoGravityEngine* e);
NOGRAVITY_API void nogravity_engine_reset(NoGravityEngine* e, double initial_rpm);
NOGRAVITY_API void nogravity_engine_step(NoGravityEngine* e, double dt, double throttle, double spark_advance_deg, double load_torque_nm, double starter_torque_nm);
NOGRAVITY_API int nogravity_engine_telemetry(const NoGravityEngine* e, NoGravityEngineTelemetry* out_tel);
NOGRAVITY_API int nogravity_engine_cylinder_telemetry(const NoGravityEngine* e, int cyl_index, NoGravityCylinderTelemetry* out_cyl);

#ifdef __cplusplus
}
#endif

#endif // NOGRAVITY_C_H
