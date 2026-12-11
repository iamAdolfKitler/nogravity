#ifndef AETHER_C_H
#define AETHER_C_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(_WIN32)
  #ifdef AETHER_BUILDING_DLL
    #define AETHER_API __declspec(dllexport)
  #else
    #define AETHER_API __declspec(dllimport)
  #endif
#else
  #define AETHER_API __attribute__((visibility("default")))
#endif

typedef struct AetherWorld AetherWorld;
typedef struct AetherAero2D AetherAero2D;
typedef struct AetherAero3D AetherAero3D;
typedef struct AetherFluid2D AetherFluid2D;
typedef struct AetherEngine AetherEngine;

typedef struct { double x, y, z; } AetherVec3;
typedef struct { double w, x, y, z; } AetherQuat;

// -----------------------------------------------------------------------------
// Rigid-Body & Multibody Dynamics World
// -----------------------------------------------------------------------------
AETHER_API AetherWorld* aether_world_create(void);
AETHER_API void aether_world_destroy(AetherWorld* w);
AETHER_API void aether_world_set_gravity(AetherWorld* w, double gx, double gy, double gz);
AETHER_API void aether_world_set_solver(AetherWorld* w, int substeps, int velocity_iters);
AETHER_API void aether_world_step(AetherWorld* w, double dt);

AETHER_API uint32_t aether_world_add_sphere(AetherWorld* w, double x, double y, double z, double r, double mass, int body_type);
AETHER_API uint32_t aether_world_add_box(AetherWorld* w, double x, double y, double z, double hx, double hy, double hz, double mass, int body_type);
AETHER_API uint32_t aether_world_add_plane(AetherWorld* w, double nx, double ny, double nz, double offset);

AETHER_API uint32_t aether_world_add_hinge(AetherWorld* w, uint32_t a, uint32_t b, AetherVec3 anchor, AetherVec3 axis);
AETHER_API uint32_t aether_world_add_slider(AetherWorld* w, uint32_t a, uint32_t b, AetherVec3 anchor, AetherVec3 axis);
AETHER_API uint32_t aether_world_add_distance_joint(AetherWorld* w, uint32_t a, uint32_t b, AetherVec3 local_a, AetherVec3 local_b, double rest_len);
AETHER_API uint32_t aether_world_add_gear(AetherWorld* w, uint32_t a, uint32_t b, AetherVec3 axis_a, AetherVec3 axis_b, double ratio);

AETHER_API void aether_body_get_pose(const AetherWorld* w, uint32_t id, AetherVec3* out_pos, AetherQuat* out_quat);
AETHER_API void aether_body_get_velocity(const AetherWorld* w, uint32_t id, AetherVec3* out_vel, AetherVec3* out_ang_vel);
AETHER_API void aether_body_apply_force(AetherWorld* w, uint32_t id, double fx, double fy, double fz);
AETHER_API void aether_body_apply_torque(AetherWorld* w, uint32_t id, double tx, double ty, double tz);
AETHER_API void aether_joint_set_motor(AetherWorld* w, uint32_t joint_id, int enable, double target_vel, double max_force);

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
} AetherAeroTelemetry2D;

AETHER_API AetherAero2D* aether_aero2d_create(double length_m, double height_m, int nx, int ny, double wind_speed_ms, int moving_ground);
AETHER_API void aether_aero2d_destroy(AetherAero2D* t);
AETHER_API void aether_aero2d_add_car(AetherAero2D* t, int style, double x_front_m, double length_m, double height_m, double clearance_m, double ahmed_slant_deg);
AETHER_API void aether_aero2d_finalize(AetherAero2D* t);
AETHER_API void aether_aero2d_step_seconds(AetherAero2D* t, double dt);
AETHER_API void aether_aero2d_step_lattice(AetherAero2D* t, int steps);
AETHER_API int aether_aero2d_telemetry(const AetherAero2D* t, AetherAeroTelemetry2D* out_tel);
AETHER_API void aether_aero2d_sample_velocity(const AetherAero2D* t, double x_m, double y_m, double* out_ux, double* out_uy);
AETHER_API double aether_aero2d_sample_cp(const AetherAero2D* t, double x_m, double y_m);
AETHER_API int aether_aero2d_copy_speed_field(const AetherAero2D* t, float* out_buf, size_t max_floats);
AETHER_API int aether_aero2d_export_vtk(const AetherAero2D* t, const char* path);
AETHER_API int aether_aero2d_export_ppm(const AetherAero2D* t, const char* path, int mode);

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
} AetherAeroTelemetry3D;

AETHER_API AetherAero3D* aether_aero3d_create(double length_m, double height_m, double width_m, int nx, int ny, int nz, double wind_speed_ms, int moving_ground);
AETHER_API void aether_aero3d_destroy(AetherAero3D* t);
AETHER_API void aether_aero3d_add_car(AetherAero3D* t, int style, double x_front_m, double length_m, double width_m, double height_m, double clearance_m);
AETHER_API int aether_aero3d_load_stl(AetherAero3D* t, const char* stl_path, double x_front_m, double clearance_m, double target_length_m);
AETHER_API void aether_aero3d_finalize(AetherAero3D* t);
AETHER_API void aether_aero3d_step_seconds(AetherAero3D* t, double dt);
AETHER_API void aether_aero3d_step_lattice(AetherAero3D* t, int steps);
AETHER_API int aether_aero3d_telemetry(const AetherAero3D* t, AetherAeroTelemetry3D* out_tel);
AETHER_API int aether_aero3d_export_vtk(const AetherAero3D* t, const char* path);

// -----------------------------------------------------------------------------
// 2D Incompressible Navier-Stokes Fluid Solver
// -----------------------------------------------------------------------------
AETHER_API AetherFluid2D* aether_fluid2d_create(int nx, int ny, double dx_m, double inlet_velocity, int boundary_mode);
AETHER_API void aether_fluid2d_destroy(AetherFluid2D* f);
AETHER_API void aether_fluid2d_set_solid_circle(AetherFluid2D* f, double wx, double wy, double r_m);
AETHER_API void aether_fluid2d_add_dye(AetherFluid2D* f, double wx, double wy, double r_m, double amount);
AETHER_API void aether_fluid2d_step(AetherFluid2D* f, double dt);
AETHER_API void aether_fluid2d_sample_velocity(const AetherFluid2D* f, double wx, double wy, double* out_ux, double* out_uy);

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
} AetherEngineTelemetry;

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
} AetherCylinderTelemetry;

AETHER_API AetherEngine* aether_engine_create(int num_cylinders, double bore_m, double stroke_m, double conrod_m, double compression_ratio);
AETHER_API void aether_engine_destroy(AetherEngine* e);
AETHER_API void aether_engine_reset(AetherEngine* e, double initial_rpm);
AETHER_API void aether_engine_step(AetherEngine* e, double dt, double throttle, double spark_advance_deg, double load_torque_nm, double starter_torque_nm);
AETHER_API int aether_engine_telemetry(const AetherEngine* e, AetherEngineTelemetry* out_tel);
AETHER_API int aether_engine_cylinder_telemetry(const AetherEngine* e, int cyl_index, AetherCylinderTelemetry* out_cyl);

#ifdef __cplusplus
}
#endif

#endif // AETHER_C_H
