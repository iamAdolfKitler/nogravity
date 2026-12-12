#pragma once

#include "nogravity/core/types.hpp"
#include "nogravity/dynamics/world.hpp"
#include "nogravity/thermo/gas.hpp"
#include <cstdint>
#include <vector>

namespace nogravity {

struct EngineSpec {
    int num_cylinders = 4;
    double bore_m = 0.086;                  // 86 mm
    double stroke_m = 0.086;                // 86 mm (~2.0L I4)
    double conrod_length_m = 0.145;         // 145 mm
    double compression_ratio = 10.5;
    double wrist_pin_offset_m = 0.0;

    // Masses & Inertias
    double piston_recip_mass_kg = 0.42;     // Piston + pin + small end of rod
    double flywheel_inertia_kgm2 = 0.18;    // Crank + flywheel + rod big-end equivalent

    // Valvetrain & Breathing
    double intake_valve_area_m2 = 0.0014;   // Max effective curtain area
    double exhaust_valve_area_m2 = 0.0011;
    double valve_discharge_coeff = 0.72;
    double intake_open_deg = -10.0;         // Relative to TDC intake (0 deg)
    double intake_close_deg = 225.0;
    double exhaust_open_deg = 495.0;
    double exhaust_close_deg = 730.0;

    // Plenum & Throttle
    double intake_plenum_vol_m3 = 0.0035;
    double max_throttle_area_m2 = 0.0028;   // ~60mm throttle body

    // Combustion & Fuel (Gasoline)
    double fuel_lhv_j_kg = 44.0e6;
    double stoich_afr = 14.7;
    double equivalence_ratio = 1.0;         // 1.0 = stoichiometric
    double combustion_efficiency = 0.88;
    double burn_duration_deg = 48.0;
    double wiebe_a = 5.0;
    double wiebe_m = 2.0;

    // Ambient & Wall Boundary
    double ambient_pressure_pa = 101325.0;
    double ambient_temp_k = 298.15;
    double exhaust_backpressure_pa = 105000.0;
    double cylinder_wall_temp_k = 420.0;
    double redline_rpm = 7500.0;

    // Cylinder crank phase offsets in 720-deg cycle (e.g., I4: {0, 540, 180, 360} for 1-3-4-2)
    std::vector<double> crank_phase_deg = {0.0, 540.0, 180.0, 360.0};
    // Optional bank tilt angle from +Y axis in degrees (0=inline, +/-36=V10 72deg, +/-90=Boxer)
    std::vector<double> bank_angle_deg;
};

struct CylinderState {
    double cycle_angle_deg = 0.0;   // [0, 720)
    double volume_m3 = 0.0;
    double pressure_pa = 101325.0;
    double temperature_k = 300.0;
    double gas_mass_kg = 0.0;
    double fresh_air_mass_kg = 0.0;
    double fuel_mass_kg = 0.0;
    double burned_fraction = 0.0;
    double piston_pos_m = 0.0;      // Relative to crank center along cylinder axis
    double piston_vel_ms = 0.0;
    double crank_pin_x_m = 0.0;     // 2D cross-section world pin coords (+X right, +Y up)
    double crank_pin_y_m = 0.0;
    double rod_angle_rad = 0.0;     // Conrod angle in local cylinder frame
    double intake_lift_norm = 0.0;
    double exhaust_lift_norm = 0.0;
    double mdot_in_kg_s = 0.0;
    double mdot_exh_kg_s = 0.0;
    double gas_torque_nm = 0.0;
    double inertia_torque_nm = 0.0;
    double indicated_work_j = 0.0;  // Accumulated in current cycle
    double last_cycle_imep_pa = 0.0;
    double last_peak_pressure_pa = 101325.0;
    double last_blowdown_pressure_pa = 101325.0;

    // Internal cycle tracking
    bool ign_triggered = false;
    double ign_burnable_fuel_kg = 0.0;
    double ref_p_pa = 101325.0;
    double ref_v_m3 = 0.0;
    double ref_t_k = 300.0;
    double prev_volume_m3 = 0.0;
    double cycle_peak_pressure_pa = 101325.0;
};

struct EngineControls {
    double throttle = 0.25;          // [0, 1]
    double spark_advance_deg = 22.0; // BTDC (0 - 50 deg)
    double load_torque_nm = 0.0;     // External driveline/dyno load
    double starter_torque_nm = 0.0;  // Starter motor torque
    bool fuel_cut = false;
};

struct EngineTelemetry {
    double time_s = 0.0;
    double rpm = 0.0;
    double crank_angle_deg = 0.0;
    double intake_manifold_pressure_pa = 101325.0;
    double indicated_torque_nm = 0.0;
    double friction_torque_nm = 0.0;
    double brake_torque_nm = 0.0;
    double brake_power_kw = 0.0;
    double fuel_flow_kg_s = 0.0;
    double intake_air_flow_kg_s = 0.0;
    double exhaust_flow_kg_s = 0.0;
    double volumetric_efficiency = 0.0;
};

class EngineSimulator {
public:
    explicit EngineSimulator(const EngineSpec& spec = {});

    void reset(double initial_rpm = 900.0);
    void step(double dt, const EngineControls& controls);

    // Optional: build a live 3D rigid-body crank-rod-piston mechanism inside PhysicsWorld
    // and sync/drive it alongside the thermodynamic engine model
    struct RigidBodyRig {
        std::uint32_t frame_id = 0;
        std::uint32_t crank_id = 0;
        std::vector<std::uint32_t> piston_ids;
        std::vector<std::uint32_t> rod_ids;
    };
    RigidBodyRig build_rigid_body_rig(PhysicsWorld& world, const Vec3& origin = {0, 0, 0}) const;
    void sync_to_rigid_body_rig(PhysicsWorld& world, const RigidBodyRig& rig) const;

    const EngineSpec& spec() const { return spec_; }
    const std::vector<CylinderState>& cylinders() const { return cylinders_; }
    EngineTelemetry telemetry() const { return telemetry_; }

    double displacement_m3() const;
    double clearance_volume_m3() const;

private:
    void step_sub(double sub_dt, const EngineControls& controls);
    static double valve_lift_profile(double angle_deg, double open_deg, double close_deg);

    EngineSpec spec_;
    std::vector<CylinderState> cylinders_;
    double crank_angle_rad_ = 0.0;
    double crank_omega_rad_s_ = 0.0;
    double plenum_pressure_pa_ = 101325.0;
    double plenum_temp_k_ = 298.15;
    double plenum_mass_kg_ = 0.0;
    double time_s_ = 0.0;
    EngineTelemetry telemetry_{};
};

} // namespace nogravity
