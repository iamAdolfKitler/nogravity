#include "nogravity/thermo/engine_sim.hpp"
#include "nogravity/core/math.hpp"
#include <algorithm>
#include <cmath>

namespace nogravity {

EngineSimulator::EngineSimulator(const EngineSpec& spec) : spec_(spec) {
    if (static_cast<int>(spec_.crank_phase_deg.size()) != spec_.num_cylinders) {
        spec_.crank_phase_deg.resize(static_cast<std::size_t>(spec_.num_cylinders), 0.0);
        for (int i = 0; i < spec_.num_cylinders; ++i) {
            spec_.crank_phase_deg[static_cast<std::size_t>(i)] = (720.0 * i) / std::max(1, spec_.num_cylinders);
        }
    }
    if (static_cast<int>(spec_.bank_angle_deg.size()) != spec_.num_cylinders) {
        spec_.bank_angle_deg.resize(static_cast<std::size_t>(spec_.num_cylinders), 0.0);
    }
    reset(900.0);
}

double EngineSimulator::displacement_m3() const {
    double area = 0.25 * kPi * spec_.bore_m * spec_.bore_m;
    return area * spec_.stroke_m * spec_.num_cylinders;
}

double EngineSimulator::clearance_volume_m3() const {
    double area = 0.25 * kPi * spec_.bore_m * spec_.bore_m;
    double v_swept = area * spec_.stroke_m;
    return v_swept / std::max(spec_.compression_ratio - 1.0, 0.5);
}

double EngineSimulator::valve_lift_profile(double angle_deg, double open_deg, double close_deg) {
    double dur = close_deg - open_deg;
    if (dur <= 0.0) return 0.0;
    double d = std::fmod(angle_deg - open_deg, 720.0);
    if (d < 0.0) d += 720.0;
    if (d >= dur) return 0.0;
    double s = std::sin(kPi * d / dur);
    return s * s; // Smooth C1 cam profile
}

void EngineSimulator::reset(double initial_rpm) {
    time_s_ = 0.0;
    crank_angle_rad_ = 0.0;
    crank_omega_rad_s_ = initial_rpm * (kTwoPi / 60.0);

    double stopped_atm_pa = std::min(spec_.ambient_pressure_pa, 101325.0);
    plenum_pressure_pa_ = (initial_rpm < 50.0)
                        ? stopped_atm_pa
                        : spec_.ambient_pressure_pa * 0.65;
    plenum_temp_k_ = spec_.ambient_temp_k;
    plenum_mass_kg_ = thermo::ideal_gas_mass(plenum_pressure_pa_, spec_.intake_plenum_vol_m3, plenum_temp_k_);

    const double r = 0.5 * spec_.stroke_m;
    const double L = spec_.conrod_length_m;
    const double area = 0.25 * kPi * spec_.bore_m * spec_.bore_m;
    const double v_clear = clearance_volume_m3();
    const double x_tdc = r + L;

    cylinders_.resize(static_cast<std::size_t>(spec_.num_cylinders));
    for (int i = 0; i < spec_.num_cylinders; ++i) {
        CylinderState& c = cylinders_[static_cast<std::size_t>(i)];
        double ph_deg = std::fmod(spec_.crank_phase_deg[static_cast<std::size_t>(i)], 720.0);
        if (ph_deg < 0.0) ph_deg += 720.0;
        c.cycle_angle_deg = ph_deg;
        double theta_rad = math::deg_to_rad(ph_deg);
        auto sc = math::solve_slider_crank(r, L, theta_rad, crank_omega_rad_s_, 0.0, spec_.wrist_pin_offset_m);

        c.piston_pos_m = sc.piston_pos;
        c.piston_vel_ms = sc.piston_vel;
        double beta = math::deg_to_rad(spec_.bank_angle_deg[static_cast<std::size_t>(i)]);
        c.crank_pin_x_m = r * std::sin(theta_rad + beta);
        c.crank_pin_y_m = r * std::cos(theta_rad + beta);
        c.rod_angle_rad = sc.rod_angle;
        c.mdot_in_kg_s = 0.0;
        c.mdot_exh_kg_s = 0.0;
        c.volume_m3 = v_clear + area * std::max(0.0, x_tdc - sc.piston_pos);
        c.prev_volume_m3 = c.volume_m3;
        if (initial_rpm < 50.0) {
            c.pressure_pa = stopped_atm_pa;
            c.temperature_k = spec_.ambient_temp_k;
            c.gas_mass_kg = thermo::ideal_gas_mass(c.pressure_pa, c.volume_m3, c.temperature_k);
            c.fresh_air_mass_kg = (ph_deg < 360.0) ? (c.gas_mass_kg * 0.70) : 0.0;
            c.fuel_mass_kg = 0.0;
            c.burned_fraction = 1.0;
            c.ign_triggered = true;
        } else {
            c.pressure_pa = (ph_deg > 180.0 && ph_deg < 360.0)
                ? spec_.ambient_pressure_pa * std::pow( (v_clear + area * spec_.stroke_m) / c.volume_m3, 1.32 )
                : spec_.ambient_pressure_pa;
            c.temperature_k = (ph_deg >= 360.0 && ph_deg < 540.0) ? 950.0 : 340.0;
            c.gas_mass_kg = thermo::ideal_gas_mass(c.pressure_pa, c.volume_m3, c.temperature_k);
            double afr = spec_.stoich_afr / std::max(spec_.equivalence_ratio, 0.2);
            c.fresh_air_mass_kg = (ph_deg < 360.0) ? (c.gas_mass_kg * 0.85) : 0.0;
            c.fuel_mass_kg = c.fresh_air_mass_kg / afr;
            c.burned_fraction = (ph_deg >= 360.0) ? 1.0 : 0.0;
            c.ign_triggered = (ph_deg >= 340.0);
        }
        c.ign_burnable_fuel_kg = 0.0;
        c.indicated_work_j = 0.0;
        c.last_cycle_imep_pa = 0.0;
        if (initial_rpm < 50.0) {
            c.last_peak_pressure_pa = stopped_atm_pa;
            c.last_blowdown_pressure_pa = stopped_atm_pa;
        } else {
            c.last_peak_pressure_pa = spec_.ambient_pressure_pa * 12.0;
            c.last_blowdown_pressure_pa = spec_.ambient_pressure_pa * 2.2;
        }
        c.cycle_peak_pressure_pa = c.last_peak_pressure_pa;
        c.ref_p_pa = spec_.ambient_pressure_pa;
        c.ref_v_m3 = v_clear + area * spec_.stroke_m;
        c.ref_t_k = spec_.ambient_temp_k;
    }

    telemetry_ = {};
    telemetry_.rpm = initial_rpm;
    telemetry_.intake_manifold_pressure_pa = plenum_pressure_pa_;
}

void EngineSimulator::step(double dt, const EngineControls& controls) {
    if (dt <= 0.0) return;

    // Adaptive sub-stepping capped at ~0.5 deg crank angle or 25 microseconds
    double max_deg_step_s = math::deg_to_rad(0.5) / std::max(std::abs(crank_omega_rad_s_), 40.0);
    double max_sub_dt = std::min(2.5e-5, max_deg_step_s);
    int n_sub = std::max(1, static_cast<int>(std::ceil(dt / max_sub_dt)));
    double sub_dt = dt / static_cast<double>(n_sub);

    for (int s = 0; s < n_sub; ++s) {
        step_sub(sub_dt, controls);
    }
}

void EngineSimulator::step_sub(double sub_dt, const EngineControls& controls) {
    const double r = 0.5 * spec_.stroke_m;
    const double L = spec_.conrod_length_m;
    const double area = 0.25 * kPi * spec_.bore_m * spec_.bore_m;
    const double v_swept = area * spec_.stroke_m;
    const double v_clear = clearance_volume_m3();
    const double x_tdc = r + L;
    const double afr = spec_.stoich_afr / std::max(spec_.equivalence_ratio, 0.2);

    const double omega = crank_omega_rad_s_;
    const double rpm = omega * (60.0 / kTwoPi);
    const double mean_sp = 2.0 * spec_.stroke_m * std::abs(rpm) / 60.0;

    // 1. Throttle -> Intake Plenum mass & energy balance
    double thr = math::clamp(controls.throttle, 0.0, 1.0);
    // Real butterfly valve area curve: tight closed seal (0.0020 idle bleed) up to full WOT opening
    double thr_area = spec_.max_throttle_area_m2 * (0.0020 + 0.9980 * std::pow(thr, 1.65));
    double intake_src_pa = (controls.fuel_cut && rpm < 60.0 && controls.starter_torque_nm <= 0.1)
                         ? std::min(spec_.ambient_pressure_pa, 101325.0)
                         : spec_.ambient_pressure_pa;
    double mdot_thr = thermo::orifice_mass_flow(
        intake_src_pa, spec_.ambient_temp_k,
        plenum_pressure_pa_, plenum_temp_k_,
        thr_area, 0.80, 1.4, 287.058);

    double total_mdot_into_cyls = 0.0;
    double total_hdot_plenum = (mdot_thr >= 0.0)
        ? mdot_thr * 1005.0 * spec_.ambient_temp_k
        : mdot_thr * 1005.0 * plenum_temp_k_;

    double sum_gas_torque = 0.0;
    double sum_inertia_torque = 0.0;
    double eff_inertia = spec_.flywheel_inertia_kgm2;
    double fuel_burned_rate_total = 0.0;
    double total_mdot_exh_cyls = 0.0;

    // Crank-speed timing retard near TDC during low-RPM cranking (<600 RPM) so starter isn't kicked backwards
    double crank_blend = math::clamp((rpm - 120.0) / 480.0, 0.0, 1.0);
    double eff_spark = 6.0 + (math::clamp(controls.spark_advance_deg, 0.0, 55.0) - 6.0) * crank_blend;
    const double ign_angle_deg = 360.0 - eff_spark;
    const bool rev_limited = (rpm > spec_.redline_rpm) || controls.fuel_cut;

    for (int i = 0; i < spec_.num_cylinders; ++i) {
        CylinderState& c = cylinders_[static_cast<std::size_t>(i)];
        double prev_cyc_deg = c.cycle_angle_deg;
        double cyc_rad = crank_angle_rad_ + math::deg_to_rad(spec_.crank_phase_deg[static_cast<std::size_t>(i)]);
        double cyc_deg = std::fmod(math::rad_to_deg(cyc_rad), 720.0);
        if (cyc_deg < 0.0) cyc_deg += 720.0;
        c.cycle_angle_deg = cyc_deg;

        // Detect new 720-deg cycle wrap -> record IMEP & reset cycle work
        if (prev_cyc_deg > 600.0 && cyc_deg < 120.0) {
            c.last_cycle_imep_pa = c.indicated_work_j / std::max(v_swept, 1e-9);
            c.last_peak_pressure_pa = c.cycle_peak_pressure_pa;
            c.cycle_peak_pressure_pa = c.pressure_pa;
            c.indicated_work_j = 0.0;
            c.ign_triggered = false;
            c.ign_burnable_fuel_kg = 0.0;
            c.burned_fraction = 0.0;
        }

        // Slider-crank kinematics
        auto sc = math::solve_slider_crank(r, L, cyc_rad, omega, 0.0, spec_.wrist_pin_offset_m);
        double V = v_clear + area * std::max(0.0, x_tdc - sc.piston_pos);
        double dVdtheta = -area * sc.torque_arm;
        double dVdt = dVdtheta * omega;
        double dV_step = V - c.prev_volume_m3;
        c.prev_volume_m3 = V;
        c.volume_m3 = V;
        c.piston_pos_m = sc.piston_pos;
        c.piston_vel_ms = sc.piston_vel;
        double beta = math::deg_to_rad(spec_.bank_angle_deg[static_cast<std::size_t>(i)]);
        c.crank_pin_x_m = r * std::sin(cyc_rad + beta);
        c.crank_pin_y_m = r * std::cos(cyc_rad + beta);
        c.rod_angle_rad = sc.rod_angle;

        // Reference state at IVC (~225 deg) for Woschni correlation
        if (prev_cyc_deg < spec_.intake_close_deg && cyc_deg >= spec_.intake_close_deg) {
            c.ref_p_pa = c.pressure_pa;
            c.ref_v_m3 = V;
            c.ref_t_k = c.temperature_k;
        }

        // Gas properties
        auto gp = thermo::evaluate_gas_properties(c.temperature_k, c.burned_fraction);

        // Valve flows
        c.intake_lift_norm = valve_lift_profile(cyc_deg, spec_.intake_open_deg, spec_.intake_close_deg);
        c.exhaust_lift_norm = valve_lift_profile(cyc_deg, spec_.exhaust_open_deg, spec_.exhaust_close_deg);

        double mdot_in = thermo::orifice_mass_flow(
            plenum_pressure_pa_, plenum_temp_k_,
            c.pressure_pa, c.temperature_k,
            spec_.intake_valve_area_m2 * c.intake_lift_norm,
            spec_.valve_discharge_coeff, gp.gamma, gp.R);

        double mdot_exh = thermo::orifice_mass_flow(
            c.pressure_pa, c.temperature_k,
            spec_.exhaust_backpressure_pa, 750.0,
            spec_.exhaust_valve_area_m2 * c.exhaust_lift_norm,
            spec_.valve_discharge_coeff, gp.gamma, gp.R);
        c.mdot_in_kg_s = mdot_in;
        c.mdot_exh_kg_s = mdot_exh;
        total_mdot_exh_cyls += mdot_exh;

        // Accumulate plenum coupling
        total_mdot_into_cyls += mdot_in;
        if (mdot_in >= 0.0) {
            total_hdot_plenum -= mdot_in * 1005.0 * plenum_temp_k_;
        } else {
            total_hdot_plenum -= mdot_in * gp.cp * c.temperature_k;
        }

        // Track fresh air & injected fuel (port fuel injection with slight cold-start crank enrichment < 450 RPM)
        if (mdot_in > 0.0) {
            double dm_air = mdot_in * sub_dt;
            c.fresh_air_mass_kg += dm_air;
            if (!rev_limited) {
                double crank_enrich = (rpm < 450.0) ? 1.20 : 1.0;
                c.fuel_mass_kg += (dm_air / afr) * crank_enrich;
            }
        }

        // Ignition trigger snapshot
        if (!c.ign_triggered && cyc_deg >= ign_angle_deg && cyc_deg < 540.0) {
            c.ign_triggered = true;
            if (!rev_limited) {
                c.ign_burnable_fuel_kg = std::min(c.fuel_mass_kg, c.fresh_air_mass_kg / spec_.stoich_afr);
            } else {
                c.ign_burnable_fuel_kg = 0.0;
            }
        }

        // Wiebe combustion heat release
        double qdot_comb = 0.0;
        bool comb_active = false;
        if (c.ign_triggered && c.ign_burnable_fuel_kg > 0.0) {
            double ang_since = cyc_deg - ign_angle_deg;
            if (ang_since >= 0.0 && ang_since < spec_.burn_duration_deg) {
                comb_active = true;
                double xb = 0.0, dxb_drad = 0.0;
                thermo::wiebe_combustion(
                    math::deg_to_rad(ang_since),
                    math::deg_to_rad(spec_.burn_duration_deg),
                    spec_.wiebe_a, spec_.wiebe_m, xb, dxb_drad);
                c.burned_fraction = xb;
                double fuel_rate = c.ign_burnable_fuel_kg * dxb_drad * std::max(omega, 0.0);
                qdot_comb = spec_.combustion_efficiency * spec_.fuel_lhv_j_kg * fuel_rate;
                fuel_burned_rate_total += fuel_rate;
            } else if (ang_since >= spec_.burn_duration_deg) {
                c.burned_fraction = 1.0;
            }
        }

        // Woschni convective heat transfer to cylinder walls (damp heat soak at very low cranking speeds so cold air still ignites)
        double p_motored = c.ref_p_pa * std::pow(std::max(c.ref_v_m3, 1e-9) / std::max(V, 1e-9), 1.32);
        double h_wall = thermo::woschni_htc(
            spec_.bore_m, c.pressure_pa, c.temperature_k, mean_sp, p_motored,
            c.ref_p_pa, c.ref_v_m3, c.ref_t_k, V, comb_active);
        if (rpm < 500.0) {
            h_wall *= (0.20 + 0.80 * math::clamp(rpm / 500.0, 0.0, 1.0));
        }
        double liner_height = std::max(0.005, x_tdc - sc.piston_pos + v_clear / area);
        double wall_area = 2.0 * area + kPi * spec_.bore_m * liner_height;
        double qdot_wall = h_wall * wall_area * (c.temperature_k - spec_.cylinder_wall_temp_k);

        // Open-system 1st Law energy balance
        double u_cyl = gp.cv * c.temperature_k;
        double hdot_in = (mdot_in >= 0.0) ? (mdot_in * (1005.0 * plenum_temp_k_ - u_cyl))
                                          : (mdot_in * (gp.cp * c.temperature_k - u_cyl));
        double hdot_exh = (mdot_exh >= 0.0) ? (-mdot_exh * (gp.cp * c.temperature_k - u_cyl))
                                            : (-mdot_exh * (1005.0 * 750.0 - u_cyl));
        double dTdt = (qdot_comb - qdot_wall - c.pressure_pa * dVdt + hdot_in + hdot_exh)
                    / std::max(c.gas_mass_kg * gp.cv, 1e-6);

        double dm = (mdot_in - mdot_exh) * sub_dt;
        double prev_mass = c.gas_mass_kg;
        c.gas_mass_kg = std::max(1e-7, c.gas_mass_kg + dm);
        if (mdot_exh > 0.0 && prev_mass > 1e-7) {
            double out_frac = math::clamp((mdot_exh * sub_dt) / prev_mass, 0.0, 0.9);
            c.fresh_air_mass_kg *= (1.0 - out_frac);
            c.fuel_mass_kg *= (1.0 - out_frac);
        }
        c.temperature_k = math::clamp(c.temperature_k + dTdt * sub_dt, 180.0, 3800.0);
        c.pressure_pa = thermo::ideal_gas_pressure(c.gas_mass_kg, c.temperature_k, V, gp.R);
        if (c.pressure_pa > c.cycle_peak_pressure_pa) {
            c.cycle_peak_pressure_pa = c.pressure_pa;
        }
        if (cyc_deg >= 350.0 && cyc_deg < spec_.exhaust_open_deg && c.cycle_peak_pressure_pa > c.last_peak_pressure_pa) {
            c.last_peak_pressure_pa = c.cycle_peak_pressure_pa;
        }
        if (prev_cyc_deg < spec_.exhaust_open_deg && cyc_deg >= spec_.exhaust_open_deg) {
            c.last_blowdown_pressure_pa = c.pressure_pa;
            c.last_peak_pressure_pa = c.cycle_peak_pressure_pa;
        }

        // Indicated work & crank torque
        c.indicated_work_j += (c.pressure_pa - spec_.ambient_pressure_pa) * dV_step;
        c.gas_torque_nm = (c.pressure_pa - spec_.ambient_pressure_pa) * dVdtheta;
        // Reciprocating inertia torque: -m_recip * x'(theta) * x''(theta) * omega^2
        // (and m_recip * x'(theta)^2 contributes to effective crank inertia)
        double dx_dtheta = sc.torque_arm;
        double d2x_omega2 = sc.piston_accel; // since alpha=0 in solve_slider_crank call
        c.inertia_torque_nm = -spec_.piston_recip_mass_kg * dx_dtheta * d2x_omega2;

        sum_gas_torque += c.gas_torque_nm;
        sum_inertia_torque += c.inertia_torque_nm;
        eff_inertia += spec_.piston_recip_mass_kg * dx_dtheta * dx_dtheta;
    }

    // 2. Update intake plenum state
    double dm_plenum = (mdot_thr - total_mdot_into_cyls) * sub_dt;
    double u_plenum = 718.0 * plenum_temp_k_;
    double dT_plenum = (total_hdot_plenum - (mdot_thr - total_mdot_into_cyls) * u_plenum)
                     / std::max(plenum_mass_kg_ * 718.0, 1e-6);
    plenum_mass_kg_ = std::max(1e-6, plenum_mass_kg_ + dm_plenum);
    plenum_temp_k_ = math::clamp(plenum_temp_k_ + dT_plenum * sub_dt, 220.0, 450.0);
    plenum_pressure_pa_ = thermo::ideal_gas_pressure(plenum_mass_kg_, plenum_temp_k_, spec_.intake_plenum_vol_m3, 287.058);

    // 3. Friction torque (Chen-Flynn + Windage + Valvetrain/Accessory drag for realistic overrun engine braking)
    double p_max = 0.0;
    for (const auto& c : cylinders_) p_max = std::max(p_max, c.pressure_pa);
    double fmep_pa = 36000.0 + 0.004 * p_max + 1350.0 * mean_sp + 290.0 * mean_sp * mean_sp;
    double friction_torque = (fmep_pa * displacement_m3()) / (4.0 * kPi);
    if (omega < 0.0) friction_torque = -friction_torque;
    if (std::abs(omega) < 5.0) friction_torque *= (std::abs(omega) / 5.0);

    // 4. Integrate crankshaft rotation (Bendix starter engages reflected armature inertia when cranking)
    if (controls.starter_torque_nm > 1.0) {
        eff_inertia += 0.45;
    }
    double net_torque = sum_gas_torque + sum_inertia_torque + controls.starter_torque_nm
                      - friction_torque - controls.load_torque_nm;
    double alpha = net_torque / std::max(eff_inertia, 1e-4);
    crank_omega_rad_s_ = std::max(0.0, crank_omega_rad_s_ + alpha * sub_dt);
    crank_angle_rad_ += crank_omega_rad_s_ * sub_dt;
    time_s_ += sub_dt;

    // Update cycle-averaged telemetry (smooth over 1 full 720-deg cycle)
    double inst_brake = sum_gas_torque - friction_torque;
    double cycle_period = (2.0 * kTwoPi) / std::max(crank_omega_rad_s_, 30.0);
    double blend = std::min(1.0, sub_dt / cycle_period);
    telemetry_.time_s = time_s_;
    telemetry_.rpm = crank_omega_rad_s_ * (60.0 / kTwoPi);
    telemetry_.crank_angle_deg = std::fmod(math::rad_to_deg(crank_angle_rad_), 720.0);
    telemetry_.intake_manifold_pressure_pa = plenum_pressure_pa_;
    telemetry_.indicated_torque_nm = math::lerp(telemetry_.indicated_torque_nm, sum_gas_torque, blend);
    telemetry_.friction_torque_nm = math::lerp(telemetry_.friction_torque_nm, friction_torque, blend);
    telemetry_.brake_torque_nm = math::lerp(telemetry_.brake_torque_nm, inst_brake, blend);
    telemetry_.brake_power_kw = (telemetry_.brake_torque_nm * crank_omega_rad_s_) * 1e-3;
    telemetry_.fuel_flow_kg_s = math::lerp(telemetry_.fuel_flow_kg_s, fuel_burned_rate_total, blend);
    telemetry_.intake_air_flow_kg_s = math::lerp(telemetry_.intake_air_flow_kg_s, std::max(0.0, total_mdot_into_cyls), blend);
    telemetry_.exhaust_flow_kg_s = total_mdot_exh_cyls;
    double rho_amb = spec_.ambient_pressure_pa / (287.058 * spec_.ambient_temp_k);
    double theo_air_kg_s = 0.5 * displacement_m3() * (std::abs(rpm) / 60.0) * rho_amb;
    telemetry_.volumetric_efficiency = (theo_air_kg_s > 1e-6) ? (telemetry_.intake_air_flow_kg_s / theo_air_kg_s) : 0.0;
}

EngineSimulator::RigidBodyRig EngineSimulator::build_rigid_body_rig(PhysicsWorld& world, const Vec3& origin) const {
    RigidBodyRig rig;
    rig.frame_id = world.add_box(origin, {0.4, 0.1, 0.2}, 0.0, BodyType::Static);
    world.get_body(rig.frame_id)->collision_mask = 0;

    // Crankshaft along Z axis
    rig.crank_id = world.add_capsule(origin, 0.03, 0.5, 8.0, BodyType::Kinematic);
    auto* crank = world.get_body(rig.crank_id);
    crank->quat = Quat::from_axis_angle({1, 0, 0}, kHalfPi);
    crank->collision_mask = 0;

    const double r = 0.5 * spec_.stroke_m;
    const double L = spec_.conrod_length_m;
    const double spacing = spec_.bore_m * 1.18;
    const double z_start = -0.5 * (spec_.num_cylinders - 1) * spacing;

    for (int i = 0; i < spec_.num_cylinders; ++i) {
        double z = origin.z + z_start + i * spacing;
        double ph_rad = math::deg_to_rad(spec_.crank_phase_deg[static_cast<std::size_t>(i)]);
        auto sc = math::solve_slider_crank(r, L, ph_rad, 0.0, 0.0, spec_.wrist_pin_offset_m);

        Vec3 p_pos{origin.x, origin.y + sc.piston_pos, z};
        std::uint32_t pid = world.add_box(p_pos, {0.035, 0.025, 0.035}, spec_.piston_recip_mass_kg, BodyType::Kinematic);
        world.get_body(pid)->collision_mask = 0;
        rig.piston_ids.push_back(pid);

        Vec3 pin_pos{origin.x + r * std::sin(ph_rad), origin.y + r * std::cos(ph_rad), z};
        Vec3 rod_center = 0.5 * (p_pos + pin_pos);
        std::uint32_t rid = world.add_capsule(rod_center, 0.012, L, 0.3, BodyType::Kinematic);
        world.get_body(rid)->collision_mask = 0;
        rig.rod_ids.push_back(rid);
    }
    sync_to_rigid_body_rig(world, rig);
    return rig;
}

void EngineSimulator::sync_to_rigid_body_rig(PhysicsWorld& world, const RigidBodyRig& rig) const {
    auto* frame = world.get_body(rig.frame_id);
    auto* crank = world.get_body(rig.crank_id);
    if (!frame || !crank) return;

    Vec3 origin = frame->pos;
    crank->quat = Quat::from_axis_angle({0, 0, 1}, -crank_angle_rad_) * Quat::from_axis_angle({1, 0, 0}, kHalfPi);
    crank->ang_vel = {0, 0, -crank_omega_rad_s_};

    const double r = 0.5 * spec_.stroke_m;
    const double L = spec_.conrod_length_m;
    const double spacing = spec_.bore_m * 1.18;
    const double z_start = -0.5 * (spec_.num_cylinders - 1) * spacing;

    for (int i = 0; i < spec_.num_cylinders && i < static_cast<int>(rig.piston_ids.size()); ++i) {
        double z = origin.z + z_start + i * spacing;
        double cyc_rad = crank_angle_rad_ + math::deg_to_rad(spec_.crank_phase_deg[static_cast<std::size_t>(i)]);
        auto sc = math::solve_slider_crank(r, L, cyc_rad, crank_omega_rad_s_, 0.0, spec_.wrist_pin_offset_m);

        Vec3 p_pos{origin.x, origin.y + sc.piston_pos, z};
        if (auto* p = world.get_body(rig.piston_ids[static_cast<std::size_t>(i)])) {
            p->pos = p_pos;
            p->vel = {0, sc.piston_vel, 0};
        }
        // Crankpin at (r*sin(theta), r*cos(theta))
        Vec3 pin_pos{origin.x + r * std::sin(cyc_rad), origin.y + r * std::cos(cyc_rad), z};
        if (auto* rod = world.get_body(rig.rod_ids[static_cast<std::size_t>(i)])) {
            rod->pos = 0.5 * (p_pos + pin_pos);
            rod->quat = Quat::from_axis_angle({0, 0, 1}, sc.rod_angle);
            rod->ang_vel = {0, 0, sc.rod_omega};
        }
    }
}

} // namespace nogravity
