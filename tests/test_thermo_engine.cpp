#include "nogravity/nogravity.hpp"
#include <cmath>
#include <iostream>

using namespace nogravity;

#define CHECK(cond) do { \
    if (!(cond)) { \
        std::cerr << "FAIL [" << __FILE__ << ":" << __LINE__ << "]: " #cond "\n"; \
        return 1; \
    } \
} while (0)

int main() {
    // 1. Gas properties & temperature-dependent gamma
    {
        auto g_cold = thermo::evaluate_gas_properties(300.0, 0.0);
        auto g_hot = thermo::evaluate_gas_properties(2200.0, 1.0);
        CHECK(g_cold.gamma > 1.38 && g_cold.gamma < 1.41);
        CHECK(g_hot.gamma < 1.32 && g_hot.gamma > 1.20);
    }

    // 2. Choked orifice flow invariance with downstream pressure below critical ratio
    {
        double m1 = thermo::orifice_mass_flow(200000.0, 300.0, 80000.0, 300.0, 1e-4, 0.8, 1.4);
        double m2 = thermo::orifice_mass_flow(200000.0, 300.0, 40000.0, 300.0, 1e-4, 0.8, 1.4);
        double m_rev = thermo::orifice_mass_flow(80000.0, 300.0, 200000.0, 300.0, 1e-4, 0.8, 1.4);
        CHECK(m1 > 0.0);
        CHECK(std::abs(m1 - m2) < 1e-9);
        CHECK(std::abs(m1 + m_rev) < 1e-9);
    }

    // 3. Wiebe burn curve
    {
        double xb = 0, rate = 0;
        thermo::wiebe_combustion(0.0, 0.8, 5.0, 2.0, xb, rate);
        CHECK(xb == 0.0);
        thermo::wiebe_combustion(0.4, 0.8, 5.0, 2.0, xb, rate);
        CHECK(xb > 0.3 && xb < 0.7 && rate > 0.0);
        thermo::wiebe_combustion(0.8, 0.8, 5.0, 2.0, xb, rate);
        CHECK(xb == 1.0);
    }

    // 4. Coupled 2.0L Inline-4 Engine Simulation: WOT load & Idle manifold vacuum
    {
        EngineSimulator eng;
        CHECK(std::abs(eng.displacement_m3() - 0.001998) < 2e-5);

        // WOT run with 130 Nm dyno load from 3000 RPM
        eng.reset(3000.0);
        EngineControls wot;
        wot.throttle = 1.0;
        wot.spark_advance_deg = 24.0;
        wot.load_torque_nm = 130.0;

        double max_p_bar = 0.0;
        double max_t_k = 0.0;
        for (int i = 0; i < 60; ++i) {
            eng.step(0.005, wot);
            for (const auto& c : eng.cylinders()) {
                max_p_bar = std::max(max_p_bar, c.pressure_pa * 1e-5);
                max_t_k = std::max(max_t_k, c.temperature_k);
            }
        }
        auto tel = eng.telemetry();
        std::cout << "[Engine WOT] RPM=" << tel.rpm
                  << " MAP=" << (tel.intake_manifold_pressure_pa * 1e-3) << " kPa"
                  << " BrakeTorque=" << tel.brake_torque_nm << " Nm"
                  << " Power=" << tel.brake_power_kw << " kW"
                  << " PeakP=" << max_p_bar << " bar PeakT=" << max_t_k << " K\n";

        CHECK(tel.rpm > 2800.0);
        CHECK(tel.brake_torque_nm > 100.0 && tel.brake_torque_nm < 300.0);
        CHECK(tel.brake_power_kw > 30.0);
        CHECK(tel.intake_manifold_pressure_pa > 88000.0);
        CHECK(max_p_bar > 30.0 && max_p_bar < 120.0);
        CHECK(max_t_k > 1800.0 && max_t_k < 3600.0);

        // Low-throttle deceleration / idle manifold vacuum test
        eng.reset(1500.0);
        EngineControls idle;
        idle.throttle = 0.06;
        idle.spark_advance_deg = 16.0;
        idle.load_torque_nm = 0.0;
        for (int i = 0; i < 100; ++i) eng.step(0.005, idle);
        auto tel_idle = eng.telemetry();
        std::cout << "[Engine LowThrottle] RPM=" << tel_idle.rpm
                  << " MAP=" << (tel_idle.intake_manifold_pressure_pa * 1e-3) << " kPa\n";
        CHECK(tel_idle.intake_manifold_pressure_pa < 65000.0);

        // Sync to 3D PhysicsWorld rig
        PhysicsWorld world;
        auto rig = eng.build_rigid_body_rig(world);
        eng.sync_to_rigid_body_rig(world, rig);
        CHECK(rig.piston_ids.size() == 4);
        CHECK(rig.rod_ids.size() == 4);
    }

    std::cout << "test_thermo_engine: ALL PASSED\n";
    return 0;
}
