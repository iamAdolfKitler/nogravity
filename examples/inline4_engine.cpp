#include "nogravity/nogravity.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace nogravity;

int main() {
    std::cout << "=== NoGravity 2.0L Inline-4 Coupled Engine Dyno Sweep ===\n";

    EngineSpec spec; // Default 2.0L 4-cyl 10.5:1 CR
    EngineSimulator eng(spec);

    std::ofstream pv("/tmp/engine_pv_cyl0.csv");
    pv << "cycle_deg,volume_cm3,pressure_bar,temperature_k,gas_torque_nm\n";

    // Run steady-state dyno sweep from 1500 to 6500 RPM at WOT
    for (int rpm_target = 1500; rpm_target <= 6500; rpm_target += 1000) {
        eng.reset(static_cast<double>(rpm_target));
        EngineControls ctrl;
        ctrl.throttle = 1.0;
        ctrl.spark_advance_deg = 22.0;

        // Simple proportional dyno brake to hold target RPM
        for (int step = 0; step < 400; ++step) {
            auto t = eng.telemetry();
            double err = t.rpm - rpm_target;
            ctrl.load_torque_nm = std::max(0.0, t.brake_torque_nm + 0.8 * err);
            eng.step(0.002, ctrl);
            if (rpm_target == 4500 && step >= 360) {
                const auto& c0 = eng.cylinders()[0];
                pv << c0.cycle_angle_deg << ","
                   << (c0.volume_m3 * 1e6) << ","
                   << (c0.pressure_pa * 1e-5) << ","
                   << c0.temperature_k << ","
                   << c0.gas_torque_nm << "\n";
            }
        }
        auto t = eng.telemetry();
        std::cout << std::fixed << std::setprecision(1)
                  << "RPM=" << t.rpm
                  << " MAP=" << (t.intake_manifold_pressure_pa * 1e-3) << " kPa"
                  << " IndTorque=" << t.indicated_torque_nm << " Nm"
                  << " FricTorque=" << t.friction_torque_nm << " Nm"
                  << " BrakeTorque=" << t.brake_torque_nm << " Nm"
                  << " Power=" << t.brake_power_kw << " kW ("
                  << (t.brake_power_kw * 1.34102) << " hp)\n";
    }
    return 0;
}
