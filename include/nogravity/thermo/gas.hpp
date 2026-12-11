#pragma once

#include "nogravity/core/types.hpp"

namespace nogravity {
namespace thermo {

struct GasProperties {
    double R = 287.058;     // Specific gas constant (J/(kg*K)) for air/exhaust
    double cp = 1005.0;     // J/(kg*K)
    double cv = 718.0;      // J/(kg*K)
    double gamma = 1.4;     // cp / cv
};

// Temperature-dependent air/combustion-gas thermodynamic properties (300 K - 3500 K)
GasProperties evaluate_gas_properties(double temperature_k, double burned_fraction = 0.0);

// Ideal gas helpers
inline double ideal_gas_pressure(double mass_kg, double temperature_k, double volume_m3, double R = 287.058) {
    return (mass_kg * R * temperature_k) / std::max(volume_m3, 1e-12);
}

inline double ideal_gas_mass(double pressure_pa, double volume_m3, double temperature_k, double R = 287.058) {
    return (pressure_pa * volume_m3) / (R * std::max(temperature_k, 1.0));
}

// Isentropic compressible orifice mass flow rate (kg/s), signed (+ from A to B, - from B to A)
double orifice_mass_flow(
    double pressure_a_pa, double temp_a_k,
    double pressure_b_pa, double temp_b_k,
    double area_m2, double discharge_coeff,
    double gamma = 1.35, double R = 287.058);

// Wiebe combustion burn fraction x_b in [0, 1] and derivative d(x_b)/d(theta_rad)
void wiebe_combustion(
    double angle_since_ign_rad, double duration_rad,
    double wiebe_a, double wiebe_m,
    double& out_fraction, double& out_rate_per_rad);

// Woschni convective heat transfer coefficient h_g (W/(m^2*K))
double woschni_htc(
    double bore_m, double pressure_pa, double temp_k,
    double mean_piston_speed_ms, double p_motored_pa,
    double ref_p_pa, double ref_v_m3, double ref_t_k,
    double volume_m3, bool combustion_active);

} // namespace thermo
} // namespace nogravity
