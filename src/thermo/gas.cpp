#include "nogravity/thermo/gas.hpp"
#include "nogravity/core/math.hpp"
#include <algorithm>
#include <cmath>

namespace nogravity {
namespace thermo {

GasProperties evaluate_gas_properties(double temperature_k, double burned_fraction) {
    double T = math::clamp(temperature_k, 220.0, 4000.0);
    double bf = math::clamp(burned_fraction, 0.0, 1.0);
    // Polynomial fit to JANAF air + stoichiometric hydrocarbon combustion products
    double tau = T / 1000.0;
    double cp_air = 975.0 + 135.0 * tau + 48.0 * tau * tau - 12.5 * tau * tau * tau;
    double cp_exh = 1015.0 + 185.0 * tau + 52.0 * tau * tau - 14.0 * tau * tau * tau;
    double cp = math::lerp(cp_air, cp_exh, bf);
    double R = math::lerp(287.058, 289.2, bf);
    double cv = std::max(500.0, cp - R);
    cp = cv + R;
    return {R, cp, cv, cp / cv};
}

double orifice_mass_flow(
    double pressure_a_pa, double temp_a_k,
    double pressure_b_pa, double temp_b_k,
    double area_m2, double discharge_coeff,
    double gamma, double R)
{
    if (area_m2 <= 1e-12 || discharge_coeff <= 0.0) return 0.0;
    double dp = pressure_a_pa - pressure_b_pa;
    if (std::abs(dp) < 1e-3) return 0.0;

    double sign = (dp >= 0.0) ? 1.0 : -1.0;
    double pu = std::max(pressure_a_pa, pressure_b_pa);
    double pd = std::max(100.0, std::min(pressure_a_pa, pressure_b_pa));
    double tu = (dp >= 0.0) ? std::max(temp_a_k, 100.0) : std::max(temp_b_k, 100.0);
    if (pu <= 100.0) return 0.0;

    double pr = math::clamp(pd / pu, 0.0, 1.0);
    double g_crit = std::pow(2.0 / (gamma + 1.0), gamma / (gamma - 1.0));

    double psi = 0.0;
    if (pr <= g_crit) {
        // Choked sonic flow
        psi = std::sqrt(gamma * std::pow(2.0 / (gamma + 1.0), (gamma + 1.0) / (gamma - 1.0)));
    } else {
        double term = std::pow(pr, 2.0 / gamma) - std::pow(pr, (gamma + 1.0) / gamma);
        psi = std::sqrt(std::max(0.0, (2.0 * gamma / (gamma - 1.0)) * term));
    }

    return sign * discharge_coeff * area_m2 * (pu / std::sqrt(R * tu)) * psi;
}

void wiebe_combustion(
    double angle_since_ign_rad, double duration_rad,
    double wiebe_a, double wiebe_m,
    double& out_fraction, double& out_rate_per_rad)
{
    if (angle_since_ign_rad <= 0.0 || duration_rad <= 1e-9) {
        out_fraction = 0.0;
        out_rate_per_rad = 0.0;
        return;
    }
    if (angle_since_ign_rad >= duration_rad) {
        out_fraction = 1.0;
        out_rate_per_rad = 0.0;
        return;
    }
    double xi = angle_since_ign_rad / duration_rad;
    double exp_term = std::exp(-wiebe_a * std::pow(xi, wiebe_m + 1.0));
    out_fraction = 1.0 - exp_term;
    out_rate_per_rad = (wiebe_a * (wiebe_m + 1.0) / duration_rad) * std::pow(xi, wiebe_m) * exp_term;
}

double woschni_htc(
    double bore_m, double pressure_pa, double temp_k,
    double mean_piston_speed_ms, double p_motored_pa,
    double ref_p_pa, double ref_v_m3, double ref_t_k,
    double volume_m3, bool combustion_active)
{
    double p_kpa = std::max(pressure_pa * 1e-3, 1.0);
    double T = std::max(temp_k, 200.0);
    double c1 = 2.28;
    double c2 = combustion_active ? 3.24e-3 : 0.0;
    double p_diff = std::max(0.0, pressure_pa - p_motored_pa);
    double w_comb = c2 * (volume_m3 * ref_t_k / (std::max(ref_p_pa, 1000.0) * std::max(ref_v_m3, 1e-9))) * p_diff;
    double w = std::max(0.5, c1 * mean_piston_speed_ms + w_comb);
    return 3.26 * std::pow(std::max(bore_m, 0.01), -0.2) * std::pow(p_kpa, 0.8) * std::pow(T, -0.55) * std::pow(w, 0.8);
}

} // namespace thermo
} // namespace nogravity
