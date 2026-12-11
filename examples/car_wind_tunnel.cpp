#include "nogravity/nogravity.hpp"
#include <chrono>
#include <iostream>

using namespace nogravity;

int main() {
    std::cout << "=== NoGravity Car Aerodynamics Wind Tunnel Demo ===\n";

    // 1. 2D High-resolution Car Comparison (Sedan vs Fastback vs SportsGT vs AhmedBody)
    struct Case { const char* name; CarBodyStyle style; };
    Case cases[] = {
        {"Sedan", CarBodyStyle::Sedan},
        {"Fastback", CarBodyStyle::Fastback},
        {"SportsGT", CarBodyStyle::SportsGT},
        {"Ahmed25", CarBodyStyle::AhmedBody}
    };

    for (const auto& c : cases) {
        WindTunnelConfig2D cfg;
        cfg.length_m = 20.0;
        cfg.height_m = 8.0;
        cfg.nx = 320;
        cfg.ny = 128;
        cfg.wind_speed_ms = 36.0; // ~130 km/h
        cfg.moving_ground = true;

        AeroTunnel2D tunnel(cfg);
        tunnel.add_car_profile(c.style, 4.5, 4.5, 1.35, 0.22, 25.0);
        tunnel.finalize_geometry();

        auto t0 = std::chrono::steady_clock::now();
        tunnel.step_lattice(1800);
        auto t1 = std::chrono::steady_clock::now();
        double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

        auto tel = tunnel.telemetry();
        std::cout << c.name << ": Cd=" << tel.cd << " Cl=" << tel.cl
                  << " Drag=" << tel.drag_n_per_m << " N/m"
                  << " Lift=" << tel.lift_n_per_m << " N/m"
                  << " MaxV=" << tel.max_speed_ms << " m/s"
                  << " (" << ms << " ms for 1000 LBM steps)\n";

        if (c.style == CarBodyStyle::SportsGT) {
            tunnel.export_ppm("/tmp/car_sportsgt_speed.ppm", 0);
            tunnel.export_ppm("/tmp/car_sportsgt_vort.ppm", 1);
            tunnel.export_vtk("/tmp/car_sportsgt_2d.vtk");
        }
    }

    // 2. 3D Fastback Car Wind Tunnel
    WindTunnelConfig3D cfg3;
    cfg3.length_m = 13.0;
    cfg3.height_m = 4.2;
    cfg3.width_m = 5.2;
    cfg3.nx = 104;
    cfg3.ny = 34;
    cfg3.nz = 42;
    cfg3.wind_speed_ms = 36.0;

    AeroTunnel3D t3(cfg3);
    t3.add_car_sdf(CarBodyStyle::Fastback, 2.8, 4.4, 1.85, 1.32, 0.2);
    t3.finalize_geometry();

    auto t0 = std::chrono::steady_clock::now();
    t3.step_lattice(450);
    auto t1 = std::chrono::steady_clock::now();
    double ms3 = std::chrono::duration<double, std::milli>(t1 - t0).count();

    auto tel3 = t3.telemetry();
    std::cout << "\n[3D Fastback] FrontalArea=" << tel3.frontal_area_m2 << " m^2"
              << " Re=" << tel3.reynolds_number
              << " Cd=" << tel3.cd << " Cl=" << tel3.cl
              << " Drag=" << tel3.force_n.x << " N"
              << " Lift=" << tel3.force_n.y << " N"
              << " (" << ms3 << " ms for 300 D3Q19 steps)\n";
    t3.export_midplane_ppm("/tmp/car_fastback_3d_midplane.ppm");
    t3.export_vtk("/tmp/car_fastback_3d.vtk");
    return 0;
}
