#include "nogravity/nogravity.hpp"
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <vector>

using namespace nogravity;

#define CHECK(cond) do { \
    if (!(cond)) { \
        std::cerr << "FAIL [" << __FILE__ << ":" << __LINE__ << "]: " #cond "\n"; \
        return 1; \
    } \
} while (0)

int main() {
    // 1. Incompressible Navier-Stokes 2D MAC wind tunnel around cylinder
    {
        FluidConfig2D cfg;
        cfg.nx = 96;
        cfg.ny = 48;
        cfg.dx = 0.05;
        cfg.inlet_velocity = 5.0;
        cfg.pressure_iterations = 80;
        cfg.boundary_mode = DomainBoundaryMode::WindTunnel;
        Fluid2D f(cfg);
        f.set_solid_circle(1.5, 1.2, 0.25);
        f.spawn_tracers(10, 0.2, 0.2, 2.2);

        for (int i = 0; i < 40; ++i) {
            f.add_dye(0.25, 1.2, 0.15, 0.5);
            f.step(0.004);
        }
        double div = f.max_divergence();
        std::cout << "[Fluid2D] max_divergence = " << div << "\n";
        CHECK(std::isfinite(div) && div < 0.5);

        // Velocity above cylinder should accelerate (> inlet_velocity)
        Vec2 v_top = f.sample_velocity(1.5, 1.6);
        std::cout << "[Fluid2D] v_top = (" << v_top.x << ", " << v_top.y << ")\n";
        CHECK(v_top.x > cfg.inlet_velocity);
    }

    // 2. Incompressible Navier-Stokes 3D MAC wind tunnel around sphere
    {
        FluidConfig3D cfg;
        cfg.nx = 40;
        cfg.ny = 20;
        cfg.nz = 20;
        cfg.dx = 0.1;
        cfg.inlet_velocity = 4.0;
        cfg.pressure_iterations = 40;
        Fluid3D f3(cfg);
        f3.set_solid_sphere(1.2, 1.0, 1.0, 0.35);
        for (int i = 0; i < 15; ++i) f3.step(0.01);
        double div3 = f3.max_divergence();
        std::cout << "[Fluid3D] max_divergence = " << div3 << "\n";
        CHECK(std::isfinite(div3) && div3 < 0.5);
    }

    // 3. LBM2D Re=100 Circular Cylinder Benchmark (textbook Cd ~ 1.35)
    {
        LBMConfig2D lcfg;
        lcfg.nx = 300;
        lcfg.ny = 150;
        lcfg.u_inlet = 0.08;
        lcfg.nu_lattice = 0.016; // D = 20 -> Re = 0.08 * 20 / 0.016 = 100
        lcfg.smagorinsky_cs = 0.0;
        lcfg.moving_ground = false;
        LBM2D cyl(lcfg);
        cyl.set_solid_circle(75.0, 75.0, 10.0);
        cyl.reset();
        double cd_sum = 0.0;
        int samples = 0;
        for (int s = 1; s <= 3500; ++s) {
            cyl.step(1);
            if (s > 2000 && s % 25 == 0) {
                cd_sum += cyl.compute_aero_metrics(20.0, 75.0, 75.0).cd;
                ++samples;
            }
        }
        double cd_avg = cd_sum / samples;
        std::cout << "[LBM2D Cylinder Re=100] avg Cd=" << cd_avg << "\n";
        CHECK(std::isfinite(cd_avg) && cd_avg > 1.0 && cd_avg < 1.8);
    }

    // 4. 2D Car Wind Tunnel (LBM D2Q9 + Smagorinsky LES)
    {
        WindTunnelConfig2D cfg;
        cfg.length_m = 18.0;
        cfg.height_m = 7.5;
        cfg.nx = 240;
        cfg.ny = 100;
        cfg.wind_speed_ms = 30.0;
        cfg.moving_ground = true;

        AeroTunnel2D tunnel(cfg);
        tunnel.add_car_profile(CarBodyStyle::Fastback, 4.0, 4.4, 1.35, 0.22);
        tunnel.finalize_geometry();
        tunnel.step_lattice(1500);

        auto tel = tunnel.telemetry();
        std::cout << "[Aero2D Fastback] Re=" << tel.reynolds_number
                  << " Cd=" << tel.cd << " Cl=" << tel.cl
                  << " max_speed=" << tel.max_speed_ms << " m/s\n";

        CHECK(std::isfinite(tel.cd) && tel.cd > 0.2 && tel.cd < 3.5);
        CHECK(std::isfinite(tel.cl));
        CHECK(tel.max_speed_ms > cfg.wind_speed_ms * 1.1);

        // Stagnation pressure near front bumper should be higher than roof
        double cp_front = tunnel.pressure_coeff(3.85, 0.50);
        double cp_roof = tunnel.pressure_coeff(6.0, 1.75);
        std::cout << "[Aero2D Fastback] Cp_front=" << cp_front << " Cp_roof=" << cp_roof << "\n";
        CHECK(cp_front > cp_roof);

        auto lines = tunnel.compute_streamlines({{0.5, 0.5}, {0.5, 1.2}, {0.5, 2.0}}, 250, 0.06);
        CHECK(lines.size() == 3 && lines[1].size() > 20);
    }

    // 5. 3D Car Wind Tunnel (LBM D3Q19) + STL Voxelizer
    {
        WindTunnelConfig3D cfg;
        cfg.length_m = 12.0;
        cfg.height_m = 4.0;
        cfg.width_m = 5.0;
        cfg.nx = 96;
        cfg.ny = 32;
        cfg.nz = 40;
        cfg.wind_speed_ms = 30.0;

        AeroTunnel3D t3(cfg);
        t3.add_car_sdf(CarBodyStyle::Fastback, 2.5, 4.2, 1.8, 1.3, 0.2);
        t3.finalize_geometry();
        t3.step_lattice(400);

        auto tel = t3.telemetry();
        std::cout << "[Aero3D Fastback] Area=" << tel.frontal_area_m2
                  << " m^2 Cd=" << tel.cd << " Cl=" << tel.cl
                  << " Drag=" << tel.force_n.x << " N\n";
        CHECK(std::isfinite(tel.cd) && tel.cd > 0.1 && tel.cd < 4.0);
        CHECK(tel.frontal_area_m2 > 1.0 && tel.frontal_area_m2 < 4.0);

        // Test ASCII STL loader + voxelizer with a unit box
        std::string tmp_stl = "/tmp/nogravity_test_box.stl";
        {
            std::ofstream s(tmp_stl);
            auto tri = [&](Vec3 a, Vec3 b, Vec3 c) {
                s << "facet normal 0 0 0\n  outer loop\n"
                  << "    vertex " << a.x << " " << a.y << " " << a.z << "\n"
                  << "    vertex " << b.x << " " << b.y << " " << b.z << "\n"
                  << "    vertex " << c.x << " " << c.y << " " << c.z << "\n"
                  << "  endloop\nendfacet\n";
            };
            s << "solid box\n";
            Vec3 p000{0,0,0}, p100{2,0,0}, p110{2,1,0}, p010{0,1,0};
            Vec3 p001{0,0,1}, p101{2,0,1}, p111{2,1,1}, p011{0,1,1};
            tri(p000,p010,p011); tri(p000,p011,p001); // -X
            tri(p100,p111,p110); tri(p100,p101,p111); // +X
            tri(p000,p101,p100); tri(p000,p001,p101); // -Y
            tri(p010,p110,p111); tri(p010,p111,p011); // +Y
            tri(p000,p100,p110); tri(p000,p110,p010); // -Z
            tri(p001,p111,p101); tri(p001,p011,p111); // +Z
            s << "endsolid box\n";
        }
        TriangleMesh mesh;
        CHECK(mesh.load_stl(tmp_stl));
        mesh.translate({2.5, 0.3, 1.25});
        t3.clear_body();
        t3.voxelize_mesh(mesh);
        t3.finalize_geometry();
        t3.step_lattice(60);
        auto tel_stl = t3.telemetry();
        std::cout << "[Aero3D STL Box] Area=" << tel_stl.frontal_area_m2 << " m^2 Cd=" << tel_stl.cd << "\n";
        CHECK(tel_stl.frontal_area_m2 > 0.4);
        CHECK(std::isfinite(tel_stl.cd) && tel_stl.cd > 0.1);
        std::remove(tmp_stl.c_str());
    }

    std::cout << "test_fluids: ALL PASSED\n";
    return 0;
}
