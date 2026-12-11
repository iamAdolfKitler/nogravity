#pragma once

#include "nogravity/core/field.hpp"
#include "nogravity/core/types.hpp"
#include <cstdint>
#include <vector>

namespace nogravity {

enum class DomainBoundaryMode : std::uint8_t {
    ClosedBox = 0,
    WindTunnel = 1,
    LidDrivenCavity = 2
};

struct FluidConfig2D {
    int nx = 192;
    int ny = 96;
    double dx = 0.02;                   // meters per cell
    double viscosity = 1.5e-5;          // kinematic viscosity (m^2/s)
    double density = 1.225;             // kg/m^3
    double vorticity_confinement = 0.5;
    double buoyancy = 0.0;
    double inlet_velocity = 0.0;        // m/s (for WindTunnel or LidDrivenCavity top wall)
    double sor_omega = 1.75;
    int pressure_iterations = 60;
    DomainBoundaryMode boundary_mode = DomainBoundaryMode::WindTunnel;
};

struct TracerParticle2D {
    double x = 0.0, y = 0.0; // world coordinates (meters)
    double age = 0.0;
};

class Fluid2D {
public:
    explicit Fluid2D(const FluidConfig2D& cfg = {});

    void reset();
    void step(double dt);

    void clear_solids();
    void set_solid(int x, int y, bool s);
    void set_solid_circle(double wx, double wy, double radius_m);
    void set_solid_rect(double x0_m, double y0_m, double x1_m, double y1_m);

    void add_dye(double wx, double wy, double radius_m, double amount);
    void add_force(double wx, double wy, double radius_m, double fx, double fy);

    // Tracer particles for streamline / streakline visualization
    void spawn_tracers(int count, double x_m, double y0_m, double y1_m);
    void clear_tracers() { tracers_.clear(); }
    const std::vector<TracerParticle2D>& tracers() const { return tracers_; }

    // Queries
    int nx() const { return cfg_.nx; }
    int ny() const { return cfg_.ny; }
    double dx() const { return cfg_.dx; }
    const FluidConfig2D& config() const { return cfg_; }

    Vec2 sample_velocity(double wx, double wy) const; // world coords in meters
    double sample_pressure(double wx, double wy) const;
    double sample_dye(double wx, double wy) const;
    double cell_ux(int x, int y) const;
    double cell_uy(int x, int y) const;
    double cell_pressure(int x, int y) const { return p_(x, y); }
    double cell_vorticity(int x, int y) const;
    double max_divergence() const;

    const Grid2D<FluidReal>& pressure_grid() const { return p_; }
    const Grid2D<FluidReal>& dye_grid() const { return dye_; }
    const Grid2D<std::uint8_t>& solid_grid() const { return solid_; }

private:
    void apply_boundary_conditions();
    void advect_maccormack_u(double dt);
    void advect_maccormack_v(double dt);
    void advect_dye(double dt);
    void apply_vorticity_confinement(double dt);
    void diffuse_velocity(double dt);
    void project_pressure(double dt);
    void advect_tracers(double dt);

    FluidConfig2D cfg_;
    // MAC staggered velocities:
    // u: (nx + 1) x ny, located at (i * dx, (j + 0.5) * dx)
    // v: nx x (ny + 1), located at ((i + 0.5) * dx, j * dx)
    Grid2D<FluidReal> u_, u_tmp_, u_hat_;
    Grid2D<FluidReal> v_, v_tmp_, v_hat_;
    Grid2D<FluidReal> p_, div_;
    Grid2D<FluidReal> dye_, dye_tmp_;
    Grid2D<FluidReal> vort_;
    Grid2D<std::uint8_t> solid_;
    std::vector<TracerParticle2D> tracers_;
};

// -----------------------------------------------------------------------------
// 3D MAC Staggered Incompressible Navier-Stokes Solver
// -----------------------------------------------------------------------------
struct FluidConfig3D {
    int nx = 64;
    int ny = 32;
    int nz = 32;
    double dx = 0.05;
    double viscosity = 1.5e-5;
    double density = 1.225;
    double vorticity_confinement = 0.3;
    double inlet_velocity = 10.0;
    double sor_omega = 1.7;
    int pressure_iterations = 40;
    DomainBoundaryMode boundary_mode = DomainBoundaryMode::WindTunnel;
};

class Fluid3D {
public:
    explicit Fluid3D(const FluidConfig3D& cfg = {});

    void reset();
    void step(double dt);

    void clear_solids();
    void set_solid(int x, int y, int z, bool s);
    void set_solid_sphere(double wx, double wy, double wz, double r_m);
    void set_solid_box(double x0_m, double y0_m, double z0_m, double x1_m, double y1_m, double z1_m);

    int nx() const { return cfg_.nx; }
    int ny() const { return cfg_.ny; }
    int nz() const { return cfg_.nz; }
    double dx() const { return cfg_.dx; }

    Vec3 sample_velocity(double wx, double wy, double wz) const;
    double cell_pressure(int x, int y, int z) const { return p_(x, y, z); }
    double max_divergence() const;

    const Grid3D<FluidReal>& pressure_grid() const { return p_; }
    const Grid3D<std::uint8_t>& solid_grid() const { return solid_; }

private:
    void apply_boundary_conditions();
    void advect_velocities(double dt);
    void project_pressure(double dt);

    FluidConfig3D cfg_;
    Grid3D<FluidReal> u_, u_tmp_;
    Grid3D<FluidReal> v_, v_tmp_;
    Grid3D<FluidReal> w_, w_tmp_;
    Grid3D<FluidReal> p_, div_;
    Grid3D<std::uint8_t> solid_;
};

} // namespace nogravity
