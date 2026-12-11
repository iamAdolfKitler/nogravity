#include "nogravity/fluids/navier_stokes.hpp"
#include "nogravity/core/math.hpp"
#include "nogravity/core/thread_pool.hpp"
#include <algorithm>
#include <cmath>
#include <random>

namespace nogravity {

// =============================================================================
// Fluid2D (MAC Staggered Incompressible Navier-Stokes)
// =============================================================================

Fluid2D::Fluid2D(const FluidConfig2D& cfg) : cfg_(cfg) {
    u_.resize(cfg_.nx + 1, cfg_.ny, 0.0f);
    u_tmp_.resize(cfg_.nx + 1, cfg_.ny, 0.0f);
    u_hat_.resize(cfg_.nx + 1, cfg_.ny, 0.0f);
    v_.resize(cfg_.nx, cfg_.ny + 1, 0.0f);
    v_tmp_.resize(cfg_.nx, cfg_.ny + 1, 0.0f);
    v_hat_.resize(cfg_.nx, cfg_.ny + 1, 0.0f);
    p_.resize(cfg_.nx, cfg_.ny, 0.0f);
    div_.resize(cfg_.nx, cfg_.ny, 0.0f);
    dye_.resize(cfg_.nx, cfg_.ny, 0.0f);
    dye_tmp_.resize(cfg_.nx, cfg_.ny, 0.0f);
    vort_.resize(cfg_.nx, cfg_.ny, 0.0f);
    solid_.resize(cfg_.nx, cfg_.ny, 0);
    reset();
}

void Fluid2D::reset() {
    p_.fill(0.0f);
    div_.fill(0.0f);
    dye_.fill(0.0f);
    v_.fill(0.0f);
    if (cfg_.boundary_mode == DomainBoundaryMode::WindTunnel) {
        u_.fill(static_cast<FluidReal>(cfg_.inlet_velocity));
    } else {
        u_.fill(0.0f);
    }
    tracers_.clear();
    apply_boundary_conditions();
}

void Fluid2D::clear_solids() { solid_.fill(0); }

void Fluid2D::set_solid(int x, int y, bool s) {
    if (x >= 0 && x < cfg_.nx && y >= 0 && y < cfg_.ny) {
        solid_(x, y) = s ? 1 : 0;
    }
}

void Fluid2D::set_solid_circle(double wx, double wy, double radius_m) {
    double inv_dx = 1.0 / cfg_.dx;
    double cx = wx * inv_dx - 0.5;
    double cy = wy * inv_dx - 0.5;
    double r = radius_m * inv_dx;
    double r2 = r * r;
    for (int y = 0; y < cfg_.ny; ++y) {
        for (int x = 0; x < cfg_.nx; ++x) {
            double dx = x - cx, dy = y - cy;
            if (dx * dx + dy * dy <= r2) solid_(x, y) = 1;
        }
    }
}

void Fluid2D::set_solid_rect(double x0_m, double y0_m, double x1_m, double y1_m) {
    double inv_dx = 1.0 / cfg_.dx;
    int ix0 = std::max(0, static_cast<int>(std::floor(x0_m * inv_dx)));
    int iy0 = std::max(0, static_cast<int>(std::floor(y0_m * inv_dx)));
    int ix1 = std::min(cfg_.nx - 1, static_cast<int>(std::ceil(x1_m * inv_dx)));
    int iy1 = std::min(cfg_.ny - 1, static_cast<int>(std::ceil(y1_m * inv_dx)));
    for (int y = iy0; y <= iy1; ++y) {
        for (int x = ix0; x <= ix1; ++x) solid_(x, y) = 1;
    }
}

void Fluid2D::add_dye(double wx, double wy, double radius_m, double amount) {
    double inv_dx = 1.0 / cfg_.dx;
    double cx = wx * inv_dx - 0.5;
    double cy = wy * inv_dx - 0.5;
    double r = radius_m * inv_dx;
    double r2 = r * r;
    int x0 = std::max(0, static_cast<int>(std::floor(cx - r)));
    int x1 = std::min(cfg_.nx - 1, static_cast<int>(std::ceil(cx + r)));
    int y0 = std::max(0, static_cast<int>(std::floor(cy - r)));
    int y1 = std::min(cfg_.ny - 1, static_cast<int>(std::ceil(cy + r)));
    for (int y = y0; y <= y1; ++y) {
        for (int x = x0; x <= x1; ++x) {
            if (solid_(x, y)) continue;
            double d2 = (x - cx) * (x - cx) + (y - cy) * (y - cy);
            if (d2 <= r2) {
                double w = 1.0 - std::sqrt(d2) / std::max(r, 1e-6);
                dye_(x, y) = static_cast<FluidReal>(std::min(10.0, dye_(x, y) + amount * w));
            }
        }
    }
}

void Fluid2D::add_force(double wx, double wy, double radius_m, double fx, double fy) {
    double inv_dx = 1.0 / cfg_.dx;
    double r = radius_m * inv_dx;
    double r2 = r * r;
    double cx = wx * inv_dx, cy = wy * inv_dx;
    int x0 = std::max(1, static_cast<int>(std::floor(cx - r)));
    int x1 = std::min(cfg_.nx - 1, static_cast<int>(std::ceil(cx + r)));
    int y0 = std::max(1, static_cast<int>(std::floor(cy - r)));
    int y1 = std::min(cfg_.ny - 2, static_cast<int>(std::ceil(cy + r)));
    for (int y = y0; y <= y1; ++y) {
        for (int x = x0; x <= x1; ++x) {
            double d2 = (x - cx) * (x - cx) + (y - cy) * (y - cy);
            if (d2 <= r2) {
                u_(x, y) += static_cast<FluidReal>(fx);
                v_(x, y) += static_cast<FluidReal>(fy);
            }
        }
    }
}

void Fluid2D::spawn_tracers(int count, double x_m, double y0_m, double y1_m) {
    for (int i = 0; i < count; ++i) {
        double t = (count > 1) ? static_cast<double>(i) / (count - 1) : 0.5;
        tracers_.push_back({x_m, y0_m + t * (y1_m - y0_m), 0.0});
    }
}

Vec2 Fluid2D::sample_velocity(double wx, double wy) const {
    double inv_dx = 1.0 / cfg_.dx;
    double gx = wx * inv_dx;
    double gy = wy * inv_dx;
    double ux_s = u_.sample_bilinear(gx, gy - 0.5);
    double uy_s = v_.sample_bilinear(gx - 0.5, gy);
    return {ux_s, uy_s};
}

double Fluid2D::sample_pressure(double wx, double wy) const {
    double inv_dx = 1.0 / cfg_.dx;
    return p_.sample_bilinear(wx * inv_dx - 0.5, wy * inv_dx - 0.5);
}

double Fluid2D::sample_dye(double wx, double wy) const {
    double inv_dx = 1.0 / cfg_.dx;
    return dye_.sample_bilinear(wx * inv_dx - 0.5, wy * inv_dx - 0.5);
}

double Fluid2D::cell_ux(int x, int y) const {
    return 0.5 * (u_(x, y) + u_(x + 1, y));
}

double Fluid2D::cell_uy(int x, int y) const {
    return 0.5 * (v_(x, y) + v_(x, y + 1));
}

double Fluid2D::cell_vorticity(int x, int y) const {
    if (x <= 0 || x >= cfg_.nx - 1 || y <= 0 || y >= cfg_.ny - 1) return 0.0;
    double dvdx = (cell_uy(x + 1, y) - cell_uy(x - 1, y)) / (2.0 * cfg_.dx);
    double dudy = (cell_ux(x, y + 1) - cell_ux(x, y - 1)) / (2.0 * cfg_.dx);
    return dvdx - dudy;
}

double Fluid2D::max_divergence() const {
    double max_d = 0.0;
    double inv_dx = 1.0 / cfg_.dx;
    for (int y = 0; y < cfg_.ny; ++y) {
        for (int x = 0; x < cfg_.nx; ++x) {
            if (solid_(x, y)) continue;
            double d = std::abs((u_(x + 1, y) - u_(x, y) + v_(x, y + 1) - v_(x, y)) * inv_dx);
            if (d > max_d) max_d = d;
        }
    }
    return max_d;
}

void Fluid2D::apply_boundary_conditions() {
    const int nx = cfg_.nx, ny = cfg_.ny;

    // Zero velocities touching solid faces
    for (int y = 0; y < ny; ++y) {
        for (int x = 0; x < nx; ++x) {
            if (solid_(x, y)) {
                u_(x, y) = 0.0f;
                u_(x + 1, y) = 0.0f;
                v_(x, y) = 0.0f;
                v_(x, y + 1) = 0.0f;
            }
        }
    }

    if (cfg_.boundary_mode == DomainBoundaryMode::WindTunnel) {
        // Left inlet: u = inlet_velocity, v = 0
        for (int y = 0; y < ny; ++y) {
            u_(0, y) = solid_(0, y) ? 0.0f : static_cast<FluidReal>(cfg_.inlet_velocity);
            if (y < ny) v_(0, y) = 0.0f;
        }
        // Right outlet: zero-gradient u, v
        for (int y = 0; y < ny; ++y) {
            u_(nx, y) = u_(nx - 1, y);
        }
        // Bottom & Top tunnel walls: free-slip (v = 0)
        for (int x = 0; x < nx; ++x) {
            v_(x, 0) = 0.0f;
            v_(x, ny) = 0.0f;
        }
    } else if (cfg_.boundary_mode == DomainBoundaryMode::LidDrivenCavity) {
        for (int y = 0; y < ny; ++y) {
            u_(0, y) = 0.0f;
            u_(nx, y) = 0.0f;
        }
        for (int x = 0; x < nx; ++x) {
            v_(x, 0) = 0.0f;
            v_(x, ny) = 0.0f;
        }
        // Top lid velocity enforced by tangential shear in diffusion / explicit top row
        for (int x = 1; x < nx; ++x) {
            u_(x, ny - 1) = static_cast<FluidReal>(cfg_.inlet_velocity);
        }
    } else { // ClosedBox
        for (int y = 0; y < ny; ++y) {
            u_(0, y) = 0.0f;
            u_(nx, y) = 0.0f;
        }
        for (int x = 0; x < nx; ++x) {
            v_(x, 0) = 0.0f;
            v_(x, ny) = 0.0f;
        }
    }
}

void Fluid2D::advect_maccormack_u(double dt) {
    const int nx = cfg_.nx, ny = cfg_.ny;
    const double inv_dx = 1.0 / cfg_.dx;
    const double scale = dt * inv_dx;

    // Forward semi-Lagrangian step -> u_hat_
    ThreadPool::global().parallel_for(0, static_cast<std::size_t>(ny), [&](std::size_t yb, std::size_t ye) {
        for (int j = static_cast<int>(yb); j < static_cast<int>(ye); ++j) {
            for (int i = 1; i < nx; ++i) {
                double u_val = u_(i, j);
                double v_val = 0.25 * (v_(i - 1, j) + v_(i, j) + v_(i - 1, j + 1) + v_(i, j + 1));
                double sx = i - u_val * scale;
                double sy = j - v_val * scale;
                u_hat_(i, j) = u_.sample_bilinear(sx, sy);
            }
        }
    }, 8);
    for (int j = 0; j < ny; ++j) {
        u_hat_(0, j) = u_(0, j);
        u_hat_(nx, j) = u_(nx, j);
    }

    // Backward + MacCormack correction with min-max limiter -> u_tmp_
    ThreadPool::global().parallel_for(0, static_cast<std::size_t>(ny), [&](std::size_t yb, std::size_t ye) {
        for (int j = static_cast<int>(yb); j < static_cast<int>(ye); ++j) {
            for (int i = 1; i < nx; ++i) {
                if (solid_(i - 1, j) || solid_(i, j)) {
                    u_tmp_(i, j) = 0.0f;
                    continue;
                }
                double u_val = u_(i, j);
                double v_val = 0.25 * (v_(i - 1, j) + v_(i, j) + v_(i - 1, j + 1) + v_(i, j + 1));
                double sx = std::max(0.0, std::min(static_cast<double>(nx), i - u_val * scale));
                double sy = std::max(0.0, std::min(static_cast<double>(ny - 1), j - v_val * scale));

                double back_x = sx + u_val * scale;
                double back_y = sy + v_val * scale;
                double u_back = u_hat_.sample_bilinear(back_x, back_y);
                double val = u_hat_(i, j) + 0.5 * (u_(i, j) - u_back);

                int x0 = std::min(static_cast<int>(sx), nx - 1);
                int y0 = std::min(static_cast<int>(sy), ny - 2);
                int x1 = std::min(x0 + 1, nx);
                int y1 = std::min(y0 + 1, ny - 1);
                double lo = std::min({u_(x0, y0), u_(x1, y0), u_(x0, y1), u_(x1, y1)});
                double hi = std::max({u_(x0, y0), u_(x1, y0), u_(x0, y1), u_(x1, y1)});
                if (val < lo || val > hi) val = u_hat_(i, j);
                u_tmp_(i, j) = static_cast<FluidReal>(val);
            }
        }
    }, 8);
    u_.swap(u_tmp_);
}

void Fluid2D::advect_maccormack_v(double dt) {
    const int nx = cfg_.nx, ny = cfg_.ny;
    const double inv_dx = 1.0 / cfg_.dx;
    const double scale = dt * inv_dx;

    ThreadPool::global().parallel_for(1, static_cast<std::size_t>(ny), [&](std::size_t yb, std::size_t ye) {
        for (int j = static_cast<int>(yb); j < static_cast<int>(ye); ++j) {
            for (int i = 0; i < nx; ++i) {
                double u_val = 0.25 * (u_(i, j - 1) + u_(i + 1, j - 1) + u_(i, j) + u_(i + 1, j));
                double v_val = v_(i, j);
                double sx = i - u_val * scale;
                double sy = j - v_val * scale;
                v_hat_(i, j) = v_.sample_bilinear(sx, sy);
            }
        }
    }, 8);
    for (int i = 0; i < nx; ++i) {
        v_hat_(i, 0) = v_(i, 0);
        v_hat_(i, ny) = v_(i, ny);
    }

    ThreadPool::global().parallel_for(1, static_cast<std::size_t>(ny), [&](std::size_t yb, std::size_t ye) {
        for (int j = static_cast<int>(yb); j < static_cast<int>(ye); ++j) {
            for (int i = 0; i < nx; ++i) {
                if (solid_(i, j - 1) || solid_(i, j)) {
                    v_tmp_(i, j) = 0.0f;
                    continue;
                }
                double u_val = 0.25 * (u_(i, j - 1) + u_(i + 1, j - 1) + u_(i, j) + u_(i + 1, j));
                double v_val = v_(i, j);
                double sx = std::max(0.0, std::min(static_cast<double>(nx - 1), i - u_val * scale));
                double sy = std::max(0.0, std::min(static_cast<double>(ny), j - v_val * scale));

                double back_x = sx + u_val * scale;
                double back_y = sy + v_val * scale;
                double v_back = v_hat_.sample_bilinear(back_x, back_y);
                double val = v_hat_(i, j) + 0.5 * (v_(i, j) - v_back);

                int x0 = std::min(static_cast<int>(sx), nx - 2);
                int y0 = std::min(static_cast<int>(sy), ny - 1);
                int x1 = std::min(x0 + 1, nx - 1);
                int y1 = std::min(y0 + 1, ny);
                double lo = std::min({v_(x0, y0), v_(x1, y0), v_(x0, y1), v_(x1, y1)});
                double hi = std::max({v_(x0, y0), v_(x1, y0), v_(x0, y1), v_(x1, y1)});
                if (val < lo || val > hi) val = v_hat_(i, j);
                v_tmp_(i, j) = static_cast<FluidReal>(val);
            }
        }
    }, 8);
    v_.swap(v_tmp_);
}

void Fluid2D::advect_dye(double dt) {
    const int nx = cfg_.nx, ny = cfg_.ny;
    const double scale = dt / cfg_.dx;
    ThreadPool::global().parallel_for(0, static_cast<std::size_t>(ny), [&](std::size_t yb, std::size_t ye) {
        for (int j = static_cast<int>(yb); j < static_cast<int>(ye); ++j) {
            for (int i = 0; i < nx; ++i) {
                if (solid_(i, j)) { dye_tmp_(i, j) = 0.0f; continue; }
                double u_c = cell_ux(i, j);
                double v_c = cell_uy(i, j);
                dye_tmp_(i, j) = dye_.sample_bilinear(i - u_c * scale, j - v_c * scale);
            }
        }
    }, 8);
    dye_.swap(dye_tmp_);
}

void Fluid2D::apply_vorticity_confinement(double dt) {
    if (cfg_.vorticity_confinement <= 0.0) return;
    const int nx = cfg_.nx, ny = cfg_.ny;
    for (int y = 1; y < ny - 1; ++y) {
        for (int x = 1; x < nx - 1; ++x) {
            vort_(x, y) = solid_(x, y) ? 0.0f : static_cast<FluidReal>(cell_vorticity(x, y));
        }
    }
    const double eps = cfg_.vorticity_confinement * cfg_.dx * dt;
    const double inv_2dx = 0.5 / cfg_.dx;
    for (int y = 2; y < ny - 2; ++y) {
        for (int x = 2; x < nx - 2; ++x) {
            if (solid_(x, y)) continue;
            double dw_dx = (std::abs(vort_(x + 1, y)) - std::abs(vort_(x - 1, y))) * inv_2dx;
            double dw_dy = (std::abs(vort_(x, y + 1)) - std::abs(vort_(x, y - 1))) * inv_2dx;
            double len = std::sqrt(dw_dx * dw_dx + dw_dy * dw_dy) + 1e-9;
            double nx_v = dw_dx / len;
            double ny_v = dw_dy / len;
            double w = vort_(x, y);
            double fx = eps * (ny_v * w);
            double fy = eps * (-nx_v * w);
            u_(x, y) += static_cast<FluidReal>(0.5 * fx);
            u_(x + 1, y) += static_cast<FluidReal>(0.5 * fx);
            v_(x, y) += static_cast<FluidReal>(0.5 * fy);
            v_(x, y + 1) += static_cast<FluidReal>(0.5 * fy);
        }
    }
}

void Fluid2D::diffuse_velocity(double dt) {
    if (cfg_.viscosity <= 0.0) return;
    const int nx = cfg_.nx, ny = cfg_.ny;
    const double a = cfg_.viscosity * dt / (cfg_.dx * cfg_.dx);
    if (a <= 1e-12) return;

    // Implicit Jacobi relaxation (8 iterations) for unconditional stability at any viscosity
    u_tmp_ = u_;
    v_tmp_ = v_;
    double inv_denom = 1.0 / (1.0 + 4.0 * a);
    for (int iter = 0; iter < 8; ++iter) {
        for (int j = 1; j < ny - 1; ++j) {
            for (int i = 1; i < nx; ++i) {
                if (solid_(i - 1, j) || solid_(i, j)) continue;
                u_(i, j) = static_cast<FluidReal>((u_tmp_(i, j) + a * (u_(i - 1, j) + u_(i + 1, j) + u_(i, j - 1) + u_(i, j + 1))) * inv_denom);
            }
        }
        for (int j = 1; j < ny; ++j) {
            for (int i = 1; i < nx - 1; ++i) {
                if (solid_(i, j - 1) || solid_(i, j)) continue;
                v_(i, j) = static_cast<FluidReal>((v_tmp_(i, j) + a * (v_(i - 1, j) + v_(i + 1, j) + v_(i, j - 1) + v_(i, j + 1))) * inv_denom);
            }
        }
        apply_boundary_conditions();
    }
}

void Fluid2D::project_pressure(double dt) {
    const int nx = cfg_.nx, ny = cfg_.ny;
    const double dx = cfg_.dx;
    const double inv_dx = 1.0 / dx;
    const double rhs_scale = cfg_.density * dx / std::max(dt, 1e-9);
    const bool open_outlet = (cfg_.boundary_mode == DomainBoundaryMode::WindTunnel);

    // 1. Compute divergence
    ThreadPool::global().parallel_for(0, static_cast<std::size_t>(ny), [&](std::size_t yb, std::size_t ye) {
        for (int y = static_cast<int>(yb); y < static_cast<int>(ye); ++y) {
            for (int x = 0; x < nx; ++x) {
                if (solid_(x, y)) { div_(x, y) = 0.0f; continue; }
                double d = (u_(x + 1, y) - u_(x, y) + v_(x, y + 1) - v_(x, y)) * inv_dx;
                div_(x, y) = static_cast<FluidReal>(d);
            }
        }
    }, 8);

    // 2. Red-Black SOR pressure Poisson solve: Lap(p) = (rho/dt) * div(u)
    const double omega = cfg_.sor_omega;
    const double coef = cfg_.density * dx * dx / std::max(dt, 1e-9);
    for (int iter = 0; iter < cfg_.pressure_iterations; ++iter) {
        for (int color = 0; color < 2; ++color) {
            ThreadPool::global().parallel_for(0, static_cast<std::size_t>(ny), [&](std::size_t yb, std::size_t ye) {
                for (int y = static_cast<int>(yb); y < static_cast<int>(ye); ++y) {
                    int x_start = (y + color) & 1;
                    for (int x = x_start; x < nx; x += 2) {
                        if (solid_(x, y)) { p_(x, y) = 0.0f; continue; }
                        double sum_p = 0.0;
                        int count = 0;
                        // Left neighbor (note: x=0 is fixed inlet velocity, so Neumann)
                        if (x > 0 && !solid_(x - 1, y)) { sum_p += p_(x - 1, y); ++count; }
                        // Right neighbor
                        if (x < nx - 1) {
                            if (!solid_(x + 1, y)) { sum_p += p_(x + 1, y); ++count; }
                        } else if (open_outlet) {
                            // Dirichlet p = 0 at wind tunnel outlet
                            sum_p += 0.0;
                            ++count;
                        }
                        // Bottom & Top neighbors
                        if (y > 0 && !solid_(x, y - 1)) { sum_p += p_(x, y - 1); ++count; }
                        if (y < ny - 1 && !solid_(x, y + 1)) { sum_p += p_(x, y + 1); ++count; }

                        if (count > 0) {
                            double p_gs = (sum_p - coef * div_(x, y)) / static_cast<double>(count);
                            p_(x, y) = static_cast<FluidReal>((1.0 - omega) * p_(x, y) + omega * p_gs);
                        }
                    }
                }
            }, 8);
        }
    }

    // 3. Subtract pressure gradient
    const double grad_scale = dt / (cfg_.density * dx);
    ThreadPool::global().parallel_for(0, static_cast<std::size_t>(ny), [&](std::size_t yb, std::size_t ye) {
        for (int y = static_cast<int>(yb); y < static_cast<int>(ye); ++y) {
            for (int x = 1; x < nx; ++x) {
                if (solid_(x - 1, y) || solid_(x, y)) { u_(x, y) = 0.0f; continue; }
                u_(x, y) -= static_cast<FluidReal>(grad_scale * (p_(x, y) - p_(x - 1, y)));
            }
            if (open_outlet && !solid_(nx - 1, y)) {
                u_(nx, y) -= static_cast<FluidReal>(grad_scale * (0.0 - p_(nx - 1, y)));
            }
        }
    }, 8);

    ThreadPool::global().parallel_for(1, static_cast<std::size_t>(ny), [&](std::size_t yb, std::size_t ye) {
        for (int y = static_cast<int>(yb); y < static_cast<int>(ye); ++y) {
            for (int x = 0; x < nx; ++x) {
                if (solid_(x, y - 1) || solid_(x, y)) { v_(x, y) = 0.0f; continue; }
                v_(x, y) -= static_cast<FluidReal>(grad_scale * (p_(x, y) - p_(x, y - 1)));
            }
        }
    }, 8);
    (void)rhs_scale;
}

void Fluid2D::advect_tracers(double dt) {
    const double max_x = cfg_.nx * cfg_.dx;
    const double max_y = cfg_.ny * cfg_.dx;
    for (auto& tr : tracers_) {
        Vec2 v1 = sample_velocity(tr.x, tr.y);
        Vec2 mid{tr.x + 0.5 * dt * v1.x, tr.y + 0.5 * dt * v1.y};
        Vec2 v2 = sample_velocity(mid.x, mid.y);
        tr.x += dt * v2.x;
        tr.y += dt * v2.y;
        tr.age += dt;
        if (cfg_.boundary_mode == DomainBoundaryMode::WindTunnel && tr.x > max_x - cfg_.dx) {
            tr.x = cfg_.dx;
            tr.age = 0.0;
        }
        tr.y = math::clamp(tr.y, 0.5 * cfg_.dx, max_y - 0.5 * cfg_.dx);
    }
}

void Fluid2D::step(double dt) {
    if (dt <= 0.0) return;

    // Buoyancy from dye/thermal scalar
    if (cfg_.buoyancy != 0.0) {
        for (int y = 1; y < cfg_.ny; ++y) {
            for (int x = 0; x < cfg_.nx; ++x) {
                if (!solid_(x, y) && !solid_(x, y - 1)) {
                    double d = 0.5 * (dye_(x, y) + dye_(x, y - 1));
                    v_(x, y) += static_cast<FluidReal>(cfg_.buoyancy * d * dt);
                }
            }
        }
    }

    apply_vorticity_confinement(dt);
    apply_boundary_conditions();

    advect_maccormack_u(dt);
    advect_maccormack_v(dt);
    apply_boundary_conditions();

    diffuse_velocity(dt);
    project_pressure(dt);
    apply_boundary_conditions();

    advect_dye(dt);
    advect_tracers(dt);
}

// =============================================================================
// Fluid3D (MAC Staggered Incompressible Navier-Stokes)
// =============================================================================

Fluid3D::Fluid3D(const FluidConfig3D& cfg) : cfg_(cfg) {
    u_.resize(cfg_.nx + 1, cfg_.ny, cfg_.nz, 0.0f);
    u_tmp_.resize(cfg_.nx + 1, cfg_.ny, cfg_.nz, 0.0f);
    v_.resize(cfg_.nx, cfg_.ny + 1, cfg_.nz, 0.0f);
    v_tmp_.resize(cfg_.nx, cfg_.ny + 1, cfg_.nz, 0.0f);
    w_.resize(cfg_.nx, cfg_.ny, cfg_.nz + 1, 0.0f);
    w_tmp_.resize(cfg_.nx, cfg_.ny, cfg_.nz + 1, 0.0f);
    p_.resize(cfg_.nx, cfg_.ny, cfg_.nz, 0.0f);
    div_.resize(cfg_.nx, cfg_.ny, cfg_.nz, 0.0f);
    solid_.resize(cfg_.nx, cfg_.ny, cfg_.nz, 0);
    reset();
}

void Fluid3D::reset() {
    p_.fill(0.0f);
    div_.fill(0.0f);
    v_.fill(0.0f);
    w_.fill(0.0f);
    if (cfg_.boundary_mode == DomainBoundaryMode::WindTunnel) {
        u_.fill(static_cast<FluidReal>(cfg_.inlet_velocity));
    } else {
        u_.fill(0.0f);
    }
    apply_boundary_conditions();
}

void Fluid3D::clear_solids() { solid_.fill(0); }

void Fluid3D::set_solid(int x, int y, int z, bool s) {
    if (x >= 0 && x < cfg_.nx && y >= 0 && y < cfg_.ny && z >= 0 && z < cfg_.nz) {
        solid_(x, y, z) = s ? 1 : 0;
    }
}

void Fluid3D::set_solid_sphere(double wx, double wy, double wz, double r_m) {
    double inv_dx = 1.0 / cfg_.dx;
    double cx = wx * inv_dx - 0.5, cy = wy * inv_dx - 0.5, cz = wz * inv_dx - 0.5;
    double r2 = (r_m * inv_dx) * (r_m * inv_dx);
    for (int z = 0; z < cfg_.nz; ++z)
        for (int y = 0; y < cfg_.ny; ++y)
            for (int x = 0; x < cfg_.nx; ++x)
                if ((x - cx)*(x - cx) + (y - cy)*(y - cy) + (z - cz)*(z - cz) <= r2) solid_(x, y, z) = 1;
}

void Fluid3D::set_solid_box(double x0_m, double y0_m, double z0_m, double x1_m, double y1_m, double z1_m) {
    double inv_dx = 1.0 / cfg_.dx;
    int ix0 = std::max(0, static_cast<int>(std::floor(x0_m * inv_dx)));
    int iy0 = std::max(0, static_cast<int>(std::floor(y0_m * inv_dx)));
    int iz0 = std::max(0, static_cast<int>(std::floor(z0_m * inv_dx)));
    int ix1 = std::min(cfg_.nx - 1, static_cast<int>(std::ceil(x1_m * inv_dx)));
    int iy1 = std::min(cfg_.ny - 1, static_cast<int>(std::ceil(y1_m * inv_dx)));
    int iz1 = std::min(cfg_.nz - 1, static_cast<int>(std::ceil(z1_m * inv_dx)));
    for (int z = iz0; z <= iz1; ++z)
        for (int y = iy0; y <= iy1; ++y)
            for (int x = ix0; x <= ix1; ++x) solid_(x, y, z) = 1;
}

Vec3 Fluid3D::sample_velocity(double wx, double wy, double wz) const {
    double inv_dx = 1.0 / cfg_.dx;
    double gx = wx * inv_dx, gy = wy * inv_dx, gz = wz * inv_dx;
    return {
        static_cast<Real>(u_.sample_trilinear(gx, gy - 0.5, gz - 0.5)),
        static_cast<Real>(v_.sample_trilinear(gx - 0.5, gy, gz - 0.5)),
        static_cast<Real>(w_.sample_trilinear(gx - 0.5, gy - 0.5, gz))
    };
}

double Fluid3D::max_divergence() const {
    double max_d = 0.0;
    double inv_dx = 1.0 / cfg_.dx;
    for (int z = 0; z < cfg_.nz; ++z) {
        for (int y = 0; y < cfg_.ny; ++y) {
            for (int x = 0; x < cfg_.nx; ++x) {
                if (solid_(x, y, z)) continue;
                double d = std::abs((u_(x + 1, y, z) - u_(x, y, z)
                                   + v_(x, y + 1, z) - v_(x, y, z)
                                   + w_(x, y, z + 1) - w_(x, y, z)) * inv_dx);
                if (d > max_d) max_d = d;
            }
        }
    }
    return max_d;
}

void Fluid3D::apply_boundary_conditions() {
    const int nx = cfg_.nx, ny = cfg_.ny, nz = cfg_.nz;
    for (int z = 0; z < nz; ++z) {
        for (int y = 0; y < ny; ++y) {
            for (int x = 0; x < nx; ++x) {
                if (solid_(x, y, z)) {
                    u_(x, y, z) = 0; u_(x + 1, y, z) = 0;
                    v_(x, y, z) = 0; v_(x, y + 1, z) = 0;
                    w_(x, y, z) = 0; w_(x, y, z + 1) = 0;
                }
            }
        }
    }
    if (cfg_.boundary_mode == DomainBoundaryMode::WindTunnel) {
        for (int z = 0; z < nz; ++z) {
            for (int y = 0; y < ny; ++y) {
                u_(0, y, z) = solid_(0, y, z) ? 0.0f : static_cast<FluidReal>(cfg_.inlet_velocity);
                u_(nx, y, z) = u_(nx - 1, y, z);
            }
        }
        for (int z = 0; z < nz; ++z)
            for (int x = 0; x < nx; ++x) { v_(x, 0, z) = 0; v_(x, ny, z) = 0; }
        for (int y = 0; y < ny; ++y)
            for (int x = 0; x < nx; ++x) { w_(x, y, 0) = 0; w_(x, y, nz) = 0; }
    } else {
        for (int z = 0; z < nz; ++z)
            for (int y = 0; y < ny; ++y) { u_(0, y, z) = 0; u_(nx, y, z) = 0; }
        for (int z = 0; z < nz; ++z)
            for (int x = 0; x < nx; ++x) { v_(x, 0, z) = 0; v_(x, ny, z) = 0; }
        for (int y = 0; y < ny; ++y)
            for (int x = 0; x < nx; ++x) { w_(x, y, 0) = 0; w_(x, y, nz) = 0; }
    }
}

void Fluid3D::advect_velocities(double dt) {
    const int nx = cfg_.nx, ny = cfg_.ny, nz = cfg_.nz;
    const double scale = dt / cfg_.dx;

    ThreadPool::global().parallel_for(0, static_cast<std::size_t>(nz), [&](std::size_t zb, std::size_t ze) {
        for (int k = static_cast<int>(zb); k < static_cast<int>(ze); ++k) {
            for (int j = 0; j < ny; ++j) {
                for (int i = 1; i < nx; ++i) {
                    if (solid_(i - 1, j, k) || solid_(i, j, k)) { u_tmp_(i, j, k) = 0; continue; }
                    double uv = u_(i, j, k);
                    double vv = 0.25 * (v_(i - 1, j, k) + v_(i, j, k) + v_(i - 1, j + 1, k) + v_(i, j + 1, k));
                    double wv = 0.25 * (w_(i - 1, j, k) + w_(i, j, k) + w_(i - 1, j, k + 1) + w_(i, j, k + 1));
                    u_tmp_(i, j, k) = u_.sample_trilinear(i - uv * scale, j - vv * scale, k - wv * scale);
                }
            }
        }
    }, 2);

    ThreadPool::global().parallel_for(0, static_cast<std::size_t>(nz), [&](std::size_t zb, std::size_t ze) {
        for (int k = static_cast<int>(zb); k < static_cast<int>(ze); ++k) {
            for (int j = 1; j < ny; ++j) {
                for (int i = 0; i < nx; ++i) {
                    if (solid_(i, j - 1, k) || solid_(i, j, k)) { v_tmp_(i, j, k) = 0; continue; }
                    double uv = 0.25 * (u_(i, j - 1, k) + u_(i + 1, j - 1, k) + u_(i, j, k) + u_(i + 1, j, k));
                    double vv = v_(i, j, k);
                    double wv = 0.25 * (w_(i, j - 1, k) + w_(i, j, k) + w_(i, j - 1, k + 1) + w_(i, j, k + 1));
                    v_tmp_(i, j, k) = v_.sample_trilinear(i - uv * scale, j - vv * scale, k - wv * scale);
                }
            }
        }
    }, 2);

    ThreadPool::global().parallel_for(1, static_cast<std::size_t>(nz), [&](std::size_t zb, std::size_t ze) {
        for (int k = static_cast<int>(zb); k < static_cast<int>(ze); ++k) {
            for (int j = 0; j < ny; ++j) {
                for (int i = 0; i < nx; ++i) {
                    if (solid_(i, j, k - 1) || solid_(i, j, k)) { w_tmp_(i, j, k) = 0; continue; }
                    double uv = 0.25 * (u_(i, j, k - 1) + u_(i + 1, j, k - 1) + u_(i, j, k) + u_(i + 1, j, k));
                    double vv = 0.25 * (v_(i, j, k - 1) + v_(i, j + 1, k - 1) + v_(i, j, k) + v_(i, j + 1, k));
                    double wv = w_(i, j, k);
                    w_tmp_(i, j, k) = w_.sample_trilinear(i - uv * scale, j - vv * scale, k - wv * scale);
                }
            }
        }
    }, 2);

    u_.swap(u_tmp_);
    v_.swap(v_tmp_);
    w_.swap(w_tmp_);
}

void Fluid3D::project_pressure(double dt) {
    const int nx = cfg_.nx, ny = cfg_.ny, nz = cfg_.nz;
    const double dx = cfg_.dx, inv_dx = 1.0 / dx;
    const bool open_outlet = (cfg_.boundary_mode == DomainBoundaryMode::WindTunnel);
    const double coef = cfg_.density * dx * dx / std::max(dt, 1e-9);
    const double omega = cfg_.sor_omega;

    ThreadPool::global().parallel_for(0, static_cast<std::size_t>(nz), [&](std::size_t zb, std::size_t ze) {
        for (int z = static_cast<int>(zb); z < static_cast<int>(ze); ++z)
            for (int y = 0; y < ny; ++y)
                for (int x = 0; x < nx; ++x)
                    div_(x, y, z) = solid_(x, y, z) ? 0.0f : static_cast<FluidReal>(
                        (u_(x + 1, y, z) - u_(x, y, z) + v_(x, y + 1, z) - v_(x, y, z) + w_(x, y, z + 1) - w_(x, y, z)) * inv_dx);
    }, 2);

    for (int iter = 0; iter < cfg_.pressure_iterations; ++iter) {
        for (int color = 0; color < 2; ++color) {
            ThreadPool::global().parallel_for(0, static_cast<std::size_t>(nz), [&](std::size_t zb, std::size_t ze) {
                for (int z = static_cast<int>(zb); z < static_cast<int>(ze); ++z) {
                    for (int y = 0; y < ny; ++y) {
                        int xs = (y + z + color) & 1;
                        for (int x = xs; x < nx; x += 2) {
                            if (solid_(x, y, z)) { p_(x, y, z) = 0; continue; }
                            double sp = 0;
                            int cnt = 0;
                            if (x > 0 && !solid_(x - 1, y, z)) { sp += p_(x - 1, y, z); ++cnt; }
                            if (x < nx - 1) { if (!solid_(x + 1, y, z)) { sp += p_(x + 1, y, z); ++cnt; } }
                            else if (open_outlet) { ++cnt; }
                            if (y > 0 && !solid_(x, y - 1, z)) { sp += p_(x, y - 1, z); ++cnt; }
                            if (y < ny - 1 && !solid_(x, y + 1, z)) { sp += p_(x, y + 1, z); ++cnt; }
                            if (z > 0 && !solid_(x, y, z - 1)) { sp += p_(x, y, z - 1); ++cnt; }
                            if (z < nz - 1 && !solid_(x, y, z + 1)) { sp += p_(x, y, z + 1); ++cnt; }
                            if (cnt > 0) {
                                double pgs = (sp - coef * div_(x, y, z)) / cnt;
                                p_(x, y, z) = static_cast<FluidReal>((1.0 - omega) * p_(x, y, z) + omega * pgs);
                            }
                        }
                    }
                }
            }, 2);
        }
    }

    const double gscale = dt / (cfg_.density * dx);
    ThreadPool::global().parallel_for(0, static_cast<std::size_t>(nz), [&](std::size_t zb, std::size_t ze) {
        for (int z = static_cast<int>(zb); z < static_cast<int>(ze); ++z) {
            for (int y = 0; y < ny; ++y) {
                for (int x = 1; x < nx; ++x)
                    if (!solid_(x - 1, y, z) && !solid_(x, y, z))
                        u_(x, y, z) -= static_cast<FluidReal>(gscale * (p_(x, y, z) - p_(x - 1, y, z)));
                if (open_outlet && !solid_(nx - 1, y, z))
                    u_(nx, y, z) -= static_cast<FluidReal>(gscale * (0.0 - p_(nx - 1, y, z)));
            }
        }
    }, 2);
    for (int z = 0; z < nz; ++z)
        for (int y = 1; y < ny; ++y)
            for (int x = 0; x < nx; ++x)
                if (!solid_(x, y - 1, z) && !solid_(x, y, z))
                    v_(x, y, z) -= static_cast<FluidReal>(gscale * (p_(x, y, z) - p_(x, y - 1, z)));
    for (int z = 1; z < nz; ++z)
        for (int y = 0; y < ny; ++y)
            for (int x = 0; x < nx; ++x)
                if (!solid_(x, y, z - 1) && !solid_(x, y, z))
                    w_(x, y, z) -= static_cast<FluidReal>(gscale * (p_(x, y, z) - p_(x, y, z - 1)));
}

void Fluid3D::step(double dt) {
    if (dt <= 0.0) return;
    apply_boundary_conditions();
    advect_velocities(dt);
    apply_boundary_conditions();
    project_pressure(dt);
    apply_boundary_conditions();
}

} // namespace nogravity
