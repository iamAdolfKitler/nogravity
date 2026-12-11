# NoGravity (`libnogravity`)

A high-performance, zero-dependency **C++20 multi-physics engine** with a stable **C ABI** (`nogravity_c.h`) and **Python bindings** (`bindings/python/nogravity.py`), built as a reusable foundation for:
- **Internal combustion & mechanical engine simulators** (slider-crank kinematics, rigid-body multibody joints, compressible valve flow, Wiebe combustion, Woschni heat transfer, coupled crankshaft dynamics)
- **Automotive aerodynamics & airflow visualizers** (2D/3D Lattice Boltzmann CFD with Smagorinsky LES turbulence, 2D/3D staggered MAC Navier-Stokes CFD, STL mesh voxelizer, RK4 streamlines, $C_d$/$C_l$/$C_p$/Q-criterion, VTK & PPM export)
- **General 3D rigid-body & multibody physics**

## Capabilities

- **3D Rigid-Body & Multibody Dynamics** (`include/nogravity/dynamics/`)
  - 6-DOF rigid body simulation with inertia tensors, material properties, and collision filtering
  - Broadphase sweep-and-prune + narrowphase collision detection (Sphere, Box SAT, Capsule, Plane)
  - Constraints & joints: Distance, Spherical, Hinge (motors/limits), Slider (springs/motors), Gear, and Spring-Damper
  - Substepped PGS / Sequential Impulse solver with warm-starting

- **Computational Fluid Dynamics & Aerodynamics** (`include/nogravity/fluids/`)
  - **2D & 3D Lattice Boltzmann Method (D2Q9 / D3Q19)** with Smagorinsky LES turbulence modeling and momentum-exchange drag/lift ($C_d$, $C_l$)
  - **2D & 3D Incompressible Navier-Stokes** (staggered MAC grid, MacCormack advection, Red-Black SOR pressure solver)
  - Automotive & aerodynamic wind tunnel tools: STL mesh loader & voxelizer, NACA airfoils, RK4 streamlines, surface pressure ($C_p$), Q-criterion vortex identification, and VTK / PPM export

- **Thermodynamics & Engine Simulation** (`include/nogravity/thermo/`)
  - Multi-cylinder 4-stroke coupled thermodynamic + slider-crank kinematic engine simulator
  - Temperature-dependent gas properties, choked orifice valve flow, Wiebe combustion, and Woschni heat transfer
  - Dyno torque, power, cylinder pressure/temperature, and MAP/RPM telemetry

- **Core & Cross-Language Integration** (`include/nogravity/core/`, `nogravity_c.h`, `bindings/python/nogravity.py`)
  - Zero external dependencies (pure C++20 + pthreads)
  - Multi-core `ThreadPool` (`parallel_for`) and contiguous 2D/3D grids with bilinear/trilinear sampling
  - Stable **C ABI** (`nogravity_c.h`) and **Python** `ctypes` bindings (`bindings/python/nogravity.py`)

## Architecture

```
include/nogravity/
├── nogravity.hpp                  # Umbrella C++20 header
├── nogravity_c.h                  # Stable C ABI (FFI for C, Python, Rust, Zig, Unity, etc.)
├── core/
│   ├── types.hpp               # Vec2, Vec3, Mat3, Quat, AABB
│   ├── math.hpp                # Inertia tensors, exact slider-crank kinematics, segment math
│   ├── thread_pool.hpp         # Multi-core parallel_for worker pool
│   └── field.hpp               # Contiguous 2D/3D grids with bilinear/trilinear sampling
├── dynamics/
│   ├── rigid_body.hpp          # 6-DOF rigid body state, material & collision filtering
│   ├── collision.hpp           # Broadphase sweep-and-prune + narrowphase (Sphere, Box SAT, Capsule, Plane)
│   ├── joints.hpp              # Distance, Spherical, Hinge (motor/limits), Slider (spring/motor), Gear, SpringDamper
│   └── world.hpp               # Substepped PGS / Sequential Impulse solver with warm-starting
├── fluids/
│   ├── lbm.hpp                 # D2Q9 & D3Q19 Lattice Boltzmann CFD + Smagorinsky LES + Momentum Exchange
│   ├── navier_stokes.hpp       # 2D & 3D staggered MAC Incompressible Navier-Stokes (MacCormack + Red-Black SOR)
│   └── aerodynamics.hpp        # Car wind tunnels (2D/3D), NACA airfoils, STL loader & voxelizer, streamlines, VTK/PPM
└── thermo/
    ├── gas.hpp                 # Temperature-dependent gas properties, choked orifice flow, Wiebe & Woschni models
    └── engine_sim.hpp          # Multi-cylinder 4-stroke coupled thermodynamic + kinematic engine simulator
```

## Build & Test

Requires only `clang++` (or `g++` with C++20) and `make` (or `cmake`). No external dependencies.

```bash
make -j8 all       # Builds build/libnogravity.a, build/libnogravity.dylib (.so), tests, and examples
make test          # Runs C++ unit/physics suites and Python C ABI integration tests
```

Run the included demos:
```bash
./build/bin/car_wind_tunnel   # 2D & 3D car aerodynamics + exports /tmp/car_*.vtk and .ppm
./build/bin/inline4_engine    # 2.0L I4 dyno torque/power sweep + exports /tmp/engine_pv_cyl0.csv
```

## Reusing in Future Projects

- **C++20**: Add `include/` to your include path and link `build/libnogravity.a` (or use `add_subdirectory` in CMake and link `nogravity`).
- **C / Rust / Zig / C# / Godot / Unreal**: Include `include/nogravity/nogravity_c.h` and link `build/libnogravity.dylib` (macOS) / `libnogravity.so` (Linux).
- **Python**: Import `bindings/python/nogravity.py` (uses built-in `ctypes`, zero pip dependencies).

### Example: 3D Car Airflow Visualizer Backend (C++)
```cpp
#include "nogravity/nogravity.hpp"

nogravity::AeroTunnel3D tunnel;
nogravity::TriangleMesh car;
car.load_stl("my_car.stl");
tunnel.voxelize_mesh(car);
tunnel.finalize_geometry();

tunnel.step_seconds(0.25);
auto tel = tunnel.telemetry(); // Cd, Cl, Drag (N), Lift (N), Frontal Area
auto streamlines = tunnel.compute_streamlines({{0.5, 0.4, 2.6}}, 300, 0.05);
tunnel.export_vtk("car_flow.vtk");
```

### Example: Coupled Inline-4 Engine Simulator (C++)
```cpp
#include "nogravity/nogravity.hpp"

nogravity::EngineSimulator engine; // 2.0L I4, 10.5:1 CR, 1-3-4-2 firing order
engine.reset(1200.0);

nogravity::EngineControls ctrl;
ctrl.throttle = 0.85;
ctrl.spark_advance_deg = 24.0;
ctrl.load_torque_nm = 110.0;

engine.step(1.0 / 60.0, ctrl);
auto tel = engine.telemetry(); // RPM, MAP (Pa), Torque (Nm), Power (kW)
```
