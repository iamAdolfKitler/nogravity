"""Zero-dependency Python ctypes bindings for the NoGravity Physics Engine."""

import ctypes
import os
import platform
from pathlib import Path


def _load_lib():
    ext = ".dylib" if platform.system() == "Darwin" else (".dll" if platform.system() == "Windows" else ".so")
    candidates = [
        os.environ.get("NOGRAVITY_LIB_PATH", ""),
        str(Path(__file__).resolve().parents[2] / "build" / f"libnogravity{ext}"),
        str(Path.cwd() / "build" / f"libnogravity{ext}"),
        f"libnogravity{ext}",
    ]
    for path in candidates:
        if path and Path(path).exists():
            return ctypes.CDLL(path)
    raise RuntimeError(f"Could not find libnogravity{ext}. Build the engine with `make` first.")


_lib = _load_lib()


class Vec3(ctypes.Structure):
    _fields_ = [("x", ctypes.c_double), ("y", ctypes.c_double), ("z", ctypes.c_double)]


class Quat(ctypes.Structure):
    _fields_ = [("w", ctypes.c_double), ("x", ctypes.c_double), ("y", ctypes.c_double), ("z", ctypes.c_double)]


class AeroTelemetry2D(ctypes.Structure):
    _fields_ = [
        ("physical_time_s", ctypes.c_double),
        ("reynolds_number", ctypes.c_double),
        ("dynamic_pressure_pa", ctypes.c_double),
        ("drag_n_per_m", ctypes.c_double),
        ("lift_n_per_m", ctypes.c_double),
        ("cd", ctypes.c_double),
        ("cl", ctypes.c_double),
        ("max_speed_ms", ctypes.c_double),
    ]


class AeroTelemetry3D(ctypes.Structure):
    _fields_ = [
        ("physical_time_s", ctypes.c_double),
        ("reynolds_number", ctypes.c_double),
        ("dynamic_pressure_pa", ctypes.c_double),
        ("drag_n", ctypes.c_double),
        ("lift_n", ctypes.c_double),
        ("side_n", ctypes.c_double),
        ("cd", ctypes.c_double),
        ("cl", ctypes.c_double),
        ("cs", ctypes.c_double),
        ("frontal_area_m2", ctypes.c_double),
    ]


class EngineTelemetry(ctypes.Structure):
    _fields_ = [
        ("time_s", ctypes.c_double),
        ("rpm", ctypes.c_double),
        ("crank_angle_deg", ctypes.c_double),
        ("intake_manifold_pressure_pa", ctypes.c_double),
        ("indicated_torque_nm", ctypes.c_double),
        ("friction_torque_nm", ctypes.c_double),
        ("brake_torque_nm", ctypes.c_double),
        ("brake_power_kw", ctypes.c_double),
        ("fuel_flow_kg_s", ctypes.c_double),
    ]


class CylinderTelemetry(ctypes.Structure):
    _fields_ = [
        ("cycle_angle_deg", ctypes.c_double),
        ("volume_m3", ctypes.c_double),
        ("pressure_pa", ctypes.c_double),
        ("temperature_k", ctypes.c_double),
        ("piston_pos_m", ctypes.c_double),
        ("piston_vel_ms", ctypes.c_double),
        ("gas_torque_nm", ctypes.c_double),
        ("intake_lift_norm", ctypes.c_double),
        ("exhaust_lift_norm", ctypes.c_double),
    ]


# Function signatures
_lib.nogravity_world_create.restype = ctypes.c_void_p
_lib.nogravity_world_destroy.argtypes = [ctypes.c_void_p]
_lib.nogravity_world_set_gravity.argtypes = [ctypes.c_void_p, ctypes.c_double, ctypes.c_double, ctypes.c_double]
_lib.nogravity_world_set_solver.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int]
_lib.nogravity_world_step.argtypes = [ctypes.c_void_p, ctypes.c_double]
_lib.nogravity_world_add_sphere.argtypes = [ctypes.c_void_p, ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_int]
_lib.nogravity_world_add_sphere.restype = ctypes.c_uint32
_lib.nogravity_world_add_box.argtypes = [ctypes.c_void_p, ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_int]
_lib.nogravity_world_add_box.restype = ctypes.c_uint32
_lib.nogravity_world_add_plane.argtypes = [ctypes.c_void_p, ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_double]
_lib.nogravity_world_add_plane.restype = ctypes.c_uint32
_lib.nogravity_world_add_hinge.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_uint32, Vec3, Vec3]
_lib.nogravity_world_add_hinge.restype = ctypes.c_uint32
_lib.nogravity_world_add_slider.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_uint32, Vec3, Vec3]
_lib.nogravity_world_add_slider.restype = ctypes.c_uint32
_lib.nogravity_world_add_distance_joint.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_uint32, Vec3, Vec3, ctypes.c_double]
_lib.nogravity_world_add_distance_joint.restype = ctypes.c_uint32
_lib.nogravity_world_add_gear.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_uint32, Vec3, Vec3, ctypes.c_double]
_lib.nogravity_world_add_gear.restype = ctypes.c_uint32
_lib.nogravity_body_get_pose.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.POINTER(Vec3), ctypes.POINTER(Quat)]
_lib.nogravity_body_get_velocity.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.POINTER(Vec3), ctypes.POINTER(Vec3)]

_lib.nogravity_aero2d_create.argtypes = [ctypes.c_double, ctypes.c_double, ctypes.c_int, ctypes.c_int, ctypes.c_double, ctypes.c_int]
_lib.nogravity_aero2d_create.restype = ctypes.c_void_p
_lib.nogravity_aero2d_destroy.argtypes = [ctypes.c_void_p]
_lib.nogravity_aero2d_add_car.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_double]
_lib.nogravity_aero2d_finalize.argtypes = [ctypes.c_void_p]
_lib.nogravity_aero2d_step_seconds.argtypes = [ctypes.c_void_p, ctypes.c_double]
_lib.nogravity_aero2d_step_lattice.argtypes = [ctypes.c_void_p, ctypes.c_int]
_lib.nogravity_aero2d_telemetry.argtypes = [ctypes.c_void_p, ctypes.POINTER(AeroTelemetry2D)]
_lib.nogravity_aero2d_telemetry.restype = ctypes.c_int
_lib.nogravity_aero2d_sample_velocity.argtypes = [ctypes.c_void_p, ctypes.c_double, ctypes.c_double, ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_double)]
_lib.nogravity_aero2d_sample_cp.argtypes = [ctypes.c_void_p, ctypes.c_double, ctypes.c_double]
_lib.nogravity_aero2d_sample_cp.restype = ctypes.c_double
_lib.nogravity_aero2d_export_vtk.argtypes = [ctypes.c_void_p, ctypes.c_char_p]
_lib.nogravity_aero2d_export_vtk.restype = ctypes.c_int
_lib.nogravity_aero2d_export_ppm.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int]
_lib.nogravity_aero2d_export_ppm.restype = ctypes.c_int

_lib.nogravity_aero3d_create.argtypes = [ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_double, ctypes.c_int]
_lib.nogravity_aero3d_create.restype = ctypes.c_void_p
_lib.nogravity_aero3d_destroy.argtypes = [ctypes.c_void_p]
_lib.nogravity_aero3d_add_car.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_double]
_lib.nogravity_aero3d_load_stl.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_double, ctypes.c_double, ctypes.c_double]
_lib.nogravity_aero3d_load_stl.restype = ctypes.c_int
_lib.nogravity_aero3d_finalize.argtypes = [ctypes.c_void_p]
_lib.nogravity_aero3d_step_seconds.argtypes = [ctypes.c_void_p, ctypes.c_double]
_lib.nogravity_aero3d_step_lattice.argtypes = [ctypes.c_void_p, ctypes.c_int]
_lib.nogravity_aero3d_telemetry.argtypes = [ctypes.c_void_p, ctypes.POINTER(AeroTelemetry3D)]
_lib.nogravity_aero3d_telemetry.restype = ctypes.c_int
_lib.nogravity_aero3d_export_vtk.argtypes = [ctypes.c_void_p, ctypes.c_char_p]
_lib.nogravity_aero3d_export_vtk.restype = ctypes.c_int

_lib.nogravity_engine_create.argtypes = [ctypes.c_int, ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_double]
_lib.nogravity_engine_create.restype = ctypes.c_void_p
_lib.nogravity_engine_destroy.argtypes = [ctypes.c_void_p]
_lib.nogravity_engine_reset.argtypes = [ctypes.c_void_p, ctypes.c_double]
_lib.nogravity_engine_step.argtypes = [ctypes.c_void_p, ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_double]
_lib.nogravity_engine_telemetry.argtypes = [ctypes.c_void_p, ctypes.POINTER(EngineTelemetry)]
_lib.nogravity_engine_telemetry.restype = ctypes.c_int
_lib.nogravity_engine_cylinder_telemetry.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.POINTER(CylinderTelemetry)]
_lib.nogravity_engine_cylinder_telemetry.restype = ctypes.c_int


class PhysicsWorld:
    def __init__(self):
        self._h = _lib.nogravity_world_create()

    def __del__(self):
        if getattr(self, "_h", None):
            _lib.nogravity_world_destroy(self._h)
            self._h = None

    def set_gravity(self, gx=0.0, gy=-9.80665, gz=0.0):
        _lib.nogravity_world_set_gravity(self._h, gx, gy, gz)

    def set_solver(self, substeps=4, velocity_iters=20):
        _lib.nogravity_world_set_solver(self._h, substeps, velocity_iters)

    def step(self, dt):
        _lib.nogravity_world_step(self._h, dt)

    def add_sphere(self, pos, radius, mass, body_type=0):
        return _lib.nogravity_world_add_sphere(self._h, pos[0], pos[1], pos[2], radius, mass, body_type)

    def add_box(self, pos, half_extents, mass, body_type=0):
        return _lib.nogravity_world_add_box(self._h, pos[0], pos[1], pos[2], half_extents[0], half_extents[1], half_extents[2], mass, body_type)

    def add_plane(self, normal=(0.0, 1.0, 0.0), offset=0.0):
        return _lib.nogravity_world_add_plane(self._h, normal[0], normal[1], normal[2], offset)

    def get_pose(self, body_id):
        p = Vec3()
        q = Quat()
        _lib.nogravity_body_get_pose(self._h, body_id, ctypes.byref(p), ctypes.byref(q))
        return (p.x, p.y, p.z), (q.w, q.x, q.y, q.z)


class AeroTunnel2D:
    def __init__(self, length_m=14.0, height_m=4.5, nx=384, ny=128, wind_speed_ms=30.0, moving_ground=True):
        self._h = _lib.nogravity_aero2d_create(length_m, height_m, nx, ny, wind_speed_ms, 1 if moving_ground else 0)

    def __del__(self):
        if getattr(self, "_h", None):
            _lib.nogravity_aero2d_destroy(self._h)
            self._h = None

    def add_car(self, style=1, x_front_m=3.5, length_m=4.5, height_m=1.35, clearance_m=0.16, ahmed_slant_deg=25.0):
        _lib.nogravity_aero2d_add_car(self._h, style, x_front_m, length_m, height_m, clearance_m, ahmed_slant_deg)

    def finalize(self):
        _lib.nogravity_aero2d_finalize(self._h)

    def step_seconds(self, dt):
        _lib.nogravity_aero2d_step_seconds(self._h, dt)

    def step_lattice(self, steps):
        _lib.nogravity_aero2d_step_lattice(self._h, steps)

    def telemetry(self):
        t = AeroTelemetry2D()
        _lib.nogravity_aero2d_telemetry(self._h, ctypes.byref(t))
        return t

    def velocity(self, x_m, y_m):
        ux = ctypes.c_double()
        uy = ctypes.c_double()
        _lib.nogravity_aero2d_sample_velocity(self._h, x_m, y_m, ctypes.byref(ux), ctypes.byref(uy))
        return ux.value, uy.value

    def export_vtk(self, path):
        return bool(_lib.nogravity_aero2d_export_vtk(self._h, path.encode("utf-8")))

    def export_ppm(self, path, mode=0):
        return bool(_lib.nogravity_aero2d_export_ppm(self._h, path.encode("utf-8"), mode))


class EngineSimulator:
    def __init__(self, num_cylinders=4, bore_m=0.086, stroke_m=0.086, conrod_m=0.145, compression_ratio=10.5):
        self._h = _lib.nogravity_engine_create(num_cylinders, bore_m, stroke_m, conrod_m, compression_ratio)

    def __del__(self):
        if getattr(self, "_h", None):
            _lib.nogravity_engine_destroy(self._h)
            self._h = None

    def reset(self, initial_rpm=900.0):
        _lib.nogravity_engine_reset(self._h, initial_rpm)

    def step(self, dt, throttle=0.25, spark_advance_deg=22.0, load_torque_nm=0.0, starter_torque_nm=0.0):
        _lib.nogravity_engine_step(self._h, dt, throttle, spark_advance_deg, load_torque_nm, starter_torque_nm)

    def telemetry(self):
        t = EngineTelemetry()
        _lib.nogravity_engine_telemetry(self._h, ctypes.byref(t))
        return t

    def cylinder_telemetry(self, idx):
        c = CylinderTelemetry()
        ok = _lib.nogravity_engine_cylinder_telemetry(self._h, idx, ctypes.byref(c))
        if not ok:
            raise IndexError("Invalid cylinder index")
        return c
