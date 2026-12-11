import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "bindings" / "python"))
import nogravity

# 1. Rigid-body gravity & ground bounce
world = nogravity.PhysicsWorld()
world.add_plane((0.0, 1.0, 0.0), 0.0)
ball = world.add_sphere((0.0, 5.0, 0.0), 0.5, 1.0)
for _ in range(120):
    world.step(1.0 / 60.0)
pos, _ = world.get_pose(ball)
assert 0.45 <= pos[1] <= 5.0, f"Unexpected ball height: {pos}"

# 2. 2D Car Wind Tunnel via C ABI
tunnel = nogravity.AeroTunnel2D(length_m=12.0, height_m=4.0, nx=180, ny=60, wind_speed_ms=30.0)
tunnel.add_car(style=1, x_front_m=3.0, length_m=4.2, height_m=1.35, clearance_m=0.16)
tunnel.finalize()
tunnel.step_lattice(200)
tel = tunnel.telemetry()
assert tel.cd > 0.05 and tel.reynolds_number > 1e6, f"Bad aero telemetry: Cd={tel.cd}"
ux, uy = tunnel.velocity(1.0, 2.0)
assert ux > 20.0, f"Unexpected inlet velocity: {ux}"

# 3. Coupled 4-cylinder IC Engine via C ABI
eng = nogravity.EngineSimulator(num_cylinders=4)
eng.reset(3200.0)
for _ in range(40):
    eng.step(0.005, throttle=0.95, spark_advance_deg=24.0, load_torque_nm=110.0)
etel = eng.telemetry()
cyl0 = eng.cylinder_telemetry(0)
assert etel.rpm > 2800.0 and etel.brake_torque_nm > 80.0, f"Bad engine telemetry: {etel.rpm}, {etel.brake_torque_nm}"
assert cyl0.pressure_pa > 50000.0 and cyl0.temperature_k > 250.0

print(f"test_c_api.py: ALL PASSED (Cd={tel.cd:.3f}, RPM={etel.rpm:.1f}, Torque={etel.brake_torque_nm:.1f} Nm)")
