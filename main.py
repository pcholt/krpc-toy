"""
kRPC — launch, stage, and circularise.
Stops cleanly when the vessel is destroyed or a circular orbit is achieved.
"""

import math
import time
import subprocess
import krpc

# ── event log (printed on exit) ──────────────────────────────────────────────
_log = []

def log(msg):
    _log.append(msg)
    print(msg)

def dump_log():
    print("\n─── Event log ───────────────────────────────────────")
    for line in _log:
        print(" ", line)
    print("─────────────────────────────────────────────────────")

# ── helpers ───────────────────────────────────────────────────────────────────

def get_host_ip():
    return subprocess.check_output(
        "ip route show default | awk '{print $3}'", shell=True, text=True
    ).strip()

def connect():
    ip = get_host_ip()
    log(f"Connecting to kRPC at {ip}:50000 ...")
    conn = krpc.connect(name="Launch Controller", address=ip)
    vessel = conn.space_center.active_vessel
    log(f"Connected — vessel: {vessel.name}")
    return conn, vessel

def vessel_alive(vessel):
    try:
        _ = vessel.name
        return True
    except Exception:
        return False

def is_circular(vessel, eccentricity_threshold=0.02):
    return vessel.orbit.eccentricity < eccentricity_threshold

_burnout_count = 0

def engines_out_of_fuel(vessel):
    """True if engines have produced no thrust for 3 consecutive checks (debounced)."""
    global _burnout_count
    if vessel.control.throttle > 0.5 and vessel.thrust < 1.0:
        _burnout_count += 1
    else:
        _burnout_count = 0
    return _burnout_count >= 3

def stage(conn, vessel, sc):
    """Activate next stage and re-acquire active vessel."""
    vessel.control.activate_next_stage()
    time.sleep(1.0)
    vessel = sc.active_vessel
    return vessel

def make_streams(conn, sc, vessel, rf):
    flight = vessel.flight()
    return (
        conn.add_stream(getattr, sc, "ut"),
        conn.add_stream(getattr, flight, "mean_altitude"),
        conn.add_stream(getattr, vessel.orbit, "apoapsis_altitude"),
        conn.add_stream(getattr, vessel.flight(rf), "speed"),
        conn.add_stream(getattr, flight, "vertical_speed"),
    )

def check_crash(vessel, alt, vspd):
    if not vessel_alive(vessel):
        raise RuntimeError("Vessel destroyed")
    if alt() < 1000 and vspd() < -5:
        raise RuntimeError(f"Mission failed — vehicle falling at {alt():.0f} m altitude")

def telemetry(ut, alt, ap, spd, vessel=None):
    line = (f"  T+{ut():8.1f}s | Alt:{alt()/1000:7.2f} km | "
            f"Ap:{ap()/1000:7.2f} km | Spd:{spd():7.1f} m/s")
    if vessel is not None:
        line += (f" | Thrust:{vessel.thrust:.0f}N avail:{vessel.available_thrust:.0f}N"
                 f" thr:{vessel.control.throttle:.2f}")
    print(line)

# ── launch ────────────────────────────────────────────────────────────────────

def launch(conn, vessel, target_ap=100_000):
    sc  = conn.space_center
    rf  = vessel.orbit.body.reference_frame
    ut, alt, ap, spd, vspd = make_streams(conn, sc, vessel, rf)

    def refresh():
        nonlocal ut, alt, ap, spd, vspd
        ut, alt, ap, spd, vspd = make_streams(conn, sc, vessel, rf)

    log(f"\nTarget apoapsis: {target_ap/1000:.0f} km")

    vessel.auto_pilot.target_pitch_and_heading(90, 90)
    vessel.auto_pilot.engage()
    vessel.control.throttle = 1.0

    for i in range(3, 0, -1):
        print(f"  {i}...")
        time.sleep(1)

    log("  Ignition!")
    vessel.control.activate_next_stage()   # ignite engines (may also release clamps)
    time.sleep(1.0)

    # If we're not moving yet, the clamps are a separate stage — release them
    if vessel.flight().vertical_speed < 1.0:
        log("  Releasing launch clamps...")
        vessel.control.activate_next_stage()
        time.sleep(0.5)

    # ── Phase 1: vertical ascent until 500 m ─────────────────────────────────
    log("\nPhase 1 — Vertical ascent")
    while alt() < 500:
        check_crash(vessel, alt, vspd)
        telemetry(ut, alt, ap, spd)
        time.sleep(1)

    # ── Phase 2: gravity turn (natural — follow surface prograde) ─────────────
    log("\nPhase 2 — Gravity turn (prograde tracking)")
    vessel.auto_pilot.target_pitch_and_heading(85, 90)
    time.sleep(3)
    vessel.auto_pilot.reference_frame  = vessel.surface_velocity_reference_frame
    vessel.auto_pilot.target_direction = (0, 1, 0)

    while ap() < target_ap * 0.99:
        check_crash(vessel, alt, vspd)

        if engines_out_of_fuel(vessel):
            global _burnout_count
            _burnout_count = 0
            log(f"  Staging (fuel exhausted at ap={ap()/1000:.1f} km)...")
            vessel = stage(conn, vessel, sc)
            if not vessel_alive(vessel):
                raise RuntimeError("Vessel destroyed after staging")
            refresh()
            vessel.auto_pilot.reference_frame  = vessel.surface_velocity_reference_frame
            vessel.auto_pilot.target_direction = (0, 1, 0)

        telemetry(ut, alt, ap, spd, vessel)
        time.sleep(1)

    # ── Phase 3: coast until 60 s before apoapsis ────────────────────────────
    log("\nPhase 3 — Coasting (engines off)")
    vessel.control.throttle = 0.0
    vessel.auto_pilot.disengage()
    vessel.control.sas = True

    time_to_ap = conn.add_stream(getattr, vessel.orbit, "time_to_apoapsis")
    while time_to_ap() > 60:
        check_crash(vessel, alt, vspd)
        telemetry(ut, alt, ap, spd)
        time.sleep(2)

    log(f"\nApproaching apoapsis — Ap: {ap()/1000:.2f} km | T-{time_to_ap():.0f}s")
    return vessel

# ── circularise ───────────────────────────────────────────────────────────────

def circularise(conn, vessel):
    sc     = conn.space_center
    body   = vessel.orbit.body
    mu     = body.gravitational_parameter
    g0     = body.surface_gravity

    r_ap   = vessel.orbit.apoapsis
    a      = vessel.orbit.semi_major_axis
    v_now  = math.sqrt(mu * (2 / r_ap - 1 / a))
    v_circ = math.sqrt(mu / r_ap)
    dv     = v_circ - v_now

    F   = vessel.available_thrust
    isp = vessel.specific_impulse * g0
    m0  = vessel.mass
    if F > 0 and isp > 0:
        m1        = m0 / math.exp(dv / isp)
        burn_time = (m0 - m1) / (F / isp)
    else:
        burn_time = 30  # upper stage not yet lit — rough estimate

    time_to_ap = vessel.orbit.time_to_apoapsis
    burn_ut    = sc.ut + time_to_ap - burn_time / 2

    log(f"\nPhase 4 — Circularisation")
    log(f"  Δv = {dv:.1f} m/s | burn ≈ {burn_time:.1f}s | time to Ap = {time_to_ap:.1f}s")

    node = vessel.control.add_node(burn_ut, prograde=dv)

    # Point along node
    ap = vessel.auto_pilot
    ap.reference_frame  = node.reference_frame
    ap.target_direction = (0, 1, 0)
    ap.engage()

    log("  Orienting prograde...")
    while ap.error > 1.0:
        if not vessel_alive(vessel):
            raise RuntimeError("Vessel destroyed while orienting for circularisation")
        time.sleep(0.1)

    # Warp to 30 s before burn if there's time
    if sc.ut < burn_ut - 30:
        log("  Warping to burn window...")
        sc.warp_to(burn_ut - 30)

    # Wait for burn start
    log("  Waiting for burn window...")
    while sc.ut < burn_ut:
        if not vessel_alive(vessel):
            raise RuntimeError("Vessel destroyed waiting for burn window")
        time.sleep(0.05)

    log("  Burning...")
    vessel.control.throttle = 1.0
    time.sleep(0.5)

    # If no thrust, stage to light upper stage then re-acquire vessel
    if vessel.available_thrust == 0:
        log("  Staging to ignite upper stage...")
        vessel.control.activate_next_stage()
        time.sleep(1.0)
        vessel = sc.active_vessel
        dv_stream = conn.add_stream(getattr, node, "remaining_delta_v")

    dv_stream = conn.add_stream(getattr, node, "remaining_delta_v")

    while dv_stream() > 0.5:
        if not vessel_alive(vessel):
            raise RuntimeError("Vessel destroyed during circularisation burn")
        remaining = dv_stream()
        vessel.control.throttle = min(1.0, max(0.02, remaining / 10))
        time.sleep(0.05)

    vessel.control.throttle = 0.0
    node.remove()
    ap.disengage()
    vessel.control.sas = True

    ecc = vessel.orbit.eccentricity
    log(f"\nCircularisation complete — eccentricity: {ecc:.4f}")
    log(f"  Apoapsis:  {vessel.orbit.apoapsis_altitude/1000:.2f} km")
    log(f"  Periapsis: {vessel.orbit.periapsis_altitude/1000:.2f} km")

    if is_circular(vessel):
        log("  Orbit is circular. Mission success!")
    else:
        log(f"  Orbit not yet circular (ecc={ecc:.4f}). May need another burn.")

# ── main ──────────────────────────────────────────────────────────────────────

def main():
    conn, vessel = connect()
    try:
        vessel = launch(conn, vessel, target_ap=100_000)
        circularise(conn, vessel)
    except RuntimeError as e:
        log(f"\n*** STOPPED: {e} ***")
        dump_log()
    except Exception as e:
        log(f"\n*** UNEXPECTED ERROR: {type(e).__name__}: {e} ***")
        dump_log()
        raise
    else:
        dump_log()
    finally:
        conn.close()

if __name__ == "__main__":
    main()
