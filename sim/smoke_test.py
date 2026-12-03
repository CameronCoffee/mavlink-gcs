"""SITL smoke test: connect, read telemetry, arm, take off to 10 m, land.

Run (from the repo root):
  docker run --rm -v "%cd%/sim:/work" mavlink-gcs/ardupilot-sitl:copter-4.5 \
      python3 /work/smoke_test.py tcp:host.docker.internal:5760
"""
import sys
import time

from pymavlink import mavutil

URL = sys.argv[1] if len(sys.argv) > 1 else "tcp:host.docker.internal:5760"
TARGET_ALT = 10.0


def log(msg):
    print(f"[{time.strftime('%H:%M:%S')}] {msg}", flush=True)


log(f"connecting to {URL}")
m = mavutil.mavlink_connection(URL, source_system=255)
hb = m.wait_heartbeat(timeout=30)
if hb is None:
    sys.exit("FAIL: no heartbeat")
log(f"heartbeat: system {m.target_system} component {m.target_component}, "
    f"type={mavutil.mavlink.enums['MAV_TYPE'][hb.type].name}, "
    f"autopilot={mavutil.mavlink.enums['MAV_AUTOPILOT'][hb.autopilot].name}")

# Ask for all telemetry streams at 4 Hz
m.mav.request_data_stream_send(m.target_system, m.target_component,
                               mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1)

pos = m.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=10)
log(f"position: lat={pos.lat / 1e7:.6f} lon={pos.lon / 1e7:.6f} rel_alt={pos.relative_alt / 1000:.1f} m")

# Wait for the EKF / GPS to be ready, then switch to GUIDED and arm (retry until pre-arm checks pass)
m.set_mode("GUIDED")
def wait_armed(timeout):
    """Armed state comes from the MAV_MODE_FLAG_SAFETY_ARMED bit in the vehicle's HEARTBEAT."""
    end = time.time() + timeout
    last_text = None
    while time.time() < end:
        msg = m.recv_match(type=["HEARTBEAT", "STATUSTEXT"], blocking=True, timeout=1)
        if msg is None:
            continue
        if msg.get_type() == "STATUSTEXT":
            last_text = msg.text
        elif msg.get_srcSystem() == m.target_system and \
                msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
            return True, last_text
    return False, last_text


deadline = time.time() + 120
while time.time() < deadline:
    m.mav.command_long_send(m.target_system, m.target_component,
                            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
    armed, text = wait_armed(3)
    if armed:
        break
    log("waiting for pre-arm checks" + (f": {text}" if text else "..."))
    m.set_mode("GUIDED")
else:
    sys.exit("FAIL: could not arm")
log("armed")

m.mav.command_long_send(m.target_system, m.target_component,
                        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, TARGET_ALT)
log(f"takeoff to {TARGET_ALT} m")
deadline = time.time() + 60
while time.time() < deadline:
    pos = m.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=5)
    if pos:
        alt = pos.relative_alt / 1000
        log(f"altitude {alt:.1f} m")
        if alt >= TARGET_ALT * 0.95:
            break
else:
    sys.exit("FAIL: did not reach altitude")

m.set_mode("LAND")
log("landing")
deadline = time.time() + 90
while time.time() < deadline:
    hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=5)
    if hb and hb.get_srcSystem() == m.target_system and \
            not hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
        log("landed and disarmed")
        print("PASS")
        sys.exit(0)
    pos = m.recv_match(type="GLOBAL_POSITION_INT", blocking=False)
    if pos:
        log(f"altitude {pos.relative_alt / 1000:.1f} m")
sys.exit("FAIL: did not land/disarm")
