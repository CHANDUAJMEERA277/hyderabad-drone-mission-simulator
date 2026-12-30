#!/usr/bin/env python3
"""Flag-file driven flight controller (ArduPilot copter).

drone_data_flag.txt (only the first line is read):
  0 = nothing
  1 = upload drone_coordinates.txt
  2 = take off and fly the waypoints (after 4: resume the same route)
  3 = rotate continuously (sent in flight: starts at the last waypoint)
  4 = hover now (also stops rotation)
  5 = upload reroute_coordinates.txt (while hovering)
  6 = fly the uploaded reroute / jamming waypoints
  7 = upload jamming_coordinates.txt (while hovering)
Writing 1, 5 or 7 again reloads the file if its coordinates (or Drone_params) changed.
Coordinate files: line 1 = number of waypoints, then "lat, long, alt, heading" per line.
Drone_params: line 2 = home latitude, line 3 = longitude, line 4 = flight height.
Alt and heading in the coordinate files are ignored. Other settings are in params.txt. Return-to-home height is rtl_alt (default: takeoff_alt).

  9 = ABORT (return home, or HOVER / LAND with abort_action in params.txt)

The script itself writes 0 back to the file after 9, when a return-to-home starts,
when the drone has landed, and after an error on the ground.

Simulator:  python flag_flight.py
Real drone: python flag_flight.py --connect COM5 --baud 57600
"""
import json, argparse, math, os, time
from pymavlink import mavutil

M = mavutil.mavlink
HERE = os.path.dirname(os.path.abspath(__file__))


SPIN_RAMP = 3.0      # seconds to reach full rotation speed, and to stop


COORD_FILES = {1: "drone_coordinates.txt", 5: "reroute_coordinates.txt", 7: "jamming_coordinates.txt"}


class Abort(Exception):
    pass


class Interrupt(Exception):
    """Flag 4 or 9 arrived while the script was busy."""


def path(name):
    return os.path.join(HERE, name)


def read_text(name):
    with open(path(name), encoding="utf-8-sig") as f:       # -sig: Windows programs may add a BOM
        return f.read()


def load_data(flag):
    """What a load command would read. Used to spot new data under the same flag."""
    out = []
    for name in (COORD_FILES[flag], params_file()):
        try:
            out.append(read_text(name))
        except (OSError, UnicodeDecodeError):
            out.append(None)
    return out


def read_flag():
    """Only the FIRST line is the flag. Lines 2, 3, 4... are ignored."""
    try:
        lines = read_text("drone_data_flag.txt").splitlines()
    except (OSError, UnicodeDecodeError):
        return None
    v = lines[0].strip() if lines else ""
    return int(v) if v in ("0", "1", "2", "3", "4", "5", "6", "7", "9") else None   # None: empty or half written


def write_flag(value):
    """Change the first line only and keep the other lines as they are."""
    try:
        try:
            rest = read_text("drone_data_flag.txt").splitlines()[1:]
        except (OSError, UnicodeDecodeError):
            rest = []
        with open(path("drone_data_flag.txt"), "w") as f:
            f.write("\n".join([str(value)] + rest) + "\n")
        return True
    except OSError as e:
        print("Could not write the flag file:", e)
        return False


def flag_stamp():
    try:
        return os.stat(path("drone_data_flag.txt")).st_mtime_ns     # changes on every save
    except OSError:
        return None


def read_settings():
    """params.txt: the flying settings (speed, limits, return height...)."""
    p = {}
    for line in read_text("params.txt").splitlines():
        line = line.split("#")[0].strip()
        if line:
            k, v = [x.strip() for x in line.split("=", 1)]
            p[k] = v.upper() if k in ("after_rotate", "abort_action") else float(v)
    return p


def params_file():
    return "Drone_params" if os.path.exists(path("Drone_params")) else "Drone_params.txt"


def read_params():
    """Settings plus Drone_params: line 2 = latitude, line 3 = longitude, line 4 = height."""
    p = read_settings()
    name = params_file()
    lines = read_text(name).splitlines()
    if len(lines) < 4:
        raise ValueError("%s needs at least 4 lines (1, latitude, longitude, height)" % name)
    for key, n in (("home_lat", 2), ("home_lon", 3), ("takeoff_alt", 4)):
        try:
            p[key] = float(lines[n - 1].strip().strip(","))
        except ValueError:
            raise ValueError("%s line %d is not a number: %r" % (name, n, lines[n - 1])) from None
    return p


def distance(lat1, lon1, lat2, lon2):
    x = (lon2 - lon1) * math.cos(math.radians(lat1))
    return math.hypot(x, lat2 - lat1) * 111320


def read_waypoints(p, name="drone_coordinates.txt"):
    height = p["takeoff_alt"]                       # one fixed height for the whole mission
    if not 0 < height <= p["max_alt"]:
        raise ValueError("height in Drone_params (line 4) is outside 0..max_alt")
    lines = [x.split("#")[0].strip() for x in read_text(name).splitlines()]
    lines = [x for x in lines if x]
    if not lines:
        raise ValueError("%s is empty" % name)
    try:
        total = int(lines[0])
    except ValueError:
        raise ValueError("%s line 1 must be the number of waypoints" % name) from None
    if total < 1 or len(lines) - 1 < total:
        raise ValueError("%s says %d waypoints but has %d" % (name, total, len(lines) - 1))
    points = []
    for n, line in enumerate(lines[1:total + 1], 2):
        values = line.replace(",", " ").split()             # lat, long, alt, heading
        if len(values) < 2:
            raise ValueError("%s line %d: need latitude, longitude" % (name, n))
        lat, lon = float(values[0]), float(values[1])       # alt and heading are ignored
        d = distance(p["home_lat"], p["home_lon"], lat, lon)
        if d > p["max_distance_m"]:
            raise ValueError("%s line %d: %.0f m from home is beyond max_distance_m" % (name, n, d))
        points.append((lat, lon, height))
    return round_corners(points, p.get("turn_radius", 30))


def round_corners(points, radius):
    """Replace each sharp corner with a curve. radius is in metres, 0 switches it off."""
    if radius <= 0 or len(points) < 3:
        return points
    lat0, lon0 = points[0][:2]
    mx = 111320 * math.cos(math.radians(lat0))
    xy = [((lon - lon0) * mx, (lat - lat0) * 111320) for lat, lon, _ in points]
    out = [points[0]]
    for i in range(1, len(points) - 1):
        (ax, ay), (bx, by), (cx, cy) = xy[i - 1], xy[i], xy[i + 1]
        la, lc = math.hypot(ax - bx, ay - by), math.hypot(cx - bx, cy - by)
        if la < 1 or lc < 1:
            out.append(points[i])
            continue
        cos_turn = -((ax - bx) * (cx - bx) + (ay - by) * (cy - by)) / (la * lc)
        turn = math.acos(max(-1, min(1, cos_turn)))
        if not math.radians(15) < turn < math.radians(150):     # nearly straight, or a U-turn
            out.append(points[i])
            continue
        d = min(radius * math.tan(turn / 2), 0.45 * la, 0.45 * lc)
        p0 = (bx + (ax - bx) / la * d, by + (ay - by) / la * d)
        p2 = (bx + (cx - bx) / lc * d, by + (cy - by) / lc * d)
        for k in range(7):
            t = k / 6
            x = (1 - t) ** 2 * p0[0] + 2 * t * (1 - t) * bx + t * t * p2[0]
            y = (1 - t) ** 2 * p0[1] + 2 * t * (1 - t) * by + t * t * p2[1]
            out.append((lat0 + y / 111320, lon0 + x / mx, points[i][2]))
    out.append(points[-1])
    return out


class Drone:
    def __init__(self, conn, baud):
        self.c = mavutil.mavlink_connection(conn, baud=baud, source_system=255)
        print("Waiting for the flight controller...")
        while True:
            hb = self.c.wait_heartbeat()
            if hb.type != M.MAV_TYPE_GCS:
                break
        self.c.target_system, self.c.target_component = hb.get_srcSystem(), 1
        self.c.mav.request_data_stream_send(self.c.target_system, 1, M.MAV_DATA_STREAM_ALL, 5, 1)
        self.mode = self.armed = self.pos = self.hdg = None
        self.reached = -1
        self.vel = (0.0, 0.0, 0.0)  # north, east, down in m/s
        self.expect = None          # mode this script put the drone in
        self.last_hb = 0
        self.points = []
        self.handled = read_flag()  # last flag acted on; 4 and 9 interrupt only when new
        self.pilot = False          # True after a pilot / failsafe mode change
        self.pump(2)
        print("Connected. Mode", self.mode)

    def pump(self, seconds=0.2, want=None):
        """Read messages, send our heartbeat, return the first message of type `want`."""
        f = read_flag()
        if f in (4, 9) and f != self.handled:
            raise Interrupt()       # checked here so it also interrupts takeoff and rotation
        end = time.time() + seconds
        while time.time() < end:
            if time.time() - self.last_hb > 1:
                self.c.mav.heartbeat_send(M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                self.last_hb = time.time()
            m = self.c.recv_match(blocking=True, timeout=0.1)
            if m is None or m.get_srcSystem() != self.c.target_system:
                continue
            t = m.get_type()
            if t == "HEARTBEAT" and m.get_srcComponent() == 1:
                self.mode = self.c.flightmode
                self.armed = bool(m.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)
            elif t == "GLOBAL_POSITION_INT":
                self.pos = (m.lat / 1e7, m.lon / 1e7, m.relative_alt / 1000)
                self.hdg = m.hdg / 100
                self.vel = (m.vx / 100, m.vy / 100, m.vz / 100)
            elif t == "MISSION_ITEM_REACHED":
                self.reached = max(self.reached, m.seq)
            elif t == "STATUSTEXT":
                print("  drone:", m.text)
            if want and t in want:
                return m
        return None

    def check_pilot(self):
        """If anyone else changes the mode (RC pilot, failsafe), stop commanding."""
        if self.expect and self.mode != self.expect:
            self.pilot = True
            raise Abort("mode changed to %s by pilot or failsafe" % self.mode)

    def command(self, cmd, *p):
        p = list(p) + [0] * (7 - len(p))
        self.c.mav.command_long_send(self.c.target_system, 1, cmd, 0, *p)
        end = time.time() + 3
        while time.time() < end:
            a = self.pump(0.3, want=("COMMAND_ACK",))
            if a and a.command == cmd:
                if a.result != 0:
                    raise Abort("command %d rejected (result %d)" % (cmd, a.result))
                return
        raise Abort("no reply to command %d" % cmd)

    def set_mode(self, name):
        self.check_pilot()                          # never override a pilot
        self.expect = None
        self.command(M.MAV_CMD_DO_SET_MODE, 1, self.c.mode_mapping()[name])
        self.wait(lambda: self.mode == name, 5, "mode " + name)
        self.expect = name

    def wait(self, done, timeout, what):
        end = time.time() + timeout
        while not done():
            if time.time() > end:
                raise Abort("timed out waiting for " + what)
            self.pump(0.2)
            self.check_pilot()

    # flag 9
    def abort(self):
        if self.pilot or (self.expect and self.mode != self.expect):
            print("ABORT not sent: the pilot or a failsafe has control")
            return
        self.expect = None
        if not self.armed:
            print("ABORT: drone is not armed")
            return
        if self.pos is None or self.pos[2] < 1:
            self.command(M.MAV_CMD_COMPONENT_ARM_DISARM, 0)
            print("ABORT: disarmed on the ground")
            return
        try:
            action = read_settings().get("abort_action", "RTL")
        except (ValueError, OSError):
            action = "RTL"          # a bad params.txt must not block an abort
        if action == "HOVER":
            self.smooth_stop()
            self.expect = None
            print("ABORT: hovering")
            return
        mode = {"RTL": "RTL", "LAND": "LAND"}.get(action, "RTL")
        self.set_mode(mode)
        self.expect = None
        print("ABORT: switched to", mode)

    def smooth_stop(self):
        """Slow down gradually (S-curve), then hold. No BRAKE mode, so no jerk."""
        self.check_pilot()
        try:
            decel = read_settings().get("stop_decel", 2.0)
        except (ValueError, OSError):
            decel = 2.0
        decel = min(max(decel, 0.5), 4.0)
        self.pump(0.3)                                  # fresh velocity reading
        vn, ve, vd = self.vel
        speed = math.sqrt(vn * vn + ve * ve + vd * vd)
        duration = max(math.pi * speed / (2 * decel), 0.5)  # decel is the peak value
        yaw = math.radians(self.hdg or 0)
        print("Slowing down from %.1f m/s over %.0f s" % (speed, duration))
        self.expect = None
        t = self.c.target_system
        # do not wait for the mode to be reported: send the velocity straight away
        self.c.mav.command_long_send(t, 1, M.MAV_CMD_DO_SET_MODE, 0, 1,
                                     self.c.mode_mapping()["GUIDED"], 0, 0, 0, 0, 0)
        start = time.time()
        while True:
            x = min((time.time() - start) / duration, 1.0)
            k = (1 + math.cos(math.pi * x)) / 2         # goes smoothly from 1 to 0
            self.c.mav.set_position_target_local_ned_send(
                0, t, 1, M.MAV_FRAME_LOCAL_NED, 0x09C7,
                0, 0, 0, vn * k, ve * k, vd * k, 0, 0, 0, yaw, 0)
            self.pump(0.1)
            if self.mode == "GUIDED":
                self.expect = "GUIDED"                  # from here a pilot change is detected
            self.check_pilot()
            if x >= 1.0:
                break
            if self.expect is None and time.time() - start > 3:
                raise Abort("flight controller did not switch to GUIDED")

    # flag 4
    def hover(self):
        if self.pos is not None and self.pos[2] < 1:
            self.expect = None
            if self.armed:
                self.command(M.MAV_CMD_COMPONENT_ARM_DISARM, 0)
            return False                            # never left the ground
        self.smooth_stop()
        print("Hovering (2 = resume, 3 = rotate, 5 = reroute, 7 = jamming route, 9 = return home)")
        return True

    # flag 2 after flag 4
    def resume(self, p):
        left = self.points[max(self.reached, 0):]
        if not left:
            return
        self.upload(left)
        self.set_mode("AUTO")
        self.command(M.MAV_CMD_DO_CHANGE_SPEED, 1, p["speed"], -1)
        print("Resuming: %d waypoints left" % len(left))

    # flag 1
    def upload(self, points):
        t = self.c.target_system
        items = [(points[0][0], points[0][1], 0)] + points    # item 0 is home in ArduPilot
        self.c.mav.mission_count_send(t, 1, len(items))
        end = time.time() + 5 + len(items)
        while time.time() < end:
            m = self.pump(1, want=("MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"))
            if m is None:
                continue
            if m.get_type() == "MISSION_ACK":
                if m.type != 0:
                    raise Abort("mission refused (code %d)" % m.type)
                self.points, self.reached = points, -1
                self.c.mav.mission_set_current_send(t, 1, 1)    # start from the first waypoint
                return
            lat, lon, alt = items[m.seq]
            self.c.mav.mission_item_int_send(
                t, 1, m.seq, M.MAV_FRAME_GLOBAL_RELATIVE_ALT, M.MAV_CMD_NAV_WAYPOINT,
                0, 1, 0, 0, 0, 0, int(round(lat * 1e7)), int(round(lon * 1e7)), alt)
        raise Abort("mission upload timed out")

    def set_return_height(self, p):
        """Below this height RTL climbs to it first; above it, RTL keeps the current height."""
        alt = p.get("rtl_alt", p["takeoff_alt"])
        if not 0 < alt <= p["max_alt"]:
            raise Abort("rtl_alt is outside 0..max_alt")
        t = self.c.target_system
        ok = False
        yaw = p.get("yaw_rate_max", 30)         # how fast the nose may swing round, deg/s
        for name, value in ((b"ATC_SLEW_YAW", yaw * 100), (b"ATC_RATE_WPY_MAX", yaw)):
            self.c.mav.param_set_send(t, 1, name, value, M.MAV_PARAM_TYPE_REAL32)
        # RTL_ALT is in cm (up to ArduPilot 4.6), RTL_ALT_M in metres (4.7 and newer)
        for name, value in ((b"RTL_ALT", alt * 100), (b"RTL_ALT_M", alt), (b"RTL_CONE_SLOPE", 0)):
            self.c.mav.param_set_send(t, 1, name, value, M.MAV_PARAM_TYPE_REAL32)
        end = time.time() + 2
        while time.time() < end and not ok:
            m = self.pump(0.3, want=("PARAM_VALUE",))
            ok = m is not None and m.param_id in ("RTL_ALT", "RTL_ALT_M")
        if ok:
            print("Return-to-home height set to %.0f m" % alt)
        else:
            print("WARNING: flight controller did not confirm the return height")

    # flag 2
    def fly(self, p):
        if self.pos is None:
            raise Abort("no GPS position yet")
        if self.pos[2] > 2:
            raise Abort("already in the air")
        d = distance(p["home_lat"], p["home_lon"], *self.pos[:2])
        if d > p["home_radius_m"]:
            raise Abort("drone is %.0f m away from home_lat/lon in params.txt" % d)
        if not 0 < p["takeoff_alt"] <= p["max_alt"]:
            raise Abort("takeoff_alt is outside 0..max_alt")
        self.set_return_height(p)
        self.expect = None
        self.set_mode("GUIDED")
        self.command(M.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        self.command(M.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, p["takeoff_alt"])
        print("Climbing to %.0f m" % p["takeoff_alt"])
        self.wait(lambda: self.pos[2] > p["takeoff_alt"] - 1.5, 30 + p["takeoff_alt"], "takeoff height")
        self.reached = -1
        self.set_mode("AUTO")
        self.command(M.MAV_CMD_DO_CHANGE_SPEED, 1, p["speed"], -1)
        print("Flying %d waypoints" % len(self.points))

    def at_end(self):
        lat, lon, alt = self.points[-1]
        return self.reached >= len(self.points) or (
            len(self.points) == 1 and distance(lat, lon, *self.pos[:2]) < 2 and abs(alt - self.pos[2]) < 2)

    # flag 3: zero velocity + yaw rate. Must be repeated, ArduPilot drops it after 3 s.
    def spin(self, p, scale=1.0):
        rate = math.radians(p["rotate_rate"]) * p["rotate_direction"] * scale
        self.c.mav.set_position_target_local_ned_send(
            0, self.c.target_system, 1, M.MAV_FRAME_LOCAL_NED, 0x05C7,
            0, 0, 0, 0, 0, 0, 0, 0, 0, 0, rate)

    def stop_spin(self, p, scale):
        """Ease the rotation out instead of stopping dead."""
        start, t = time.time(), 0.0
        while t < 1 and scale > 0:
            t = min((time.time() - start) / (SPIN_RAMP * scale), 1.0)
            self.spin(p, scale * (1 + math.cos(math.pi * t)) / 2)
            self.pump(0.1)
            self.check_pilot()

    # flag 6
    def fly_reroute(self, p):
        self.set_mode("AUTO")
        self.command(M.MAV_CMD_DO_CHANGE_SPEED, 1, p["speed"], -1)
        print("Flying new route: %d waypoints" % len(self.points))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--connect", default="udpin:127.0.0.1:14550")
    ap.add_argument("--baud", type=int, default=57600)
    a = ap.parse_args()
    drone = Drone(a.connect, a.baud)

    state, pending_rotate = "IDLE", False
    before_spin, params, last_spin = "AT_END", None, 0
    spin_start = 0

    def spin_scale():                               # 0 -> 1 along a smooth S-curve
        x = min((time.time() - spin_start) / SPIN_RAMP, 1.0)
        return (1 - math.cos(math.pi * x)) / 2
    last = drone.handled                            # a flag left over from before is NOT acted on
    was_armed, was_mode = drone.armed, drone.mode

    def reset_flag(why):
        nonlocal last
        if last == 0 and read_flag() == 0:
            return
        if write_flag(0):
            last = drone.handled = 0
            print("Flag reset to 0 (%s)" % why)

    reset_flag("script started")
    last_stamp = flag_stamp()
    tried = {}
    try:
        drone.set_return_height(read_params())
    except (Abort, Interrupt, ValueError, KeyError, OSError) as e:
        print("Return height not set:", e)
    print("Watching drone_data_flag.txt (Ctrl+C to quit)")

    loaded_file, told, told_at = "", None, 0.0

    def tell_dashboard():                           # status.json is only for the simulator's panel
        nonlocal told, told_at
        now = (read_flag(), state, loaded_file)
        if now != told or time.time() - told_at > 1:
            try:
                with open(path("status.json"), "w") as f:
                    json.dump({"flag": now[0], "state": now[1], "file": now[2], "time": time.time()}, f)
                told, told_at = now, time.time()
            except OSError:
                pass

    def start_spin():
        nonlocal state, before_spin, params, pending_rotate, last_spin, spin_start
        pending_rotate = False
        params = read_params()
        before_spin, state = state, "ROTATING"
        drone.set_mode("GUIDED")
        last_spin, spin_start = 0, time.time()
        print("Rotating continuously (4 = stop and hover)")

    while True:
        try:
            if drone.armed and drone.mode != was_mode and drone.mode in ("RTL", "SMART_RTL"):
                reset_flag("returning home")
            if was_armed and not drone.armed:       # landed, whoever started the landing
                state, drone.expect, pending_rotate = "IDLE", None, False
                drone.pilot, was_armed = False, False
                reset_flag("landed")
                print("Ready for a new mission: send 1")
            was_armed, was_mode = drone.armed, drone.mode

            stamp = flag_stamp()
            flag = read_flag()
            saved_again = flag in (1, 5, 7) and stamp != last_stamp and load_data(flag) != tried.get(flag)
            if flag is not None and (flag != last or saved_again):
                last = drone.handled = flag
                last_stamp = stamp
                print("Flag =", flag)
                if flag == 9:
                    state, pending_rotate = "DONE", False
                    try:
                        drone.abort()
                    finally:
                        reset_flag("abort")
                elif flag == 4:
                    if state == "FLYING":
                        state, pending_rotate = "HOLD", False
                        if not drone.hover():
                            state = "LOADED"
                    elif state == "ROTATING":
                        state = before_spin
                        drone.stop_spin(params, spin_scale())
                        print("Rotation stopped, hovering")
                    elif state in ("HOLD", "AT_END", "REROUTE_LOADED"):
                        print("Already hovering")
                    else:
                        print("Ignored: not flying")
                elif flag in (1, 5, 7):
                    name = COORD_FILES[flag]
                    tried[flag] = load_data(flag)
                    on_ground = state in ("IDLE", "LOADED")
                    if on_ground and flag != 1:
                        print("Ignored: on the ground send 1 first")
                    elif state == "DONE":
                        print("Ignored: returning home, wait until landed")
                    else:
                        try:                        # a bad file changes nothing
                            points = read_waypoints(read_params(), name)
                        except (ValueError, KeyError, OSError) as e:
                            print("File rejected, nothing changed:", e)
                            continue
                        pending_rotate = False
                        if state == "FLYING":       # stop before changing the route
                            state = "HOLD"
                            drone.hover()
                        elif state == "ROTATING":
                            state = before_spin
                            drone.stop_spin(params, spin_scale())
                        drone.upload(points)
                        loaded_file = name
                        state = "LOADED" if on_ground else "REROUTE_LOADED"
                        print("%s loaded: %d waypoints (%s = go)" % (name, len(points), "2" if on_ground else "6"))
                elif flag == 2:
                    if state == "LOADED":
                        state, pending_rotate, drone.pilot = "FLYING", False, False
                        drone.fly(read_params())
                    elif state == "REROUTE_LOADED":
                        state, pending_rotate = "FLYING", False
                        drone.fly_reroute(read_params())
                    elif state == "HOLD" or (state == "ROTATING" and before_spin == "HOLD"):
                        state = "FLYING"
                        drone.resume(read_params())
                    else:
                        print("Ignored: send 1 (waypoints) first")
                elif flag == 3:
                    if state == "FLYING":
                        pending_rotate = True
                        print("Will rotate at the last waypoint")
                    elif state in ("HOLD", "AT_END", "REROUTE_LOADED"):
                        start_spin()
                    else:
                        print("Ignored: not flying")
                elif flag == 6:
                    if state != "REROUTE_LOADED":
                        print("Ignored: send 5 or 7 first")
                    else:
                        state, pending_rotate = "FLYING", False
                        drone.fly_reroute(read_params())

            tell_dashboard()
            drone.pump(0.1)
            drone.check_pilot()
            if state == "FLYING" and drone.at_end():
                state = "AT_END"
                print("Reached the last waypoint")
            if state == "AT_END" and pending_rotate:
                start_spin()
            if state == "ROTATING" and time.time() - last_spin >= 0.1:
                drone.spin(params, spin_scale())
                last_spin = time.time()
            if state in ("HOLD", "AT_END", "ROTATING", "REROUTE_LOADED", "DONE") and not drone.armed:
                state, drone.expect, pending_rotate = "IDLE", None, False
        except Interrupt:
            pending_rotate = False                  # the new flag is handled at the top
        except (Abort, ValueError, KeyError, OSError) as e:
            print("STOPPED:", e)
            drone.expect, pending_rotate = None, False
            state = "IDLE" if not drone.armed else "DONE"
            if drone.armed:
                print("The drone is still armed. Use the RC or a ground station.")
            else:
                reset_flag("error on the ground")
        except KeyboardInterrupt:
            print("Quit. The script sends no more commands; the drone keeps its current mode.")
            break


if __name__ == "__main__":
    main()
