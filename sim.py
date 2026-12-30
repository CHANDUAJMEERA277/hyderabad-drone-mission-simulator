#!/usr/bin/env python3
"""Hyderabad (HITEC City) drone simulator: ArduCopter-like MAVLink vehicle + 3D web view.

    python sim.py                 then open http://127.0.0.1:8000

Telemetry is sent to udp 127.0.0.1:14550. Commands are accepted on udp 14555
(or as replies to the telemetry packets). Standard library only.
"""
import argparse, json, math, os, random, select, socket, threading, time
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from functools import partial

import mavlink_min as mav

HOME_LAT, HOME_LON, HOME_ALT = 17.4474, 78.3762, 560.0   # HITEC City (altitude approximate)
M_LAT = 111320.0
M_LON = M_LAT * math.cos(math.radians(HOME_LAT))
MODES = {0: "STABILIZE", 3: "AUTO", 4: "GUIDED", 5: "LOITER", 6: "RTL", 9: "LAND", 17: "BRAKE"}
MAX_H, MAX_UP, MAX_DOWN, ACC_H, ACC_V = 15.0, 6.0, 4.0, 4.0, 3.0
RTL_ALT, MAX_ALT = 150.0, 500.0
ACCEPTED, DENIED, UNSUPPORTED, FAILED = 0, 2, 3, 4


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def to_ne(lat_e7, lon_e7):
    return (lat_e7 / 1e7 - HOME_LAT) * M_LAT, (lon_e7 / 1e7 - HOME_LON) * M_LON


class Vehicle:
    def __init__(self, say):
        self.say = say
        self.mission, self.log, self.buildings = [], [], []
        self.speed = 10.0
        self.rtl_alt = RTL_ALT
        self.wind = (0.0, 0.0)          # north, east, m/s
        self.yaw_max = 1.6
        self.reset()

    def reset(self):
        self.n = self.e = self.u = 0.0
        self.vn = self.ve = self.vu = 0.0
        self.yaw = self.pitch = self.roll = self.yawrate = 0.0
        self.mode, self.armed, self.crashed = 0, False, False
        self.battery, self.idle = 100.0, 0.0
        self.clear_targets()

    def clear_targets(self):
        self.tpos = self.tvel = self.tyaw = None
        self.tyawrate, self.vel_time = 0.0, 0.0
        self.phase, self.wp, self.done = 0, 0, False
        self.through = False
        self.reached = []

    @property
    def flying(self):
        return self.u > 0.05

    def note(self, text, sev=6):
        self.log = (self.log + [time.strftime("%H:%M:%S ") + text])[-8:]
        self.say(sev, text)

    # ----- commands -----
    def set_mode(self, m):
        if m not in MODES or self.crashed:
            return False
        self.clear_targets()
        self.mode = m
        if m == 4:
            self.tpos = (self.n, self.e, self.u)
        if m in (5, 9, 17):                     # LAND also holds its spot while coming down
            self.tpos = (self.n, self.e, self.u)
        self.note("Mode " + MODES[m])
        return True

    def arm(self, on, force=False):
        if on:
            if self.crashed or self.battery <= 5:
                return False
            if self.mode not in (0, 4, 5):
                self.note("Arm: mode not armable", 3)
                return False
            self.armed, self.idle = True, 0.0
        else:
            if self.flying and not force:
                return False
            self.armed = False
        self.note("Armed" if on else "Disarmed")
        return True

    def takeoff(self, alt):
        if self.mode != 4 or not self.armed or self.flying or alt <= 0:
            return False
        self.tpos, self.tvel = (self.n, self.e, min(alt, MAX_ALT)), None
        self.note("Takeoff to %.0f m" % alt)
        return True

    def goto(self, n, e, u):
        self.tpos, self.tvel = (n, e, clamp(u, 0, MAX_ALT)), None

    def position_target(self, m, is_global):
        if self.mode != 4 or not self.armed or not self.flying:
            return False
        mask, frame = m["type_mask"], m["coordinate_frame"]
        body = frame in (8, 9)
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)

        def rot(x, y):
            return (x * cy - y * sy, x * sy + y * cy) if body else (x, y)

        if not mask & 1024:
            self.tyaw = math.radians(0) + m["yaw"] + (self.yaw if body else 0)
            self.tyawrate = 0.0
        if not mask & 2048:
            self.tyaw, self.tyawrate = None, m["yaw_rate"]
            self.vel_time = time.time()
        if (mask & 7) != 7:                                   # position
            if is_global:
                n, e = to_ne(m["lat_int"], m["lon_int"])
                u = m["alt"] - (HOME_ALT if frame in (0, 5) else 0)
            else:
                n, e = rot(m["x"], m["y"])
                u = -m["z"]
                if frame in (7, 8, 9):                        # offset from here
                    n, e, u = n + self.n, e + self.e, u + self.u
            self.goto(n, e, u)
        elif (mask & 56) != 56:                               # velocity
            vn, ve = rot(m["vx"], m["vy"])
            self.tvel, self.tpos, self.vel_time = (vn, ve, -m["vz"]), None, time.time()
        return True

    # ----- mission -----
    def mission_step(self):
        self.through = False
        if self.wp >= len(self.mission):
            if not self.done:
                self.done = True
                self.note("Mission complete: holding")
            return
        it = self.mission[self.wp]
        cmd = it["command"]
        if cmd == 20:
            self.set_mode(6)
            return
        if cmd == 21:
            self.set_mode(9)
            return
        if cmd == 178:
            self.speed = clamp(it["param2"], 1, MAX_H)
            self.wp += 1
            return
        if cmd not in (16, 22):
            self.wp += 1
            return
        n, e = (self.n, self.e) if cmd == 22 or (it["x"] == 0 and it["y"] == 0) else to_ne(it["x"], it["y"])
        u = it["z"] - (HOME_ALT if it["frame"] in (0, 5) else 0)
        self.goto(n, e, u)
        nxt = self.mission[self.wp + 1] if self.wp + 1 < len(self.mission) else None
        if nxt and nxt["command"] == 16:        # carry speed through unless it is a sharp turn
            nn, ne = to_ne(nxt["x"], nxt["y"])
            a, b = (n - self.n, e - self.e), (nn - n, ne - e)
            la, lb = math.hypot(*a), math.hypot(*b)
            self.through = la < 6 or (lb > 0 and (a[0] * b[0] + a[1] * b[1]) / (la * lb) > 0)
        if math.dist((n, e, u), (self.n, self.e, self.u)) < (5 if self.through else 1.5):
            self.note("Reached item %d" % it["seq"])
            self.reached.append(it["seq"])
            self.wp += 1

    # ----- physics -----
    def step(self, dt):
        if self.crashed:
            self.vu -= 9.81 * dt
            self.u = max(0.0, self.u + self.vu * dt)
            if self.u == 0:
                self.vu = self.vn = self.ve = 0
            self.roll += 6 * dt if self.u > 0 else 0
            return
        if self.armed:
            self.battery = max(0.0, self.battery - dt * (0.06 if self.flying else 0.01))
        if self.flying and self.battery < 15 and self.mode not in (6, 9):
            self.note("Battery low: RTL", 2)
            self.set_mode(6)

        dn = de = du = 0.0
        m = self.mode
        if self.armed:
            if m == 3:
                self.mission_step()
                m = self.mode
            if m == 6:                                        # climb, fly home, land
                if self.phase == 0:
                    self.tpos = (self.n, self.e, max(self.rtl_alt, self.u))
                    self.phase = 1
                elif self.phase == 1 and abs(self.u - self.tpos[2]) < 1:
                    self.tpos, self.phase = (0.0, 0.0, self.tpos[2]), 2
                elif self.phase == 2 and math.hypot(self.n, self.e) < 0.8:
                    self.set_mode(9)
                    self.tpos = (0.0, 0.0, self.u)      # come down exactly over home
                    m = 9
            if m == 9:
                du = -0.6 if self.u < 8 else -MAX_DOWN * 0.6
                if not self.flying:
                    self.arm(False)
                elif self.tpos is not None:             # steer back against wind drift
                    dn = clamp((self.tpos[0] - self.n) * 1.2, -2, 2)
                    de = clamp((self.tpos[1] - self.e) * 1.2, -2, 2)
            elif self.tvel is not None:
                if time.time() - self.vel_time > 3.0:         # same timeout as ArduPilot
                    self.tvel, self.tpos = None, (self.n, self.e, self.u)
                    self.tyawrate = 0.0
                else:
                    dn, de, du = self.tvel
            if self.tpos is not None and m != 9:
                en, ee, eu = self.tpos[0] - self.n, self.tpos[1] - self.e, self.tpos[2] - self.u
                dist = math.hypot(en, ee)
                if dist > 0.05:
                    v = self.speed if self.through and m == 3 else min(self.speed, math.sqrt(1.4 * ACC_H * dist), dist * 1.2)
                    dn, de = en / dist * v, ee / dist * v
                du = math.copysign(min(math.sqrt(1.4 * ACC_V * abs(eu)), abs(eu) * 1.5), eu)

        h = math.hypot(dn, de)
        if h > MAX_H:
            dn, de = dn * MAX_H / h, de * MAX_H / h
        du = clamp(du, -MAX_DOWN, MAX_UP)
        if not self.armed:
            dn = de = 0
            du = -MAX_DOWN * 2 if self.flying else 0
        acc = 2.5 if m == 3 else ACC_H
        an = clamp((dn - self.vn) * 3, -acc, acc)
        ae = clamp((de - self.ve) * 3, -acc, acc)
        au = clamp((du - self.vu) * 4, -ACC_V, ACC_V)
        self.vn += an * dt
        self.ve += ae * dt
        self.vu += au * dt
        if not self.flying and self.vu <= 0:
            self.u = self.vu = self.vn = self.ve = 0.0
        self.n += self.vn * dt
        self.e += self.ve * dt
        self.u = max(0.0, self.u + self.vu * dt)
        if self.u >= MAX_ALT:
            self.u, self.vu = MAX_ALT, min(self.vu, 0)

        # yaw
        rate = self.tyawrate if time.time() - self.vel_time <= 3.0 else 0.0
        if self.tyaw is not None:
            rate = clamp(wrap(self.tyaw - self.yaw) * 2, -1.6, 1.6)
        elif not rate and m in (3, 6) and math.hypot(self.vn, self.ve) > 1:
            want = clamp(wrap(math.atan2(self.ve, self.vn) - self.yaw) * 2, -self.yaw_max, self.yaw_max)
            rate = self.yawrate + clamp(want - self.yawrate, -dt, dt)
        if not self.flying:
            rate = 0.0
        self.yawrate = rate
        self.yaw = wrap(self.yaw + rate * dt)

        # tilt from acceleration + drag (NED: nose down is negative pitch)
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        wn, we = self.wind
        if self.flying and (wn or we):              # gusts push it a little; it leans into the wind
            self.vn += (0.15 * wn + random.gauss(0, 0.25 * math.hypot(wn, we))) * dt
            self.ve += (0.15 * we + random.gauss(0, 0.25 * math.hypot(wn, we))) * dt
        fx = an + 0.18 * (self.vn - wn)
        fy = ae + 0.18 * (self.ve - we)
        fwd, right = fx * cy + fy * sy, -fx * sy + fy * cy
        k = min(1, dt * 8)
        self.pitch += ((-math.atan2(fwd, 9.81) if self.flying else 0) - self.pitch) * k
        self.roll += ((math.atan2(right, 9.81) if self.flying else 0) - self.roll) * k

        if self.armed and not self.flying and m in (0, 4, 5) and (self.tpos is None or self.tpos[2] <= 0):
            self.idle += dt
            if self.idle > 15:
                self.arm(False)
        else:
            self.idle = 0.0
        if self.flying and self.hit():
            self.crashed, self.armed, self.vu = True, False, 0.0
            self.note("CRASH: hit a building (press Reset)", 2)

    def hit(self):
        x, y = self.e, self.n
        for x0, x1, y0, y1, h, pts in self.buildings:
            if self.u < h and x0 <= x <= x1 and y0 <= y <= y1:
                inside, j = False, len(pts) - 1
                for i in range(len(pts)):
                    (xi, yi), (xj, yj) = pts[i], pts[j]
                    if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi) + xi:
                        inside = not inside
                    j = i
                if inside:
                    return True
        return False


class Recorder:
    """Saves one CSV per flight (from arming to disarming) in flight_reports/."""

    def __init__(self, folder):
        self.folder, self.rows, self.next = folder, [], 0.0

    def update(self, v):
        if v.armed:
            if time.time() >= self.next:
                self.next = time.time() + 0.5
                self.rows.append((time.time(), HOME_LAT + v.n / M_LAT, HOME_LON + v.e / M_LON, v.u,
                                  math.hypot(v.vn, v.ve), math.degrees(v.yaw) % 360, MODES[v.mode],
                                  v.battery, v.n, v.e))
            return
        rows, self.rows, self.next = self.rows, [], 0.0
        if len(rows) < 4 or max(r[3] for r in rows) < 1:      # never left the ground
            return
        dist = sum(math.hypot(b[8] - a[8], b[9] - a[9]) for a, b in zip(rows, rows[1:]))
        summary = "%.0f s, %.0f m travelled, max height %.0f m, max speed %.1f m/s, battery used %.0f %%" % (
            rows[-1][0] - rows[0][0], dist, max(r[3] for r in rows), max(r[4] for r in rows),
            rows[0][7] - rows[-1][7])
        name = time.strftime("flight_%Y%m%d_%H%M%S.csv")
        try:
            os.makedirs(self.folder, exist_ok=True)
            with open(os.path.join(self.folder, name), "w") as f:
                f.write("# " + summary + ("  (CRASHED)" if v.crashed else "") + "\n")
                f.write("seconds,lat,lon,height_m,speed_ms,heading_deg,mode,battery_pct\n")
                for r in rows:
                    f.write("%.1f,%.7f,%.7f,%.1f,%.1f,%.0f,%s,%.0f\n" % ((r[0] - rows[0][0],) + r[1:8]))
        except OSError as e:
            v.note("Flight report not saved: %s" % e, 2)
            return
        v.note("Flight report " + name + ": " + summary)


HERE = os.path.dirname(os.path.abspath(__file__))


def read_text(name):
    try:
        with open(os.path.join(HERE, name)) as f:
            return f.read().strip()
    except (OSError, UnicodeDecodeError):
        return ""


def script_status():
    try:
        d = json.loads(read_text("status.json"))
        d["alive"] = time.time() - d["time"] < 4
        return d
    except (ValueError, KeyError, TypeError):
        return {"alive": False}


class Link:
    def __init__(self, listen, gcs, lock):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((listen, 14555))
        self.peers = {gcs: 0.0}
        self.seq, self.lock = 0, lock
        self.boot = time.time()
        self.v = Vehicle(self.status)
        self.recorder = Recorder(os.path.join(HERE, "flight_reports"))
        self.upload = None
        self.gcs_seen = None

    def send(self, name, **f):
        self.seq += 1
        data = mav.pack(name, self.seq, **f)
        for peer in list(self.peers):
            try:
                self.sock.sendto(data, peer)
            except OSError:
                pass

    def status(self, sev, text):
        self.send("STATUSTEXT", severity=sev, text=text[:50])

    def ack(self, cmd, result, src):
        self.send("COMMAND_ACK", command=cmd, result=result, target_system=src[0], target_component=src[1])

    def command(self, m, src):
        v, c, p1, p2 = self.v, m["command"], m["param1"], m["param2"]
        r = lambda ok: ACCEPTED if ok else FAILED
        if c == 400:
            res = r(v.arm(p1 == 1, force=p2 == 21196))
        elif c == 176:
            res = r(v.set_mode(int(p2)))
        elif c == 22:
            res = r(v.takeoff(m.get("param7", m.get("z", 0))))
        elif c == 21:
            res = r(v.set_mode(9))
        elif c == 20:
            res = r(v.set_mode(6))
        elif c == 300:
            res = r(bool(v.mission) and v.armed and v.set_mode(3))
        elif c == 115:                                        # condition yaw
            ok = v.mode == 4 and v.flying
            if ok:
                ang, direction, rel = math.radians(p1), m["param3"] or 1, m["param4"]
                v.tyaw = wrap(v.yaw + direction * ang) if rel else wrap(ang)
                v.tyawrate = 0
            res = r(ok)
        elif c == 178:
            res = r(p2 > 0)
            if p2 > 0:
                v.speed = clamp(p2, 1, MAX_H)
        elif c == 192 and "x" in m:                           # DO_REPOSITION
            ok = v.mode == 4 or (int(p2) & 1 and v.set_mode(4))
            ok = bool(ok) and v.flying
            if ok:
                n, e = to_ne(m["x"], m["y"])
                v.goto(n, e, m["z"] - (HOME_ALT if m["frame"] in (0, 5) else 0))
                if p1 > 0:
                    v.speed = clamp(p1, 1, MAX_H)
            res = r(ok)
        elif c == 512:                                        # request message
            ok = int(p1) == 242
            if ok:
                self.send_home()
            res = ACCEPTED if ok else UNSUPPORTED
        elif c == 511:
            res = ACCEPTED                                    # rates are fixed
        else:
            res = UNSUPPORTED
        self.ack(c, res, src)

    def send_home(self):
        self.send("HOME_POSITION", latitude=HOME_LAT * 1e7, longitude=HOME_LON * 1e7,
                  altitude=HOME_ALT * 1000, q1=1.0)

    def params(self):
        return [("SYSID_THISMAV", 1), ("WPNAV_SPEED", self.v.speed * 100), ("RTL_ALT", self.v.rtl_alt * 100), ("RTL_CONE_SLOPE", 0), ("FRAME_CLASS", 1)]

    def send_param(self, i):
        p = self.params()
        self.send("PARAM_VALUE", param_id=p[i][0], param_value=p[i][1], param_type=9,
                  param_count=len(p), param_index=i)

    def handle(self, name, m, sysid, compid):
        v, src = self.v, (sysid, compid)
        if m.get("target_system", 1) not in (0, 1):
            return
        if name == "HEARTBEAT":
            if m["type"] == 6:
                self.gcs_seen = time.time()
        elif name in ("COMMAND_LONG", "COMMAND_INT"):
            self.command(m, src)
        elif name == "SET_MODE":
            self.ack(11, ACCEPTED if v.set_mode(m["custom_mode"]) else FAILED, src)
        elif name.startswith("SET_POSITION_TARGET"):
            v.position_target(m, name.endswith("GLOBAL_INT"))
        elif name == "PARAM_SET":
            if m["param_id"] == "RTL_ALT":
                v.rtl_alt = clamp(m["param_value"] / 100, 2, MAX_ALT)
                self.send_param([p[0] for p in self.params()].index("RTL_ALT"))
            elif m["param_id"] in ("ATC_SLEW_YAW", "ATC_RATE_WPY_MAX"):
                deg = m["param_value"] / (100 if m["param_id"] == "ATC_SLEW_YAW" else 1)
                v.yaw_max = math.radians(clamp(deg, 5, 90))
        elif name == "PARAM_REQUEST_LIST":
            for i in range(len(self.params())):
                self.send_param(i)
        elif name == "PARAM_REQUEST_READ":
            names = [p[0] for p in self.params()]
            i = m["param_index"] if m["param_index"] >= 0 else (names.index(m["param_id"]) if m["param_id"] in names else -1)
            if 0 <= i < len(names):
                self.send_param(i)
        elif name == "MISSION_COUNT":
            if m["mission_type"] != 0 or not 0 < m["count"] <= 500:
                self.send("MISSION_ACK", target_system=sysid, target_component=compid,
                          type=0 if m["count"] == 0 else 1, mission_type=m["mission_type"])
                return
            self.upload = {"count": m["count"], "items": []}
            self.send("MISSION_REQUEST_INT", seq=0, target_system=sysid, target_component=compid)
        elif name == "MISSION_ITEM_INT" and self.upload:
            u = self.upload
            if m["seq"] == len(u["items"]):
                u["items"].append(m)
            if len(u["items"]) < u["count"]:
                self.send("MISSION_REQUEST_INT", seq=len(u["items"]), target_system=sysid, target_component=compid)
            else:
                # item 0 is "home" in ArduPilot missions, so it is not flown
                v.mission = u["items"][1:]
                self.stored, self.upload = u["items"], None
                self.send("MISSION_ACK", target_system=sysid, target_component=compid, type=0)
                v.note("Mission received: %d items" % len(v.mission))
        elif name == "MISSION_REQUEST_LIST":
            n = len(getattr(self, "stored", [])) if m["mission_type"] == 0 else 0
            self.send("MISSION_COUNT", count=n, target_system=sysid, target_component=compid,
                      mission_type=m["mission_type"])
        elif name in ("MISSION_REQUEST_INT", "MISSION_REQUEST"):
            st = getattr(self, "stored", [])
            if m["seq"] < len(st):
                self.send("MISSION_ITEM_INT", **dict(st[m["seq"]], target_system=sysid, target_component=compid))
        elif name == "MISSION_CLEAR_ALL":
            v.mission, self.stored = [], []
            self.send("MISSION_ACK", target_system=sysid, target_component=compid, type=0)

    def telemetry(self, tick):
        v = self.v
        while v.reached:
            self.send("MISSION_ITEM_REACHED", seq=v.reached.pop(0))
        ms = int((time.time() - self.boot) * 1000)
        lat, lon = int((HOME_LAT + v.n / M_LAT) * 1e7), int((HOME_LON + v.e / M_LON) * 1e7)
        hdg = math.degrees(v.yaw) % 360
        gs = math.hypot(v.vn, v.ve)
        self.send("ATTITUDE", time_boot_ms=ms, roll=v.roll, pitch=v.pitch, yaw=v.yaw, yawspeed=v.yawrate)
        self.send("GLOBAL_POSITION_INT", time_boot_ms=ms, lat=lat, lon=lon, alt=(HOME_ALT + v.u) * 1000,
                  relative_alt=v.u * 1000, vx=v.vn * 100, vy=v.ve * 100, vz=-v.vu * 100, hdg=hdg * 100)
        self.send("LOCAL_POSITION_NED", time_boot_ms=ms, x=v.n, y=v.e, z=-v.u, vx=v.vn, vy=v.ve, vz=-v.vu)
        if tick % 2 == 0:
            self.send("VFR_HUD", airspeed=gs, groundspeed=gs, alt=HOME_ALT + v.u, climb=v.vu,
                      heading=int(hdg), throttle=40 if v.flying else 0)
        if tick % 5 == 0:
            self.send("GPS_RAW_INT", time_usec=ms * 1000, lat=lat, lon=lon, alt=(HOME_ALT + v.u) * 1000,
                      eph=70, epv=110, vel=gs * 100, cog=math.degrees(math.atan2(v.ve, v.vn)) % 360 * 100,
                      fix_type=6, satellites_visible=17)
        if tick % 10 == 0:
            base = 1 | (128 if v.armed else 0) | (8 if v.mode in (3, 4, 6) else 0)
            self.send("HEARTBEAT", type=2, autopilot=3, base_mode=base, custom_mode=v.mode,
                      system_status=6 if v.crashed else 4 if v.armed else 3, mavlink_version=3)
            self.send("SYS_STATUS", voltage_battery=13200 + v.battery * 36, current_battery=900 if v.armed else 30,
                      battery_remaining=v.battery)
            self.send("MISSION_CURRENT", seq=v.wp + 1 if v.mode == 3 else 0)

    def run(self):
        dt, tick, nxt = 0.02, 0, time.time()
        while True:
            wait = max(0.0, nxt - time.time())
            if select.select([self.sock], [], [], wait)[0]:
                try:
                    data, addr = self.sock.recvfrom(4096)
                except OSError:                               # Windows: nobody on 14550 yet
                    continue
                with self.lock:
                    for name, m, sysid, compid in mav.parse(data):
                        self.peers[addr] = time.time()
                        self.handle(name, m, sysid, compid)
                continue
            nxt += dt
            tick += 1
            with self.lock:
                v = self.v
                v.step(dt)
                self.recorder.update(v)
                if self.gcs_seen and time.time() - self.gcs_seen > 5:
                    self.gcs_seen = None
                    if v.flying and v.mode == 4:
                        v.note("GCS link lost: RTL", 2)
                        v.set_mode(6)
                if tick % 5 == 0:                             # 10 Hz
                    self.telemetry(tick // 5)

    def state(self):
        v = self.v
        return {"n": v.n, "e": v.e, "u": v.u, "vn": v.vn, "ve": v.ve, "vu": v.vu,
                "yaw": v.yaw, "pitch": v.pitch, "roll": v.roll, "armed": v.armed, "crashed": v.crashed,
                "mode": MODES[v.mode], "battery": v.battery, "log": v.log,
                "lat": HOME_LAT + v.n / M_LAT, "lon": HOME_LON + v.e / M_LON,
                "home": [HOME_LAT, HOME_LON], "wind": list(v.wind), "wp": v.wp,
                "mission": [[*to_ne(i["x"], i["y"]), i["z"]] for i in v.mission
                            if i["command"] == 16 and (i["x"] or i["y"])],
                "flag": (read_text("drone_data_flag.txt").split("\n") + [""])[0].strip(), "script": script_status()}


class Web(SimpleHTTPRequestHandler):
    extensions_map = {**SimpleHTTPRequestHandler.extensions_map, ".js": "text/javascript"}

    def __init__(self, *a, link=None, **k):
        self.link = link
        super().__init__(*a, **k)

    def log_message(self, *a):
        pass

    def reply(self, obj):
        body = json.dumps(obj).encode()
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path == "/state":
            with self.link.lock:
                s = self.link.state()
            return self.reply(s)
        super().do_GET()

    def do_POST(self):
        # only this page may post (blocks other websites open in the same browser)
        if self.headers.get("X-Sim") != "1":
            return self.send_error(403)
        data = self.rfile.read(int(self.headers.get("Content-Length", 0)))
        with self.link.lock:
            v = self.link.v
            if self.path == "/reset":
                v.reset()
                v.note("Simulator reset")
            elif self.path == "/wind":
                w = json.loads(data)
                speed, from_deg = max(0.0, min(float(w["speed"]), 12.0)), math.radians(float(w["from"]))
                v.wind = (-speed * math.cos(from_deg), -speed * math.sin(from_deg))
                v.note("Wind %.0f m/s" % speed if speed else "Wind calm")
            elif self.path == "/buildings":
                out = []
                for h, pts in json.loads(data):
                    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
                    out.append((min(xs), max(xs), min(ys), max(ys), h, pts))
                v.buildings = out
            else:
                return self.send_error(404)
        self.reply({"ok": True})


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--gcs", default="127.0.0.1:14550", help="where telemetry is sent")
    ap.add_argument("--listen", default="127.0.0.1", help="use 0.0.0.0 to accept commands from other PCs")
    ap.add_argument("--port", type=int, default=8000)
    a = ap.parse_args()
    host, port = a.gcs.rsplit(":", 1)
    link = Link(a.listen, (socket.gethostbyname(host), int(port)), threading.Lock())
    web = ThreadingHTTPServer(("127.0.0.1", a.port),
                              partial(Web, link=link, directory=os.path.dirname(os.path.abspath(__file__))))
    threading.Thread(target=web.serve_forever, daemon=True).start()
    print("Simulator running. Open http://127.0.0.1:%d   (Ctrl+C to stop)" % a.port)
    print("MAVLink telemetry -> udp %s, commands <- udp %s:14555" % (a.gcs, a.listen))
    try:
        link.run()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
