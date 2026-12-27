#!/usr/bin/env python3
"""Demo flight over MAVLink. Start sim.py first, then: python demo.py"""
import socket, time
import mavlink_min as mav

s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.bind(("127.0.0.1", 14550))
s.settimeout(0.2)
peer, seq, last_hb, tel = None, 0, 0.0, {}


def send(name, **f):
    global seq
    seq += 1
    s.sendto(mav.pack(name, seq, sysid=255, compid=190, **f), peer)


def pump(seconds=0.2):
    global peer, last_hb
    end = time.time() + seconds
    while time.time() < end:
        try:
            data, peer = s.recvfrom(4096)
        except OSError:
            continue
        for name, m, _, _ in mav.parse(data):
            tel[name] = m
            if name == "STATUSTEXT":
                print("  drone:", m["text"])
        if time.time() - last_hb > 1:
            send("HEARTBEAT", type=6, autopilot=8, mavlink_version=3)
            last_hb = time.time()


def command(cmd, *p):
    p = list(p) + [0] * (7 - len(p))
    tel.pop("COMMAND_ACK", None)
    send("COMMAND_LONG", command=cmd, target_system=1, target_component=1,
         **{"param%d" % (i + 1): v for i, v in enumerate(p)})
    end = time.time() + 3
    while "COMMAND_ACK" not in tel and time.time() < end:
        pump(0.05)
    if tel.get("COMMAND_ACK", {}).get("result") != 0:
        raise SystemExit("Command %d was rejected" % cmd)


def goto(north, east, alt):
    """Fly to a point given in metres from home."""
    send("SET_POSITION_TARGET_LOCAL_NED", target_system=1, target_component=1, coordinate_frame=1,
         type_mask=0x0DF8, x=north, y=east, z=-alt)
    while True:
        pump(0.3)
        p = tel.get("LOCAL_POSITION_NED", {})
        if abs(p.get("x", 1e9) - north) < 2 and abs(p.get("y", 1e9) - east) < 2 and abs(p.get("z", 1e9) + alt) < 2:
            return
        if tel.get("HEARTBEAT", {}).get("system_status") == 6:
            raise SystemExit("Drone crashed")


print("Waiting for the simulator...")
while "HEARTBEAT" not in tel:
    try:
        data, peer = s.recvfrom(4096)
        for name, m, _, _ in mav.parse(data):
            tel[name] = m
    except OSError:
        pass
command(176, 1, 4)          # GUIDED
command(400, 1)             # arm
command(22, 0, 0, 0, 0, 0, 0, 180)   # takeoff 180 m (above the towers)
while tel.get("GLOBAL_POSITION_INT", {}).get("relative_alt", 0) < 178000:
    pump()
for point in [(250, 0), (250, 250), (-200, 250), (-200, -200), (0, 0)]:
    print("Flying to", point)
    goto(point[0], point[1], 180)
command(20)                 # RTL
print("Returning home and landing")
while tel.get("HEARTBEAT", {}).get("base_mode", 128) & 128:
    pump(0.5)
print("Done")
