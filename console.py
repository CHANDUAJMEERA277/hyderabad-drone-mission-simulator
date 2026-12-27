#!/usr/bin/env python3
"""Type one command at a time. Start sim.py first, then: python console.py"""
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
        print("  REJECTED")
    else:
        print("  accepted")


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



HELP = """  guided              set GUIDED mode
  arm / disarm
  takeoff 100         height in metres
  goto 100 50 100     north east height (metres from home)
  vel 5 0 0           forward right up (m/s) for 3 seconds
  yaw 90              heading in degrees
  land / rtl
  status / quit"""

def wait_heartbeat():
    global peer
    print("Waiting for the simulator...")
    while "HEARTBEAT" not in tel:
        try:
            data, peer = s.recvfrom(4096)
        except OSError:
            continue
        for name, m, _, _ in mav.parse(data):
            tel[name] = m

def target(**f):
    send("SET_POSITION_TARGET_LOCAL_NED", target_system=1, target_component=1, **f)

import queue, threading, math
lines = queue.Queue()
def reader():
    while True:
        try:
            lines.put(input("> "))
        except EOFError:
            lines.put("quit")
            return

wait_heartbeat()
print(HELP)
threading.Thread(target=reader, daemon=True).start()
while True:
    pump(0.2)                       # keeps heartbeat going while you type
    if lines.empty():
        continue
    w = lines.get().split()
    if not w:
        continue
    try:
        c, a = w[0].lower(), [float(x) for x in w[1:]]
        if c == "quit":
            break
        elif c == "guided": command(176, 1, 4)
        elif c == "arm": command(400, 1)
        elif c == "disarm": command(400, 0)
        elif c == "takeoff": command(22, 0, 0, 0, 0, 0, 0, a[0])
        elif c == "land": command(21)
        elif c == "rtl": command(20)
        elif c == "yaw": command(115, a[0], 0, 1, 0)
        elif c == "goto": target(coordinate_frame=1, type_mask=0x0DF8, x=a[0], y=a[1], z=-a[2])
        elif c == "vel": target(coordinate_frame=8, type_mask=0x0DC7, vx=a[0], vy=a[1], vz=-a[2])
        elif c == "status":
            p = tel.get("LOCAL_POSITION_NED", {})
            print("  north %.1f  east %.1f  height %.1f" % (p.get("x", 0), p.get("y", 0), -p.get("z", 0)))
        else:
            print(HELP)
    except (IndexError, ValueError):
        print(HELP)
