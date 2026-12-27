"""Tiny MAVLink 1/2 codec, standard library only (no pip packages, no DLLs)."""
import struct

# id: (name, crc_extra, struct format, fields in wire order)
_T = """
0 HEARTBEAT 50 IBBBBB custom_mode type autopilot base_mode system_status mavlink_version
1 SYS_STATUS 124 IIIHHhHHHHHHb onboard_control_sensors_present onboard_control_sensors_enabled onboard_control_sensors_health load voltage_battery current_battery drop_rate_comm errors_comm errors_count1 errors_count2 errors_count3 errors_count4 battery_remaining
11 SET_MODE 89 IBB custom_mode target_system base_mode
20 PARAM_REQUEST_READ 214 hBB16s param_index target_system target_component param_id
21 PARAM_REQUEST_LIST 159 BB target_system target_component
22 PARAM_VALUE 220 fHH16sB param_value param_count param_index param_id param_type
23 PARAM_SET 168 fBB16sB param_value target_system target_component param_id param_type
24 GPS_RAW_INT 24 QiiiHHHHBB time_usec lat lon alt eph epv vel cog fix_type satellites_visible
30 ATTITUDE 39 Iffffff time_boot_ms roll pitch yaw rollspeed pitchspeed yawspeed
32 LOCAL_POSITION_NED 185 Iffffff time_boot_ms x y z vx vy vz
33 GLOBAL_POSITION_INT 104 IiiiihhhH time_boot_ms lat lon alt relative_alt vx vy vz hdg
40 MISSION_REQUEST 230 HBBB seq target_system target_component mission_type
42 MISSION_CURRENT 28 H seq
43 MISSION_REQUEST_LIST 132 BBB target_system target_component mission_type
44 MISSION_COUNT 221 HBBB count target_system target_component mission_type
45 MISSION_CLEAR_ALL 232 BBB target_system target_component mission_type
46 MISSION_ITEM_REACHED 11 H seq
47 MISSION_ACK 153 BBBB target_system target_component type mission_type
51 MISSION_REQUEST_INT 196 HBBB seq target_system target_component mission_type
73 MISSION_ITEM_INT 38 ffffiifHHBBBBBB param1 param2 param3 param4 x y z seq command target_system target_component frame current autocontinue mission_type
74 VFR_HUD 20 ffffhH airspeed groundspeed alt climb heading throttle
75 COMMAND_INT 158 ffffiifHBBBBB param1 param2 param3 param4 x y z command target_system target_component frame current autocontinue
76 COMMAND_LONG 152 fffffffHBBB param1 param2 param3 param4 param5 param6 param7 command target_system target_component confirmation
77 COMMAND_ACK 143 HBBiBB command result progress result_param2 target_system target_component
84 SET_POSITION_TARGET_LOCAL_NED 143 IfffffffffffHBBB time_boot_ms x y z vx vy vz afx afy afz yaw yaw_rate type_mask target_system target_component coordinate_frame
86 SET_POSITION_TARGET_GLOBAL_INT 5 IiifffffffffHBBB time_boot_ms lat_int lon_int alt vx vy vz afx afy afz yaw yaw_rate type_mask target_system target_component coordinate_frame
242 HOME_POSITION 104 iiifffffffffff latitude longitude altitude x y z q1 q2 q3 q4 approach_x approach_y approach_z _pad
253 STATUSTEXT 83 B50s severity text
"""
MSG = {}
for line in _T.strip().splitlines():
    p = line.split()
    MSG[int(p[0])] = (p[1], int(p[2]), "<" + p[3], p[4:])
# HOME_POSITION base payload: 3 ints + 10 floats (position, q[4], approach[3])
MSG[242] = ("HOME_POSITION", 104, "<iiiffffffffff", MSG[242][3][:13])
ID = {v[0]: k for k, v in MSG.items()}


def _crc(data, crc=0xFFFF):
    for b in data:
        t = (b ^ (crc & 0xFF)) & 0xFF
        t = (t ^ (t << 4)) & 0xFF
        crc = ((crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4)) & 0xFFFF
    return crc


def pack(name, frame_seq, sysid=1, compid=1, **f):
    mid = ID[name]
    _, extra, fmt, fields = MSG[mid]
    vals = []
    for k, code in zip(fields, _codes(fmt)):
        v = f.get(k, b"" if code == "s" else 0)
        if code == "s":
            v = v.encode() if isinstance(v, str) else v
        elif code != "f":
            v = int(v)
        vals.append(v)
    payload = struct.pack(fmt, *vals).rstrip(b"\0") or b"\0"
    head = struct.pack("<BBBBBB", len(payload), 0, 0, frame_seq & 255, sysid, compid) + mid.to_bytes(3, "little")
    crc = _crc(head + payload + bytes([extra]))
    return b"\xfd" + head + payload + struct.pack("<H", crc)


def _codes(fmt):
    num = ""
    for c in fmt[1:]:
        if c.isdigit():
            num += c
        else:
            yield c
            num = ""


def parse(data):
    """Yield (name, fields, sysid, compid) for every good frame in a UDP datagram."""
    i, n = 0, len(data)
    while i < n:
        stx = data[i]
        if stx == 0xFD and i + 12 <= n:
            ln, inc = data[i + 1], data[i + 2]
            end = i + 10 + ln
            sysid, compid = data[i + 5], data[i + 6]
            mid = int.from_bytes(data[i + 7:i + 10], "little")
            payload = data[i + 10:end]
            tail = 2 + (13 if inc & 1 else 0)
        elif stx == 0xFE and i + 8 <= n:
            ln = data[i + 1]
            end = i + 6 + ln
            sysid, compid, mid = data[i + 3], data[i + 4], data[i + 5]
            payload = data[i + 6:end]
            tail = 2
        else:
            i += 1
            continue
        if end + 2 > n:
            break
        if mid in MSG:
            name, extra, fmt, fields = MSG[mid]
            if _crc(data[i + 1:end] + bytes([extra])) != int.from_bytes(data[end:end + 2], "little"):
                i += 1
                continue
            size = struct.calcsize(fmt)
            vals = struct.unpack(fmt, payload[:size].ljust(size, b"\0"))
            d = {k: (v.split(b"\0")[0].decode(errors="replace") if isinstance(v, bytes) else v)
                 for k, v in zip(fields, vals)}
            yield name, d, sysid, compid
        i = end + tail
