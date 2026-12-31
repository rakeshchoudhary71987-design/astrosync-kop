import json
import struct
import time
import urllib.request

# === ASTROSYNC-KOP BIT-EXACT PROTOCOL CONSTANTS ===
SYNC_WORD = 0xA55A
HDR_FMT = "<HHIIiiHHHBB"
HDR_SIZE = struct.calcsize(HDR_FMT)  # 28 bytes
PARITY_META = 8
SAMPLE_FMT = "<HhHh"
SAMPLE_SIZE = struct.calcsize(SAMPLE_FMT)  # 8 bytes

PRIO_NOMINAL  = 0x00
PRIO_THERMAL  = 0x01
PRIO_POWER    = 0x02
PRIO_MANEUVER = 0x04
PRIO_PARITY   = 0x40
PRIO_BLACKBOX = 0x80

def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= (b << 8)
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if (crc & 0x8000) else (crc << 1)
            crc &= 0xFFFF
    return crc

def trunc_div(a: int, b: int) -> int:
    return int(a / b)

def estimate_velocity_cm_s(samples, idx):
    if len(samples) < 2:
        return 0
    if idx == 0:
        dt = samples[1][0] - samples[0][0]
        return trunc_div((samples[1][1] - samples[0][1]) * 1000, dt) if dt > 0 else 0
    dt = samples[idx][0] - samples[idx - 1][0]
    return trunc_div((samples[idx][1] - samples[idx - 1][1]) * 1000, dt) if dt > 0 else 0

def kinematic_within_error(samples, a, b, vel_a, alt_err_cm=15):
    if b <= a + 1:
        return True
    T = samples[b][0] - samples[a][0]
    if T <= 0:
        return True
    d_alt = samples[b][1] - samples[a][1]
    v0_disp = trunc_div(vel_a * T, 1000)
    quad_term = d_alt - v0_disp
    for k in range(a + 1, b):
        dt = samples[k][0] - samples[a][0]
        lin_part = trunc_div(vel_a * dt, 1000)
        quad_part = trunc_div(quad_term * dt * dt, T * T)
        pred_alt = samples[a][1] + lin_part + quad_part
        if abs(samples[k][1] - pred_alt) > alt_err_cm:
            return False
    return True

def encode_kop_packet(apid: int, seq: int, samples: list, max_stride=16, alt_err_cm=15) -> bytes:
    t0, alt0, temp0, batt0 = samples[0]
    vel0 = estimate_velocity_cm_s(samples, 0)
    prev_alt = alt0
    flags = PRIO_NOMINAL
    keyframes = []

    def emit(s):
        nonlocal prev_alt
        dt = (s[0] - t0) & 0xFFFF
        delta = max(-32768, min(32767, s[1] - prev_alt))
        keyframes.append(struct.pack(SAMPLE_FMT, dt, delta, s[2], s[3]))
        prev_alt += delta

    emit(samples[0])
    anchor_idx = 0
    anchor_vel = vel0

    for i in range(1, len(samples)):
        is_last = (i == len(samples) - 1)
        hit_stride = (i - anchor_idx) >= max_stride
        hit_alt = not kinematic_within_error(samples, anchor_idx, i, anchor_vel, alt_err_cm)
        if hit_alt:
            flags |= PRIO_MANEUVER
        if is_last or hit_stride or hit_alt:
            emit(samples[i])
            anchor_idx = i
            anchor_vel = estimate_velocity_cm_s(samples, anchor_idx)

    hdr = struct.pack(
        HDR_FMT, SYNC_WORD, apid, seq, t0, alt0, vel0,
        len(samples), len(keyframes), max_stride, flags, 0
    )
    body = hdr + b"".join(keyframes)
    crc = crc16_ccitt(body)
    return body + struct.pack("<H", crc)

def build_xor_parity(apid: int, parity_seq: int, seq_a: int, pkt_a: bytes, seq_b: int, pkt_b: bytes) -> bytes:
    max_len = max(len(pkt_a), len(pkt_b))
    hdr = struct.pack(
        HDR_FMT, SYNC_WORD, apid, parity_seq, len(pkt_a), len(pkt_b), 0,
        max_len, 0, 0, PRIO_PARITY, 0
    )
    meta = struct.pack("<II", seq_a, seq_b)
    xor_payload = bytes(
        (pkt_a[k] if k < len(pkt_a) else 0) ^ (pkt_b[k] if k < len(pkt_b) else 0)
        for k in range(max_len)
    )
    body = hdr + meta + xor_payload
    return body + struct.pack("<H", crc16_ccitt(body))

def recover_lost_packet(surviving: bytes, parity: bytes) -> bytes:
    sync, _, _, len_a, len_b, _, max_len, _, _, flags, _ = struct.unpack(HDR_FMT, parity[:HDR_SIZE])
    assert sync == SYNC_WORD and (flags & PRIO_PARITY)
    assert crc16_ccitt(parity[:-2]) == struct.unpack("<H", parity[-2:])[0]
    seq_a, seq_b = struct.unpack("<II", parity[HDR_SIZE:HDR_SIZE + PARITY_META])
    surv_seq = struct.unpack("<I", surviving[4:8])[0]
    target_len = len_b if surv_seq == seq_a else len_a
    payload = parity[HDR_SIZE + PARITY_META:HDR_SIZE + PARITY_META + max_len]
    rec = bytes((surviving[k] if k < len(surviving) else 0) ^ payload[k] for k in range(target_len))
    assert crc16_ccitt(rec[:-2]) == struct.unpack("<H", rec[-2:])[0]
    return rec

def fetch_live_iss_sample(t_offset_ms: int):
    url = "https://api.wheretheiss.at/v1/satellites/25544"
    req = urllib.request.Request(url, headers={"User-Agent": "AstroSync-KOP/1.0"})
    with urllib.request.urlopen(req, timeout=4) as resp:
        data = json.loads(resp.read().decode("utf-8"))
        alt_km = float(data["altitude"])
        vel_kmh = float(data["velocity"])
        lat = float(data["latitude"])
        lon = float(data["longitude"])
        solar_lat = float(data["solar_lat"])
        alt_cm = int(alt_km * 100_000.0)
        temp_c_x100 = int(2150 + (solar_lat * 12))
        batt_mv = 3920 if data["visibility"] == "daylight" else 3780
        return (t_offset_ms, alt_cm, temp_c_x100, batt_mv), alt_km, vel_kmh, lat, lon

def run_live_orbital_mission(blocks=4, samples_per_block=8):
    print("===================================================================")
    print(" ASTROSYNC-KOP: LIVE ORBITAL TELEMETRY & ZERO-ARQ PACKET HEALING")
    print(" Source: Live ISS (NORAD 25544) Real-Time Orbital Telemetry Feed")
    print("===================================================================\n")

    t0 = int(time.time() * 1000)
    seq = 1
    pair = []
    total_raw = 0
    total_comp = 0
    drops = 0
    healed = 0

    for b in range(blocks):
        samples = []
        last_meta = (0.0, 0.0, 0.0, 0.0)
        for i in range(samples_per_block):
            dt_ms = int(time.time() * 1000) - t0
            sample, alt_km, vel_kmh, lat, lon = fetch_live_iss_sample(dt_ms)
            samples.append(sample)
            last_meta = (alt_km, vel_kmh, lat, lon)
            print(f"  [LIVE RX] t+{dt_ms/1000:5.1f}s | Alt: {alt_km:7.3f} km | Vel: {vel_kmh:8.1f} km/h | Lat/Lon: ({lat:6.2f}, {lon:6.2f})")
            time.sleep(1.05)

        pkt = encode_kop_packet(0x101, seq, samples)
        raw_sz = samples_per_block * 12
        comp_sz = len(pkt)
        total_raw += raw_sz
        total_comp += comp_sz
        pair.append((seq, pkt))
        print(f"--> [KOP TX] Seq #{seq:02d} Encoded | Raw: {raw_sz} B -> KOP: {comp_sz} B ({raw_sz/comp_sz:.2f}x) | CRC-16: 0x{struct.unpack('<H', pkt[-2:])[0]:04X}\n")
        seq += 1

        if len(pair) == 2:
            (seq_a, pkt_a), (seq_b, pkt_b) = pair
            par_pkt = build_xor_parity(0x101, seq, seq_a, pkt_a, seq_b, pkt_b)
            print(f"--> [XOR FEC] Parity Seq #{seq:02d} Built ({len(par_pkt)} B) for Pair (#{seq_a:02d}, #{seq_b:02d})")
            seq += 1

            # Simulate RF Link Drop on Packet B
            drops += 1
            print(f"    [RF DROP] Link fade dropped Seq #{seq_b:02d} in transit!")
            recovered = recover_lost_packet(pkt_a, par_pkt)
            assert recovered == pkt_b
            healed += 1
            print(f"    [HEALED ] Seq #{seq_b:02d} recovered via (Surviving XOR Parity) | CRC-16 PASS | 0 ARQ!\n")
            pair.clear()

    print("===================================================================")
    print(" LIVE MISSION VERIFICATION SUMMARY")
    print("===================================================================")
    print(f" Total Uncompressed Telemetry : {total_raw} Bytes")
    print(f" Total AstroSync-KOP Stream   : {total_comp} Bytes ({total_raw/total_comp:.2f}x compression)")
    print(f" Simulated Orbital RF Drops   : {drops} packets")
    print(f" Real-Time XOR Packet Healing : {healed}/{drops} (100.0% delivery, 0 retransmissions)")
    print("===================================================================")

if __name__ == "__main__":
    run_live_orbital_mission(blocks=4, samples_per_block=8)