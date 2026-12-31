import struct

SYNC_WORD = 0xA55A
HDR_FMT = "<HHIIiiHHHBB"
HDR_SIZE = struct.calcsize(HDR_FMT)
PARITY_META = 8
SAMPLE_FMT = "<HhHh"
SAMPLE_SIZE = struct.calcsize(SAMPLE_FMT)

def trunc_div(a: int, b: int) -> int:
    return int(a / b)

def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if (crc & 0x8000) else (crc << 1)
            crc &= 0xFFFF
    return crc

def recover_packet_py(surviving: bytes, parity: bytes) -> bytes:
    assert len(surviving) >= HDR_SIZE + 2
    assert len(parity) >= HDR_SIZE + PARITY_META + 2
    sync, apid, seq, len_a, len_b, _, max_payload, _, _, flags, _ = struct.unpack(HDR_FMT, parity[:HDR_SIZE])
    assert sync == SYNC_WORD and (flags & 0x40)
    assert crc16_ccitt(parity[:-2]) == struct.unpack("<H", parity[-2:])[0]
    assert len(parity) == HDR_SIZE + PARITY_META + max_payload + 2
    seq_a, seq_b = struct.unpack("<II", parity[HDR_SIZE:HDR_SIZE + PARITY_META])
    surviving_seq = struct.unpack("<I", surviving[4:8])[0]
    if surviving_seq == seq_a:
        assert len(surviving) == len_a
        target_len = len_b
    elif surviving_seq == seq_b:
        assert len(surviving) == len_b
        target_len = len_a
    else:
        raise ValueError(f"Surviving seq {surviving_seq} not in parity pair ({seq_a}, {seq_b})")
    payload = parity[HDR_SIZE + PARITY_META:HDR_SIZE + PARITY_META + max_payload]
    rec = bytes((surviving[k] if k < len(surviving) else 0) ^ payload[k] for k in range(target_len))
    assert crc16_ccitt(rec[:-2]) == struct.unpack("<H", rec[-2:])[0]
    return rec

def decode_kop_py(buf: bytes):
    sync, apid, seq, t0_ms, alt0_cm, vel0_cm_s, sample_count, keep_count, max_stride, flags, _ = (
        struct.unpack(HDR_FMT, buf[:HDR_SIZE])
    )
    assert sync == SYNC_WORD
    assert crc16_ccitt(buf[:-2]) == struct.unpack("<H", buf[-2:])[0]
    cur_alt = alt0_cm
    kfs = []
    pos = HDR_SIZE
    for _ in range(keep_count):
        dt, delta, temp, batt = struct.unpack(SAMPLE_FMT, buf[pos:pos + SAMPLE_SIZE])
        cur_alt += delta
        kfs.append((t0_ms + dt, cur_alt, temp, batt))
        pos += SAMPLE_SIZE
    return seq, vel0_cm_s, sample_count, flags, kfs

if __name__ == "__main__":
    print("AstroSync-KOP v15 Ground Verifier Ready")