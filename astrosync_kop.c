#include "astrosync_kop.h"

uint16_t astro_crc16_ccitt(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFFu;
    if (!data) return crc;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (int b = 0; b < 8; ++b) {
            if (crc & 0x8000u) {
                crc = (uint16_t)((crc << 1) ^ 0x1021u);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

static void write_u16_le(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static void write_u32_le(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static uint16_t read_u16_le(const uint8_t *p) {
    return (uint16_t)p[0] | (uint16_t)((uint16_t)p[1] << 8);
}

static uint32_t read_u32_le(const uint8_t *p) {
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

static int32_t abs_i32(int32_t v) { return (v < 0) ? -v : v; }

static int kinematic_segment_within_error(
    const astro_sample_t *samples, size_t a, size_t b,
    int32_t vel_a_cm_s, int32_t alt_err_cm
) {
    if (b <= a + 1u) return 1;
    int64_t T = (int64_t)samples[b].t_ms - (int64_t)samples[a].t_ms;
    if (T <= 0) return 1;

    int64_t d_alt = (int64_t)samples[b].alt_cm - (int64_t)samples[a].alt_cm;
    int64_t v0_disp = ((int64_t)vel_a_cm_s * T) / 1000;
    int64_t quad_term = d_alt - v0_disp;

    for (size_t k = a + 1u; k < b; ++k) {
        int64_t dt = (int64_t)samples[k].t_ms - (int64_t)samples[a].t_ms;
        int64_t lin_part = ((int64_t)vel_a_cm_s * dt) / 1000;
        int64_t quad_part = (quad_term * dt * dt) / (T * T);
        int32_t pred_alt = samples[a].alt_cm + (int32_t)(lin_part + quad_part);
        if (abs_i32(samples[k].alt_cm - pred_alt) > alt_err_cm) {
            return 0;
        }
    }
    return 1;
}

static int32_t estimate_velocity_cm_s(const astro_sample_t *samples, size_t idx, size_t count) {
    if (count < 2u) return 0;
    if (idx == 0u) {
        int64_t dt = (int64_t)samples[1].t_ms - (int64_t)samples[0].t_ms;
        if (dt <= 0) return 0;
        return (int32_t)((((int64_t)samples[1].alt_cm - (int64_t)samples[0].alt_cm) * 1000) / dt);
    }
    int64_t dt = (int64_t)samples[idx].t_ms - (int64_t)samples[idx - 1u].t_ms;
    if (dt <= 0) return 0;
    return (int32_t)((((int64_t)samples[idx].alt_cm - (int64_t)samples[idx - 1u].alt_cm) * 1000) / dt);
}

static uint8_t evaluate_anomalies(
    const astro_sample_t *anchor, const astro_sample_t *curr, const astro_kop_cfg_t *cfg
) {
    uint8_t flags = ASTRO_PRIO_NOMINAL;
    if (abs_i32((int32_t)curr->temp_c_x100 - (int32_t)anchor->temp_c_x100) >= (int32_t)cfg->temp_step_x100) {
        flags |= ASTRO_PRIO_THERMAL;
    }
    if (abs_i32((int32_t)curr->batt_mv - (int32_t)anchor->batt_mv) >= (int32_t)cfg->batt_step_mv) {
        flags |= ASTRO_PRIO_POWER;
    }
    return flags;
}

static void emit_keyframe(
    uint8_t *out_buf, size_t *pos, uint32_t t0, int32_t *prev_alt, const astro_sample_t *s
) {
    uint16_t dt = (uint16_t)((s->t_ms - t0) & 0xFFFFu);
    int32_t delta = s->alt_cm - *prev_alt;
    if (delta > 32767) delta = 32767;
    if (delta < -32768) delta = -32768;

    write_u16_le(&out_buf[*pos + 0], dt);
    write_u16_le(&out_buf[*pos + 2], (uint16_t)(int16_t)delta);
    write_u16_le(&out_buf[*pos + 4], (uint16_t)s->temp_c_x100);
    write_u16_le(&out_buf[*pos + 6], s->batt_mv);
    *pos += ASTRO_SAMPLE_BYTES;
    *prev_alt += delta;
}

astro_status_t astro_encode_kop(
    uint16_t apid, uint32_t seq,
    const astro_sample_t *samples, size_t sample_count,
    const astro_kop_cfg_t *cfg,
    uint8_t *out_buf, size_t out_cap, size_t *out_len
) {
    if (!samples || !cfg || !out_buf || !out_len) return ASTRO_ERR_NULL;
    if (sample_count == 0u || sample_count > ASTRO_MAX_SAMPLES) return ASTRO_ERR_RANGE;
    if (cfg->max_stride == 0u || cfg->alt_err_cm < 0 || cfg->pre_trigger_cnt > 16u) return ASTRO_ERR_RANGE;
    if (out_cap < ASTRO_HDR_SIZE + ASTRO_SAMPLE_BYTES + ASTRO_CRC_BYTES) return ASTRO_ERR_SIZE;

    size_t ring_buf[16];
    size_t ring_head = 0u, ring_fill = 0u;
    uint8_t block_flags = ASTRO_PRIO_NOMINAL;
    uint32_t t0 = samples[0].t_ms;
    int32_t alt0 = samples[0].alt_cm;
    int32_t vel0 = estimate_velocity_cm_s(samples, 0u, sample_count);
    int32_t prev_alt = alt0;
    size_t pos = ASTRO_HDR_SIZE;
    size_t keep = 0u;

    emit_keyframe(out_buf, &pos, t0, &prev_alt, &samples[0]);
    keep++;

    size_t last_emitted_idx = 0u;
    size_t anchor_idx = 0u;
    int32_t anchor_vel = vel0;
    size_t i = 1u;

    while (i < sample_count) {
        int is_last = (i == sample_count - 1u);
        int hit_max_stride = ((i - anchor_idx) >= (size_t)cfg->max_stride);
        uint8_t anom_flags = evaluate_anomalies(&samples[anchor_idx], &samples[i], cfg);
        int hit_alt_bound = !kinematic_segment_within_error(samples, anchor_idx, i, anchor_vel, cfg->alt_err_cm);

        if (hit_alt_bound && i > anchor_idx + 1u) {
            size_t emit_idx = i - 1u;
            block_flags |= ASTRO_PRIO_MANEUVER;
            if (cfg->pre_trigger_cnt > 0u && ring_fill > 0u) {
                size_t start = (ring_fill == cfg->pre_trigger_cnt) ? ring_head : 0u;
                for (size_t r = 0u; r < ring_fill; ++r) {
                    size_t r_idx = ring_buf[(start + r) % cfg->pre_trigger_cnt];
                    if (r_idx > last_emitted_idx && r_idx < emit_idx) {
                        if (pos + ASTRO_SAMPLE_BYTES + ASTRO_CRC_BYTES > out_cap) return ASTRO_ERR_SIZE;
                        emit_keyframe(out_buf, &pos, t0, &prev_alt, &samples[r_idx]);
                        keep++;
                        last_emitted_idx = r_idx;
                        block_flags |= ASTRO_PRIO_BLACKBOX;
                    }
                }
                ring_fill = 0u;
                ring_head = 0u;
            }
            if (emit_idx > last_emitted_idx) {
                if (pos + ASTRO_SAMPLE_BYTES + ASTRO_CRC_BYTES > out_cap) return ASTRO_ERR_SIZE;
                emit_keyframe(out_buf, &pos, t0, &prev_alt, &samples[emit_idx]);
                keep++;
                last_emitted_idx = emit_idx;
            }
            anchor_idx = emit_idx;
            anchor_vel = estimate_velocity_cm_s(samples, anchor_idx, sample_count);
            continue;
        }

        if (anom_flags != ASTRO_PRIO_NOMINAL || hit_alt_bound) {
            block_flags |= anom_flags;
            if (hit_alt_bound) block_flags |= ASTRO_PRIO_MANEUVER;
            if (cfg->pre_trigger_cnt > 0u && ring_fill > 0u) {
                size_t start = (ring_fill == cfg->pre_trigger_cnt) ? ring_head : 0u;
                for (size_t r = 0u; r < ring_fill; ++r) {
                    size_t r_idx = ring_buf[(start + r) % cfg->pre_trigger_cnt];
                    if (r_idx > last_emitted_idx && r_idx < i) {
                        if (pos + ASTRO_SAMPLE_BYTES + ASTRO_CRC_BYTES > out_cap) return ASTRO_ERR_SIZE;
                        emit_keyframe(out_buf, &pos, t0, &prev_alt, &samples[r_idx]);
                        keep++;
                        last_emitted_idx = r_idx;
                        block_flags |= ASTRO_PRIO_BLACKBOX;
                    }
                }
                ring_fill = 0u;
                ring_head = 0u;
            }
        }

        if (is_last || hit_max_stride || anom_flags != ASTRO_PRIO_NOMINAL || hit_alt_bound) {
            if (i > last_emitted_idx) {
                if (pos + ASTRO_SAMPLE_BYTES + ASTRO_CRC_BYTES > out_cap) return ASTRO_ERR_SIZE;
                emit_keyframe(out_buf, &pos, t0, &prev_alt, &samples[i]);
                keep++;
                last_emitted_idx = i;
            }
            anchor_idx = i;
            anchor_vel = estimate_velocity_cm_s(samples, anchor_idx, sample_count);
            ring_fill = 0u;
            ring_head = 0u;
        } else if (cfg->pre_trigger_cnt > 0u) {
            ring_buf[ring_head] = i;
            ring_head = (ring_head + 1u) % cfg->pre_trigger_cnt;
            if (ring_fill < cfg->pre_trigger_cnt) ring_fill++;
        }
        i++;
    }

    size_t total_size = pos + ASTRO_CRC_BYTES;
    write_u16_le(&out_buf[0], ASTRO_SYNC_WORD);
    write_u16_le(&out_buf[2], apid);
    write_u32_le(&out_buf[4], seq);
    write_u32_le(&out_buf[8], t0);
    write_u32_le(&out_buf[12], (uint32_t)alt0);
    write_u32_le(&out_buf[16], (uint32_t)vel0);
    write_u16_le(&out_buf[20], (uint16_t)sample_count);
    write_u16_le(&out_buf[22], (uint16_t)keep);
    write_u16_le(&out_buf[24], cfg->max_stride);
    out_buf[26] = block_flags;
    out_buf[27] = 0u;

    uint16_t crc = astro_crc16_ccitt(out_buf, pos);
    write_u16_le(&out_buf[pos], crc);
    *out_len = total_size;
    return ASTRO_OK;
}

astro_status_t astro_build_xor_parity(
    uint16_t apid, uint32_t parity_seq,
    uint32_t seq_a, const uint8_t *pkt_a, size_t len_a,
    uint32_t seq_b, const uint8_t *pkt_b, size_t len_b,
    uint8_t *out_parity, size_t out_cap, size_t *out_len
) {
    if (!pkt_a || !pkt_b || !out_parity || !out_len) return ASTRO_ERR_NULL;
    if (len_a == 0u || len_b == 0u) return ASTRO_ERR_RANGE;

    size_t max_payload = (len_a > len_b) ? len_a : len_b;
    size_t total_size = ASTRO_HDR_SIZE + ASTRO_PARITY_META + max_payload + ASTRO_CRC_BYTES;
    if (out_cap < total_size) return ASTRO_ERR_SIZE;

    write_u16_le(&out_parity[0], ASTRO_SYNC_WORD);
    write_u16_le(&out_parity[2], apid);
    write_u32_le(&out_parity[4], parity_seq);
    write_u32_le(&out_parity[8], (uint32_t)len_a);
    write_u32_le(&out_parity[12], (uint32_t)len_b);
    write_u32_le(&out_parity[16], 0u);
    write_u16_le(&out_parity[20], (uint16_t)max_payload);
    write_u16_le(&out_parity[22], 0u);
    write_u16_le(&out_parity[24], 0u);
    out_parity[26] = ASTRO_PRIO_PARITY;
    out_parity[27] = 0u;

    write_u32_le(&out_parity[ASTRO_HDR_SIZE + 0], seq_a);
    write_u32_le(&out_parity[ASTRO_HDR_SIZE + 4], seq_b);

    size_t payload_off = ASTRO_HDR_SIZE + ASTRO_PARITY_META;
    for (size_t k = 0; k < max_payload; ++k) {
        uint8_t ba = (k < len_a) ? pkt_a[k] : 0u;
        uint8_t bb = (k < len_b) ? pkt_b[k] : 0u;
        out_parity[payload_off + k] = (uint8_t)(ba ^ bb);
    }

    uint16_t crc = astro_crc16_ccitt(out_parity, total_size - ASTRO_CRC_BYTES);
    write_u16_le(&out_parity[total_size - ASTRO_CRC_BYTES], crc);
    *out_len = total_size;
    return ASTRO_OK;
}

astro_status_t astro_recover_lost_packet(
    const uint8_t *surviving_pkt, size_t surviving_len,
    const uint8_t *parity_pkt, size_t parity_len,
    uint8_t *recovered_out, size_t out_cap, size_t *recovered_len
) {
    if (!surviving_pkt || !parity_pkt || !recovered_out || !recovered_len) return ASTRO_ERR_NULL;
    if (surviving_len < ASTRO_HDR_SIZE + ASTRO_CRC_BYTES) return ASTRO_ERR_SIZE;
    if (parity_len < ASTRO_HDR_SIZE + ASTRO_PARITY_META + ASTRO_CRC_BYTES) return ASTRO_ERR_SIZE;
    if (read_u16_le(&parity_pkt[0]) != ASTRO_SYNC_WORD) return ASTRO_ERR_SYNC;
    if ((parity_pkt[26] & ASTRO_PRIO_PARITY) == 0u) return ASTRO_ERR_RANGE;

    uint16_t calc_crc = astro_crc16_ccitt(parity_pkt, parity_len - ASTRO_CRC_BYTES);
    uint16_t pkt_crc = read_u16_le(&parity_pkt[parity_len - ASTRO_CRC_BYTES]);
    if (calc_crc != pkt_crc) return ASTRO_ERR_CRC;

    size_t len_a = (size_t)read_u32_le(&parity_pkt[8]);
    size_t len_b = (size_t)read_u32_le(&parity_pkt[12]);
    size_t max_payload = (size_t)read_u16_le(&parity_pkt[20]);
    if (parity_len != ASTRO_HDR_SIZE + ASTRO_PARITY_META + max_payload + ASTRO_CRC_BYTES) {
        return ASTRO_ERR_SIZE;
    }

    uint32_t seq_a = read_u32_le(&parity_pkt[ASTRO_HDR_SIZE + 0]);
    uint32_t seq_b = read_u32_le(&parity_pkt[ASTRO_HDR_SIZE + 4]);
    uint32_t surviving_seq = read_u32_le(&surviving_pkt[4]);

    size_t target_len = 0u;
    if (surviving_seq == seq_a) {
        if (surviving_len != len_a) return ASTRO_ERR_SIZE;
        target_len = len_b;
    } else if (surviving_seq == seq_b) {
        if (surviving_len != len_b) return ASTRO_ERR_SIZE;
        target_len = len_a;
    } else {
        return ASTRO_ERR_SEQ;
    }

    if (out_cap < target_len) return ASTRO_ERR_SIZE;

    size_t payload_off = ASTRO_HDR_SIZE + ASTRO_PARITY_META;
    for (size_t k = 0; k < target_len; ++k) {
        uint8_t bs = (k < surviving_len) ? surviving_pkt[k] : 0u;
        uint8_t bp = parity_pkt[payload_off + k];
        recovered_out[k] = (uint8_t)(bs ^ bp);
    }

    if (target_len < ASTRO_HDR_SIZE + ASTRO_CRC_BYTES) return ASTRO_ERR_SIZE;
    uint16_t rec_calc_crc = astro_crc16_ccitt(recovered_out, target_len - ASTRO_CRC_BYTES);
    uint16_t rec_pkt_crc = read_u16_le(&recovered_out[target_len - ASTRO_CRC_BYTES]);
    if (rec_calc_crc != rec_pkt_crc) return ASTRO_ERR_CRC;

    *recovered_len = target_len;
    return ASTRO_OK;
}

astro_status_t astro_decode_kop(
    const uint8_t *in_buf, size_t in_len,
    astro_block_hdr_t *hdr_out, astro_sample_t *keyframes_out,
    size_t keyframes_cap, size_t *keyframes_count
) {
    if (!in_buf || !hdr_out || !keyframes_out || !keyframes_count) return ASTRO_ERR_NULL;
    if (in_len < ASTRO_HDR_SIZE + ASTRO_CRC_BYTES) return ASTRO_ERR_SIZE;

    uint16_t sync = read_u16_le(&in_buf[0]);
    if (sync != ASTRO_SYNC_WORD) return ASTRO_ERR_SYNC;

    uint16_t calc_crc = astro_crc16_ccitt(in_buf, in_len - ASTRO_CRC_BYTES);
    uint16_t pkt_crc = read_u16_le(&in_buf[in_len - ASTRO_CRC_BYTES]);
    if (calc_crc != pkt_crc) return ASTRO_ERR_CRC;

    hdr_out->sync = sync;
    hdr_out->apid = read_u16_le(&in_buf[2]);
    hdr_out->seq = read_u32_le(&in_buf[4]);
    hdr_out->t0_ms = read_u32_le(&in_buf[8]);
    hdr_out->alt0_cm = (int32_t)read_u32_le(&in_buf[12]);
    hdr_out->vel0_cm_s = (int32_t)read_u32_le(&in_buf[16]);
    hdr_out->sample_count = read_u16_le(&in_buf[20]);
    hdr_out->keep_count = read_u16_le(&in_buf[22]);
    hdr_out->max_stride = read_u16_le(&in_buf[24]);
    hdr_out->priority_flags = in_buf[26];
    hdr_out->reserved = in_buf[27];
    hdr_out->crc16 = pkt_crc;

    size_t expected_len = ASTRO_HDR_SIZE + ((size_t)hdr_out->keep_count * ASTRO_SAMPLE_BYTES) + ASTRO_CRC_BYTES;
    if (in_len != expected_len || keyframes_cap < hdr_out->keep_count) return ASTRO_ERR_SIZE;

    int32_t cur_alt = hdr_out->alt0_cm;
    size_t pos = ASTRO_HDR_SIZE;
    for (uint16_t k = 0; k < hdr_out->keep_count; ++k) {
        uint16_t dt = read_u16_le(&in_buf[pos + 0]);
        int16_t delta = (int16_t)read_u16_le(&in_buf[pos + 2]);
        int16_t temp_x100 = (int16_t)read_u16_le(&in_buf[pos + 4]);
        uint16_t batt_mv = read_u16_le(&in_buf[pos + 6]);

        cur_alt += (int32_t)delta;
        keyframes_out[k].t_ms = hdr_out->t0_ms + (uint32_t)dt;
        keyframes_out[k].alt_cm = cur_alt;
        keyframes_out[k].temp_c_x100 = temp_x100;
        keyframes_out[k].batt_mv = batt_mv;
        pos += ASTRO_SAMPLE_BYTES;
    }

    *keyframes_count = hdr_out->keep_count;
    return ASTRO_OK;
}