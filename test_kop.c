#include <stdio.h>
#include <string.h>
#include "astrosync_kop.h"

int main(void) {
    astro_sample_t orbit_arc[64];
    astro_sample_t capture_burn[64];
    for (size_t i = 0; i < 64; ++i) {
        orbit_arc[i].t_ms = (uint32_t)(i * 1000u);
        orbit_arc[i].alt_cm = 40820000 + (int32_t)(i * 12) + (int32_t)((i * i * 3) / 2);
        orbit_arc[i].temp_c_x100 = 2150;
        orbit_arc[i].batt_mv = 3920u;

        capture_burn[i].t_ms = (uint32_t)((64u + i) * 1000u);
        capture_burn[i].alt_cm = (i < 30u)
            ? (40813088 - (int32_t)(i * 20))
            : (40812488 - (int32_t)((i - 30u) * (i - 30u) * 22));
        capture_burn[i].temp_c_x100 = (i == 35u) ? 2750 : 2160;
        capture_burn[i].batt_mv = (i >= 30u && i <= 36u) ? 3610u : 3910u;
    }

    astro_kop_cfg_t cfg = {
        .alt_err_cm = 15,
        .temp_step_x100 = 156,
        .batt_step_mv = 100,
        .max_stride = 16,
        .pre_trigger_cnt = 4
    };

    uint8_t pkt1[1024], pkt2[1024], parity_pkt[1096];
    size_t len1 = 0, len2 = 0, len_parity = 0;
    if (astro_encode_kop(0x101u, 1u, orbit_arc, 64u, &cfg, pkt1, sizeof(pkt1), &len1) != ASTRO_OK) return 1;
    if (astro_encode_kop(0x101u, 2u, capture_burn, 64u, &cfg, pkt2, sizeof(pkt2), &len2) != ASTRO_OK) return 2;
    if (astro_build_xor_parity(0x101u, 3u, 1u, pkt1, len1, 2u, pkt2, len2, parity_pkt, sizeof(parity_pkt), &len_parity) != ASTRO_OK) return 3;

    uint8_t backup2[1024], recovered2[1024];
    memcpy(backup2, pkt2, len2);
    memset(pkt2, 0xFF, len2);
    size_t rec_len2 = 0;
    if (astro_recover_lost_packet(pkt1, len1, parity_pkt, len_parity, recovered2, sizeof(recovered2), &rec_len2) != ASTRO_OK) return 4;
    if (rec_len2 != len2 || memcmp(recovered2, backup2, len2) != 0) return 5;

    uint8_t wrong_pkt[1024];
    memcpy(wrong_pkt, pkt1, len1);
    wrong_pkt[4] = 99u;
    size_t bad_len = 0;
    if (astro_recover_lost_packet(wrong_pkt, len1, parity_pkt, len_parity, recovered2, sizeof(recovered2), &bad_len) != ASTRO_ERR_SEQ) return 6;

    astro_block_hdr_t hdr1, hdr2;
    astro_sample_t kf1[64], kf2[64];
    size_t c1 = 0, c2 = 0;
    if (astro_decode_kop(pkt1, len1, &hdr1, kf1, 64u, &c1) != ASTRO_OK) return 7;
    if (astro_decode_kop(recovered2, rec_len2, &hdr2, kf2, 64u, &c2) != ASTRO_OK) return 8;

    printf("OK | pkt1=%zu B (%zu/64) | pkt2_rec=%zu B (%zu/64) | flags=0x%02X\n", len1, c1, rec_len2, c2, hdr2.priority_flags);
    return 0;
}