#ifndef ASTROSYNC_KOP_H
#define ASTROSYNC_KOP_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ASTRO_SYNC_WORD    0xA55Au
#define ASTRO_MAX_SAMPLES  128u
#define ASTRO_HDR_SIZE     28u
#define ASTRO_PARITY_META  8u
#define ASTRO_SAMPLE_BYTES 8u
#define ASTRO_CRC_BYTES    2u

#define ASTRO_PRIO_NOMINAL  0x00u
#define ASTRO_PRIO_THERMAL  0x01u
#define ASTRO_PRIO_POWER    0x02u
#define ASTRO_PRIO_MANEUVER 0x04u
#define ASTRO_PRIO_PARITY   0x40u
#define ASTRO_PRIO_BLACKBOX 0x80u

typedef enum {
    ASTRO_OK         =  0,
    ASTRO_ERR_NULL   = -1,
    ASTRO_ERR_SIZE   = -2,
    ASTRO_ERR_RANGE  = -3,
    ASTRO_ERR_SYNC   = -4,
    ASTRO_ERR_CRC    = -5,
    ASTRO_ERR_SEQ    = -6
} astro_status_t;

typedef struct {
    uint32_t t_ms;
    int32_t  alt_cm;
    int16_t  temp_c_x100;
    uint16_t batt_mv;
} astro_sample_t;

typedef struct {
    int32_t  alt_err_cm;
    int16_t  temp_step_x100;
    uint16_t batt_step_mv;
    uint16_t max_stride;
    uint8_t  pre_trigger_cnt;
} astro_kop_cfg_t;

typedef struct {
    uint16_t sync;
    uint16_t apid;
    uint32_t seq;
    uint32_t t0_ms;
    int32_t  alt0_cm;
    int32_t  vel0_cm_s;
    uint16_t sample_count;
    uint16_t keep_count;
    uint16_t max_stride;
    uint8_t  priority_flags;
    uint8_t  reserved;
    uint16_t crc16;
} astro_block_hdr_t;

uint16_t astro_crc16_ccitt(const uint8_t *data, size_t len);

astro_status_t astro_encode_kop(
    uint16_t apid, uint32_t seq,
    const astro_sample_t *samples, size_t sample_count,
    const astro_kop_cfg_t *cfg,
    uint8_t *out_buf, size_t out_cap, size_t *out_len
);

astro_status_t astro_build_xor_parity(
    uint16_t apid, uint32_t parity_seq,
    uint32_t seq_a, const uint8_t *pkt_a, size_t len_a,
    uint32_t seq_b, const uint8_t *pkt_b, size_t len_b,
    uint8_t *out_parity, size_t out_cap, size_t *out_len
);

astro_status_t astro_recover_lost_packet(
    const uint8_t *surviving_pkt, size_t surviving_len,
    const uint8_t *parity_pkt, size_t parity_len,
    uint8_t *recovered_out, size_t out_cap, size_t *recovered_len
);

astro_status_t astro_decode_kop(
    const uint8_t *in_buf, size_t in_len,
    astro_block_hdr_t *hdr_out, astro_sample_t *keyframes_out,
    size_t keyframes_cap, size_t *keyframes_count
);

#ifdef __cplusplus
}
#endif

#endif /* ASTROSYNC_KOP_H */