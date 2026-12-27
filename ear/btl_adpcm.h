// IMA ADPCM: 16-bit sound in 4 bits a sample (8 KB for each second at 16 kHz). The BTL Ear packs a recording with it
// before sending it to the BTL Print Bridge, which unpacks it for the PC. The same file is in both projects
// (btl-ear: ear/btl_adpcm.h, esp32-label-printer-bridge: btl-printer/btl_adpcm.h): keep them identical.
#pragma once
#include <stdint.h>
typedef struct { int pred, idx; } btl_adpcm_t;   // start with zeros
static const int16_t BTL_ADPCM_STEP[89] = {7,8,9,10,11,12,13,14,16,17,19,21,23,25,28,31,34,37,41,45,50,55,60,66,73,80,88,97,107,118,130,143,
  157,173,190,209,230,253,279,307,337,371,408,449,494,544,598,658,724,796,876,963,1060,1166,1282,1411,1552,1707,1878,2066,2272,2499,2749,
  3024,3327,3660,4026,4428,4871,5358,5894,6484,7132,7845,8630,9493,10442,11487,12635,13899,15289,16818,18500,20350,22385,24623,27086,29794,32767};
static const int8_t BTL_ADPCM_IDX[8] = {-1, -1, -1, -1, 2, 4, 6, 8};
static inline int16_t btl_adpcm_dec1(btl_adpcm_t *s, int code)
{
    const int step = BTL_ADPCM_STEP[s->idx];
    int d = step >> 3;
    if (code & 1) d += step >> 2;
    if (code & 2) d += step >> 1;
    if (code & 4) d += step;
    s->pred += (code & 8) ? -d : d;
    if (s->pred > 32767) s->pred = 32767;
    if (s->pred < -32768) s->pred = -32768;
    s->idx += BTL_ADPCM_IDX[code & 7];
    if (s->idx < 0) s->idx = 0;
    if (s->idx > 88) s->idx = 88;
    return (int16_t)s->pred;
}
static inline int btl_adpcm_enc1(btl_adpcm_t *s, int16_t x)
{
    int step = BTL_ADPCM_STEP[s->idx], d = x - s->pred, code = 0;
    if (d < 0) { code = 8; d = -d; }
    if (d >= step) { code |= 4; d -= step; }
    step >>= 1;
    if (d >= step) { code |= 2; d -= step; }
    step >>= 1;
    if (d >= step) code |= 1;
    btl_adpcm_dec1(s, code);
    return code;
}
// n samples into (n + 1) / 2 bytes, the first of each pair in the low half
static inline void btl_adpcm_encode(btl_adpcm_t *s, const int16_t *pcm, int n, uint8_t *out)
{
    for (int i = 0; i < n; i += 2) {
        int a = btl_adpcm_enc1(s, pcm[i]), b = i + 1 < n ? btl_adpcm_enc1(s, pcm[i + 1]) : 0;
        *out++ = (uint8_t)(a | b << 4);
    }
}
static inline void btl_adpcm_decode(btl_adpcm_t *s, const uint8_t *in, int n, int16_t *pcm)
{
    for (int i = 0; i < n; i++) pcm[i] = btl_adpcm_dec1(s, i & 1 ? in[i / 2] >> 4 : in[i / 2] & 15);
}
