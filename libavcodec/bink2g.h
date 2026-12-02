/*
 * Bink video 2 decoder
 * Copyright (c) 2014 Konstantin Shishkov
 * Copyright (c) 2019 Paul B Mahol
 *
 * This file is part of Librempeg
 *
 * Librempeg is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 3 of the License, or
 * (at your option) any later version.
 *
 * Librempeg is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with Librempeg; if not, write to the Free Software Foundation, Inc.,
 * 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA.
 */

#ifndef AVCODEC_BINK2G_H
#define AVCODEC_BINK2G_H

#include <stdint.h>
#include "avcodec.h"
#include "get_bits.h"
#include "bink2.h"

static const uint8_t bink2g_scan[64] = {
     0,   8,   1,   2,  9,  16,  24,  17,
    10,   3,   4,  11, 18,  25,  32,  40,
    33,  26,  19,  12,  5,   6,  13,  20,
    27,  34,  41,  48, 56,  49,  42,  35,
    28,  21,  14,   7, 15,  22,  29,  36,
    43,  50,  57,  58, 51,  44,  37,  30,
    23,  31,  38,  45, 52,  59,  60,  53,
    46,  39,  47,  54, 61,  62,  55,  63,
};

static const uint16_t bink2g_ac_skip_codes[2][NUM_AC_SKIPS] = {
    {
        0x01, 0x00, 0x004, 0x02C, 0x06C, 0x0C, 0x4C,
        0xAC, 0xEC, 0x12C, 0x16C, 0x1AC, 0x02, 0x1C,
    },
    {
        0x01, 0x04, 0x00, 0x08, 0x02, 0x32, 0x0A,
        0x12, 0x3A, 0x7A, 0xFA, 0x72, 0x06, 0x1A,
    },
};

static const uint8_t bink2g_ac_skip_bits[2][NUM_AC_SKIPS] = {
    { 1, 3, 4, 9, 9, 7, 7, 9, 8, 9, 9, 9, 2, 5 },
    { 1, 3, 4, 4, 5, 7, 5, 6, 7, 8, 8, 7, 3, 6 },
};

static const uint8_t bink2g_mv_codes[] = {
    0x01, 0x06, 0x0C, 0x1C, 0x18, 0x38, 0x58, 0x78,
    0x68, 0x48, 0x28, 0x08, 0x14, 0x04, 0x02, 0x00,
};

static const uint8_t bink2g_mv_bits[] = {
    1, 3, 5, 5, 7, 7, 7, 7, 7, 7, 7, 7, 5, 5, 3, 4,
};

static const uint8_t bink2g_skips[] = {
    0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 64, 0, 0, 0,
};

static uint8_t bink2g_chroma_cbp_pat[16] = {
    0x00, 0x00, 0x00, 0x0F,
    0x00, 0x0F, 0x0F, 0x0F,
    0x00, 0x0F, 0x0F, 0x0F,
    0x0F, 0x0F, 0x0F, 0x0F,
};

static const int32_t bink2g_dc_pat[] = {
    1024, 1218, 1448, 1722, 2048,
    2435, 2896, 3444, 4096, 4871,
    5793, 6889, 8192, 9742, 11585, 13777, 16384,
    19484, 23170, 27555, 32768, 38968, 46341,
    55109, 65536, 77936, 92682, 110218, 131072,
    155872, 185364, 220436, 262144, 311744,
    370728, 440872, 524288,
};

static const uint16_t bink2g_luma_intra_qmat[4][64] = {
    {
     1024,   1432,   1506,   1181,
     1843,   2025,   5271,   8592,
     1313,   1669,   1630,   1672,
     2625,   3442,   8023,  12794,
     1076,   1755,   1808,   1950,
     3980,   4875,   8813,  11909,
     1350,   1868,   2127,   2016,
     4725,   4450,   7712,   9637,
     2458,   3103,   4303,   4303,
     6963,   6835,  11079,  13365,
     3375,   5704,   5052,   6049,
     9198,   7232,  10725,   9834,
     5486,   7521,   7797,   7091,
    11079,  10016,  13559,  12912,
     7279,   7649,   7020,   6097,
     9189,   9047,  12661,  13768,
    },
    {
     1218,   1703,   1791,   1405,
     2192,   2408,   6268,  10218,
     1561,   1985,   1938,   1988,
     3122,   4093,   9541,  15215,
     1279,   2087,   2150,   2319,
     4733,   5798,  10481,  14162,
     1606,   2222,   2530,   2398,
     5619,   5292,   9171,  11460,
     2923,   3690,   5117,   5118,
     8281,   8128,  13176,  15894,
     4014,   6783,   6008,   7194,
    10938,   8600,  12755,  11694,
     6524,   8944,   9272,   8433,
    13176,  11911,  16125,  15354,
     8657,   9096,   8348,   7250,
    10927,  10759,  15056,  16373,
    },
    {
     1448,   2025,   2130,   1671,
     2607,   2864,   7454,  12151,
     1856,   2360,   2305,   2364,
     3713,   4867,  11346,  18094,
     1521,   2482,   2557,   2758,
     5628,   6894,  12464,  16841,
     1909,   2642,   3008,   2852,
     6683,   6293,  10906,  13629,
     3476,   4388,   6085,   6086,
     9847,   9666,  15668,  18901,
     4773,   8066,   7145,   8555,
    13007,  10227,  15168,  13907,
     7758,  10637,  11026,  10028,
    15668,  14165,  19175,  18259,
    10294,  10817,   9927,   8622,
    12995,  12794,  17905,  19470,
    },
    {
     1722,   2408,   2533,   1987,
     3100,   3406,   8864,  14450,
     2208,   2807,   2741,   2811,
     4415,   5788,  13493,  21517,
     1809,   2951,   3041,   3280,
     6693,   8199,  14822,  20028,
     2271,   3142,   3578,   3391,
     7947,   7484,  12969,  16207,
     4133,   5218,   7236,   7238,
    11711,  11495,  18633,  22478,
     5677,   9592,   8497,  10174,
    15469,  12162,  18038,  16538,
     9226,  12649,  13112,  11926,
    18633,  16845,  22804,  21715,
    12242,  12864,  11806,  10254,
    15454,  15215,  21293,  23155,
    },
};

static const uint16_t bink2g_chroma_intra_qmat[4][64] = {
    {
     1024,   1193,   1434,   2203,
     5632,   4641,   5916,   6563,
     1193,   1622,   1811,   3606,
     6563,   5408,   6894,   7649,
     1434,   1811,   3515,   4875,
     5916,   4875,   6215,   6894,
     2203,   3606,   4875,   3824,
     4641,   3824,   4875,   5408,
     5632,   6563,   5916,   4641,
     5632,   4641,   5916,   6563,
     4641,   5408,   4875,   3824,
     4641,   3824,   4875,   5408,
     5916,   6894,   6215,   4875,
     5916,   4875,   6215,   6894,
     6563,   7649,   6894,   5408,
     6563,   5408,   6894,   7649,
    },
    {
     1218,   1419,   1706,   2620,
     6698,   5519,   7035,   7805,
     1419,   1929,   2153,   4288,
     7805,   6432,   8199,   9096,
     1706,   2153,   4180,   5798,
     7035,   5798,   7390,   8199,
     2620,   4288,   5798,   4548,
     5519,   4548,   5798,   6432,
     6698,   7805,   7035,   5519,
     6698,   5519,   7035,   7805,
     5519,   6432,   5798,   4548,
     5519,   4548,   5798,   6432,
     7035,   8199,   7390,   5798,
     7035,   5798,   7390,   8199,
     7805,   9096,   8199,   6432,
     7805,   6432,   8199,   9096,
    },
    {
     1448,   1688,   2028,   3116,
     7965,   6563,   8367,   9282,
     1688,   2294,   2561,   5099,
     9282,   7649,   9750,  10817,
     2028,   2561,   4971,   6894,
     8367,   6894,   8789,   9750,
     3116,   5099,   6894,   5408,
     6563,   5408,   6894,   7649,
     7965,   9282,   8367,   6563,
     7965,   6563,   8367,   9282,
     6563,   7649,   6894,   5408,
     6563,   5408,   6894,   7649,
     8367,   9750,   8789,   6894,
     8367,   6894,   8789,   9750,
     9282,  10817,   9750,   7649,
     9282,   7649,   9750,  10817,
    },
    {
     1722,   2007,   2412,   3706,
     9472,   7805,   9950,  11038,
     2007,   2729,   3045,   6064,
    11038,   9096,  11595,  12864,
     2412,   3045,   5912,   8199,
     9950,   8199,  10452,  11595,
     3706,   6064,   8199,   6432,
     7805,   6432,   8199,   9096,
     9472,  11038,   9950,   7805,
     9472,   7805,   9950,  11038,
     7805,   9096,   8199,   6432,
     7805,   6432,   8199,   9096,
     9950,  11595,  10452,   8199,
     9950,   8199,  10452,  11595,
    11038,  12864,  11595,   9096,
    11038,   9096,  11595,  12864,
    },
};

static const uint16_t bink2g_inter_qmat[4][64] = {
    {
     1024,   1193,   1076,    844,
     1052,    914,   1225,   1492,
     1193,   1391,   1254,    983,
     1227,   1065,   1463,   1816,
     1076,   1254,   1161,    936,
     1195,   1034,   1444,   1741,
      844,    983,    936,    811,
     1055,    927,   1305,   1584,
     1052,   1227,   1195,   1055,
     1451,   1336,   1912,   2354,
      914,   1065,   1034,    927,
     1336,   1313,   1945,   2486,
     1225,   1463,   1444,   1305,
     1912,   1945,   3044,   4039,
     1492,   1816,   1741,   1584,
     2354,   2486,   4039,   5679,
    },
    {
     1218,   1419,   1279,   1003,
     1252,   1087,   1457,   1774,
     1419,   1654,   1491,   1169,
     1459,   1267,   1739,   2159,
     1279,   1491,   1381,   1113,
     1421,   1230,   1717,   2070,
     1003,   1169,   1113,    965,
     1254,   1103,   1552,   1884,
     1252,   1459,   1421,   1254,
     1725,   1589,   2274,   2799,
     1087,   1267,   1230,   1103,
     1589,   1562,   2313,   2956,
     1457,   1739,   1717,   1552,
     2274,   2313,   3620,   4803,
     1774,   2159,   2070,   1884,
     2799,   2956,   4803,   6753,
    },
    {
     1448,   1688,   1521,   1193,
     1488,   1293,   1732,   2110,
     1688,   1967,   1773,   1391,
     1735,   1507,   2068,   2568,
     1521,   1773,   1642,   1323,
     1690,   1462,   2042,   2462,
     1193,   1391,   1323,   1147,
     1492,   1311,   1845,   2241,
     1488,   1735,   1690,   1492,
     2052,   1889,   2704,   3328,
     1293,   1507,   1462,   1311,
     1889,   1857,   2751,   3515,
     1732,   2068,   2042,   1845,
     2704,   2751,   4306,   5712,
     2110,   2568,   2462,   2241,
     3328,   3515,   5712,   8031,
    },
    {
     1722,   2007,   1809,   1419,
     1770,   1537,   2060,   2509,
     2007,   2339,   2108,   1654,
     2063,   1792,   2460,   3054,
     1809,   2108,   1953,   1574,
     2010,   1739,   2428,   2928,
     1419,   1654,   1574,   1364,
     1774,   1559,   2195,   2664,
     1770,   2063,   2010,   1774,
     2440,   2247,   3216,   3958,
     1537,   1792,   1739,   1559,
     2247,   2209,   3271,   4181,
     2060,   2460,   2428,   2195,
     3216,   3271,   5120,   6793,
     2509,   3054,   2928,   2664,
     3958,   4181,   6793,   9550,
    },
};

static inline void bink2g_idct_1d(int16_t *blk, int step, int shift)
{
#define idct_mul_a(val) ((val) + ((val) >> 2))
#define idct_mul_b(val) ((val) >> 1)
#define idct_mul_c(val) ((val) - ((val) >> 2) - ((val) >> 4))
#define idct_mul_d(val) ((val) + ((val) >> 2) - ((val) >> 4))
#define idct_mul_e(val) ((val) >> 2)
    int tmp00 =  blk[3*step] + blk[5*step];
    int tmp01 =  blk[3*step] - blk[5*step];
    int tmp02 =  idct_mul_a(blk[2*step]) + idct_mul_b(blk[6*step]);
    int tmp03 =  idct_mul_b(blk[2*step]) - idct_mul_a(blk[6*step]);
    int tmp0  = (blk[0*step] + blk[4*step]) + tmp02;
    int tmp1  = (blk[0*step] + blk[4*step]) - tmp02;
    int tmp2  =  blk[0*step] - blk[4*step];
    int tmp3  =  blk[1*step] + tmp00;
    int tmp4  =  blk[1*step] - tmp00;
    int tmp5  =  tmp01 + blk[7*step];
    int tmp6  =  tmp01 - blk[7*step];
    int tmp7  =  tmp4 + idct_mul_c(tmp6);
    int tmp8  =  idct_mul_c(tmp4) - tmp6;
    int tmp9  =  idct_mul_d(tmp3) + idct_mul_e(tmp5);
    int tmp10 =  idct_mul_e(tmp3) - idct_mul_d(tmp5);
    int tmp11 =  tmp2 + tmp03;
    int tmp12 =  tmp2 - tmp03;

    blk[0*step] = (tmp0  + tmp9)  >> shift;
    blk[1*step] = (tmp11 + tmp7)  >> shift;
    blk[2*step] = (tmp12 + tmp8)  >> shift;
    blk[3*step] = (tmp1  + tmp10) >> shift;
    blk[4*step] = (tmp1  - tmp10) >> shift;
    blk[5*step] = (tmp12 - tmp8)  >> shift;
    blk[6*step] = (tmp11 - tmp7)  >> shift;
    blk[7*step] = (tmp0  - tmp9)  >> shift;
}

static void bink2g_idct(int16_t *block)
{
    for (int i = 0; i < 8; i++)
        bink2g_idct_1d(block + i, 8, 0);
    for (int i = 0; i < 8; i++)
        bink2g_idct_1d(block + i * 8, 1, 6);
}

static void bink2g_idct_put(uint8_t *dst, int stride, int16_t *block)
{
    for (int i = 0; i < 8; i++) {
        for (int j = 0; j < 8; j++)
            dst[j] = av_clip_uint8(block[i * 8 + j]);
        dst += stride;
    }
}

static void bink2g_add_residual(uint8_t *dst, int stride, int16_t *block)
{
    for (int i = 0; i < 8; i++) {
        for (int j = 0; j < 8; j++)
            block[i * 8 + j] += dst[j];
        dst += stride;
    }
}

static void bink2g_clip_output(uint8_t *dst, int stride, int16_t *block)
{
    for (int i = 0; i < 8; i++) {
        for (int j = 0; j < 8; j++)
            dst[j] = av_clip_uint8(block[i * 8 + j]);
        dst += stride;
    }
}

static int bink2g_get_type(GetBitContext *gb, int *lru)
{
    int val;

    switch (get_unary(gb, 1, 3)) {
    case 0:
        val = lru[0];
        break;
    case 1:
        val = lru[1];
        FFSWAP(int, lru[0], lru[1]);
        break;
    case 2:
        val = lru[3];
        FFSWAP(int, lru[2], lru[3]);
        break;
    case 3:
        val = lru[2];
        FFSWAP(int, lru[1], lru[2]);
        break;
    }

    return val;
}

static int bink2g_decode_dq(GetBitContext *gb)
{
    int dq = get_unary(gb, 1, 4);

    if (dq == 3)
        dq += get_bits1(gb);
    else if (dq == 4)
        dq += get_bits(gb, 5) + 1;
    if (dq && get_bits1(gb))
        dq = -dq;

    return dq;
}

static unsigned bink2g_decode_cbp_luma(Bink2Context *c,
                                       GetBitContext *gb, unsigned prev_cbp)
{
    unsigned ones = 0, cbp, mask;

    for (int i = 0; i < 16; i++) {
        if (prev_cbp & (1U << i))
            ones += 1;
    }

    cbp = 0;
    mask = 0;
    if (ones > 7) {
        ones = 16 - ones;
        mask = 0xFFFF;
    }

    if (get_bits1(gb) == 0) {
        if (ones < 4) {
            for (int j = 0; j < 16; j += 4)
                if (!get_bits1(gb))
                    cbp |= get_bits(gb, 4) << j;
        } else {
            cbp = get_bits(gb, 16);
        }
    }

    cbp ^= mask;
    if (!(c->frame_flags & 0x40000) || cbp) {
        if (get_bits1(gb))
            cbp |= cbp << 16;
    }

    return cbp;
}

static unsigned bink2g_decode_cbp_chroma(GetBitContext *gb, unsigned prev_cbp)
{
    unsigned cbp;

    cbp = (prev_cbp & 0xF0000) | bink2g_chroma_cbp_pat[prev_cbp & 0xF];
    if (get_bits1(gb) == 0) {
        cbp = get_bits(gb, 4);
        if (get_bits1(gb))
            cbp |= cbp << 16;
    }

    return cbp;
}

#undef DC_MPRED
#undef DC_MPRED2
#define DC_MPRED(A, B, C) av_clip((C) + (B) - (A), FFMIN3(A, B, C), FFMAX3(A, B, C))
#define DC_MPRED2(A, B) av_clip(2 * (A) - (B), FFMIN(A, B), FFMAX(A, B))

static void bink2g_predict_dc(Bink2Context *c,
                              int is_luma, int mindc, int maxdc,
                              int flags, int tdc[16])
{
    int *LTdc = c->prev_idc[FFMAX(c->mb_pos - 1, 0)].dc[c->comp];
    int *Tdc = c->prev_idc[c->mb_pos].dc[c->comp];
    int *Ldc = c->current_idc[FFMAX(c->mb_pos - 1, 0)].dc[c->comp];
    int *dc = c->current_idc[c->mb_pos].dc[c->comp];

    if (is_luma && (flags & 0x20) && (flags & 0x80)) {
        dc[0]  = av_clip(tdc[0], mindc, maxdc);
        dc[1]  = av_clip(dc[0] + tdc[1], mindc, maxdc);
        dc[2]  = av_clip(DC_MPRED2(dc[0], dc[1]) + tdc[2], mindc, maxdc);
        dc[3]  = av_clip(DC_MPRED(dc[0], dc[2], dc[1]) + tdc[3], mindc, maxdc);
        dc[4]  = av_clip(DC_MPRED2(dc[1], dc[3]) + tdc[4], mindc, maxdc);
        dc[5]  = av_clip(dc[4] + tdc[5], mindc, maxdc);
        dc[6]  = av_clip(DC_MPRED(dc[1], dc[3], dc[4]) + tdc[6], mindc, maxdc);
        dc[7]  = av_clip(DC_MPRED(dc[4], dc[6], dc[5]) + tdc[7], mindc, maxdc);
        dc[8]  = av_clip(DC_MPRED2(dc[2], dc[3]) + tdc[8], mindc, maxdc);
        dc[9]  = av_clip(DC_MPRED(dc[2], dc[8], dc[3]) + tdc[9], mindc, maxdc);
        dc[10] = av_clip(DC_MPRED2(dc[8], dc[9]) + tdc[10], mindc, maxdc);
        dc[11] = av_clip(DC_MPRED(dc[8], dc[10], dc[9]) + tdc[11], mindc, maxdc);
        dc[12] = av_clip(DC_MPRED(dc[3], dc[9], dc[6]) + tdc[12], mindc, maxdc);
        dc[13] = av_clip(DC_MPRED(dc[6], dc[12], dc[7]) + tdc[13], mindc, maxdc);
        dc[14] = av_clip(DC_MPRED(dc[9], dc[11], dc[12]) + tdc[14], mindc, maxdc);
        dc[15] = av_clip(DC_MPRED(dc[12], dc[14], dc[13]) + tdc[15], mindc, maxdc);
    } else if (is_luma && (flags & 0x80)) {
        dc[0]  = av_clip(DC_MPRED2(Ldc[5], Ldc[7]) + tdc[0], mindc, maxdc);
        dc[1]  = av_clip(dc[0] + tdc[1], mindc, maxdc);
        dc[2]  = av_clip(DC_MPRED(Ldc[5], Ldc[7], dc[0]) + tdc[2], mindc, maxdc);
        dc[3]  = av_clip(DC_MPRED(dc[0], dc[2], dc[1]) + tdc[3], mindc, maxdc);
        dc[4]  = av_clip(DC_MPRED2(dc[1], dc[3]) + tdc[4], mindc, maxdc);
        dc[5]  = av_clip(dc[4] + tdc[5], mindc, maxdc);
        dc[6]  = av_clip(DC_MPRED(dc[1], dc[3], dc[4]) + tdc[6], mindc, maxdc);
        dc[7]  = av_clip(DC_MPRED(dc[4], dc[6], dc[5]) + tdc[7], mindc, maxdc);
        dc[8]  = av_clip(DC_MPRED(Ldc[7], Ldc[13], dc[2]) + tdc[8], mindc, maxdc);
        dc[9]  = av_clip(DC_MPRED(dc[2], dc[8], dc[3]) + tdc[9], mindc, maxdc);
        dc[10] = av_clip(DC_MPRED(Ldc[13], Ldc[15], dc[8]) + tdc[10], mindc, maxdc);
        dc[11] = av_clip(DC_MPRED(dc[8], dc[10], dc[9]) + tdc[11], mindc, maxdc);
        dc[12] = av_clip(DC_MPRED(dc[3], dc[9], dc[6]) + tdc[12], mindc, maxdc);
        dc[13] = av_clip(DC_MPRED(dc[6], dc[12], dc[7]) + tdc[13], mindc, maxdc);
        dc[14] = av_clip(DC_MPRED(dc[9], dc[11], dc[12]) + tdc[14], mindc, maxdc);
        dc[15] = av_clip(DC_MPRED(dc[12], dc[14], dc[13]) + tdc[15], mindc, maxdc);
    } else if (is_luma && (flags & 0x20)) {
        dc[0]  = av_clip(DC_MPRED2(Tdc[10], Tdc[11]) + tdc[0], mindc, maxdc);
        dc[1]  = av_clip(DC_MPRED(Tdc[10], dc[0], Tdc[11]) + tdc[1], mindc, maxdc);
        dc[2]  = av_clip(DC_MPRED2(dc[0], dc[1]) + tdc[2], mindc, maxdc);
        dc[3]  = av_clip(DC_MPRED(dc[0], dc[2], dc[1]) + tdc[3], mindc, maxdc);
        dc[4]  = av_clip(DC_MPRED(Tdc[11], dc[1], Tdc[14]) + tdc[4], mindc, maxdc);
        dc[5]  = av_clip(DC_MPRED(Tdc[14], dc[4], Tdc[15]) + tdc[5], mindc, maxdc);
        dc[6]  = av_clip(DC_MPRED(dc[1], dc[3], dc[4]) + tdc[6], mindc, maxdc);
        dc[7]  = av_clip(DC_MPRED(dc[4], dc[6], dc[5]) + tdc[7], mindc, maxdc);
        dc[8]  = av_clip(DC_MPRED2(dc[2], dc[3]) + tdc[8], mindc, maxdc);
        dc[9]  = av_clip(DC_MPRED(dc[2], dc[8], dc[3]) + tdc[9], mindc, maxdc);
        dc[10] = av_clip(DC_MPRED2(dc[8], dc[9]) + tdc[10], mindc, maxdc);
        dc[11] = av_clip(DC_MPRED(dc[8], dc[10], dc[9]) + tdc[11], mindc, maxdc);
        dc[12] = av_clip(DC_MPRED(dc[3], dc[9], dc[6]) + tdc[12], mindc, maxdc);
        dc[13] = av_clip(DC_MPRED(dc[6], dc[12], dc[7]) + tdc[13], mindc, maxdc);
        dc[14] = av_clip(DC_MPRED(dc[9], dc[11], dc[12]) + tdc[14], mindc, maxdc);
        dc[15] = av_clip(DC_MPRED(dc[12], dc[14], dc[13]) + tdc[15], mindc, maxdc);
    } else if (is_luma) {
        dc[0]  = av_clip(DC_MPRED(LTdc[15], Ldc[5], Tdc[10]) + tdc[0], mindc, maxdc);
        dc[1]  = av_clip(DC_MPRED(Tdc[10], dc[0], Tdc[11]) + tdc[1], mindc, maxdc);
        dc[2]  = av_clip(DC_MPRED(Ldc[5], Ldc[7], dc[0]) + tdc[2], mindc, maxdc);
        dc[3]  = av_clip(DC_MPRED(dc[0], dc[2], dc[1]) + tdc[3], mindc, maxdc);
        dc[4]  = av_clip(DC_MPRED(Tdc[11], dc[1], Tdc[14]) + tdc[4], mindc, maxdc);
        dc[5]  = av_clip(DC_MPRED(Tdc[14], dc[4], Tdc[15]) + tdc[5], mindc, maxdc);
        dc[6]  = av_clip(DC_MPRED(dc[1], dc[3], dc[4]) + tdc[6], mindc, maxdc);
        dc[7]  = av_clip(DC_MPRED(dc[4], dc[6], dc[5]) + tdc[7], mindc, maxdc);
        dc[8]  = av_clip(DC_MPRED(Ldc[7], Ldc[13], dc[2]) + tdc[8], mindc, maxdc);
        dc[9]  = av_clip(DC_MPRED(dc[2], dc[8], dc[3]) + tdc[9], mindc, maxdc);
        dc[10] = av_clip(DC_MPRED(Ldc[13], Ldc[15], dc[8]) + tdc[10], mindc, maxdc);
        dc[11] = av_clip(DC_MPRED(dc[8], dc[10], dc[9]) + tdc[11], mindc, maxdc);
        dc[12] = av_clip(DC_MPRED(dc[3], dc[9], dc[6]) + tdc[12], mindc, maxdc);
        dc[13] = av_clip(DC_MPRED(dc[6], dc[12], dc[7]) + tdc[13], mindc, maxdc);
        dc[14] = av_clip(DC_MPRED(dc[9], dc[11], dc[12]) + tdc[14], mindc, maxdc);
        dc[15] = av_clip(DC_MPRED(dc[12], dc[14], dc[13]) + tdc[15], mindc, maxdc);
    } else if (!is_luma && (flags & 0x20) && (flags & 0x80)) {
        dc[0] = av_clip(tdc[0], mindc, maxdc);
        dc[1] = av_clip(dc[0] + tdc[1], mindc, maxdc);
        dc[2] = av_clip(DC_MPRED2(dc[0], dc[1]) + tdc[2], mindc, maxdc);
        dc[3] = av_clip(DC_MPRED(dc[0], dc[2], dc[1]) + tdc[3], mindc, maxdc);
    } else if (!is_luma && (flags & 0x80)) {
        dc[0] = av_clip(DC_MPRED2(Ldc[1], Ldc[3]) + tdc[0], mindc, maxdc);
        dc[1] = av_clip(dc[0] + tdc[1], mindc, maxdc);
        dc[2] = av_clip(DC_MPRED(Ldc[1], Ldc[3], dc[0]) + tdc[2], mindc, maxdc);
        dc[3] = av_clip(DC_MPRED(dc[0], dc[2], dc[1]) + tdc[3], mindc, maxdc);
    } else if (!is_luma && (flags & 0x20)) {
        dc[0] = av_clip(DC_MPRED2(Tdc[2], Tdc[3]) + tdc[0], mindc, maxdc);
        dc[1] = av_clip(DC_MPRED(Tdc[2], dc[0], Tdc[3]) + tdc[1], mindc, maxdc);
        dc[2] = av_clip(DC_MPRED2(dc[0], dc[1]) + tdc[2], mindc, maxdc);
        dc[3] = av_clip(DC_MPRED(dc[0], dc[2], dc[1]) + tdc[3], mindc, maxdc);
    } else if (!is_luma) {
        dc[0] = av_clip(DC_MPRED(LTdc[3], Ldc[1], Tdc[2]) + tdc[0], mindc, maxdc);
        dc[1] = av_clip(DC_MPRED(Tdc[2], dc[0], Tdc[3]) + tdc[1], mindc, maxdc);
        dc[2] = av_clip(DC_MPRED(Ldc[1], Ldc[3], dc[0]) + tdc[2], mindc, maxdc);
        dc[3] = av_clip(DC_MPRED(dc[0], dc[2], dc[1]) + tdc[3], mindc, maxdc);
    }
}

static void bink2g_decode_dc(Bink2Context *c, GetBitContext *gb, int *dc,
                             int is_luma, int q, int mindc, int maxdc,
                             int flags)
{
    int tdc[16];

    q = FFMAX(q, 8);

    memset(tdc, 0, sizeof(tdc));

    if (get_bits1(gb)) {
        const int num_dc = is_luma ? 16 : 4;
        const int pat = bink2g_dc_pat[q];

        for (int i = 0; i < num_dc; i++) {
            int cnt = get_unary(gb, 0, 12);

            if (cnt > 3)
                cnt = (1 << (cnt - 3)) + get_bits(gb, cnt - 3) + 2;

            if (cnt) {
                cnt = (cnt * pat + 0x200) >> 10;
                if (get_bits1(gb))
                    cnt = -cnt;
            }

            tdc[i] = cnt;
        }
    }

    if ((flags & 0x20) && (flags & 0x80) && (mindc >= 0))
        tdc[0] += 1024;

    bink2g_predict_dc(c, is_luma, mindc, maxdc, flags, tdc);
}

static int bink2g_decode_ac(GetBitContext *gb, const uint8_t scan[64],
                            int16_t block[4][64], unsigned cbp,
                            int q, const uint16_t qmat[4][64],
                            uint16_t ac_class[4])
{
    const uint16_t *qqmat = qmat[q&3];
    const int factor = 1 << (q >> 2);
    int nb_ac, idx, next, val, skip;
    VLC *skip_vlc;

    memset(block, 0, 2 * 4 * 64);

    if ((cbp & 0xf) == 0) {
        if (ac_class) {
            for (int i = 0; i < 4; i++)
                ac_class[i] |= 0x6000;
        }

        return 0;
    }

    skip_vlc = &bink2g_ac_skip0_vlc;
    if (cbp & 0xffff0000)
        skip_vlc = &bink2g_ac_skip1_vlc;

    for (int i = 0; i < 4; i++, cbp >>= 1) {
        if (!(cbp & 1)) {
            if (ac_class)
                ac_class[i] |= 0x6000;

            continue;
        }

        next = 0;
        idx  = 1;
        nb_ac = 0;
        while (idx < 64) {
            next--;
            if (next < 1) {
                skip = get_vlc2(gb, skip_vlc->table, skip_vlc->bits, 1);
                if (skip < 0)
                    return AVERROR_INVALIDDATA;
                next = bink2_next_skips[skip];
                skip = bink2g_skips[skip];
                if (skip == 11)
                    skip = get_bits(gb, 6);
                idx += skip;
                if (idx >= 64)
                    break;
            }

            val = get_unary(gb, 0, 12) + 1;
            if (val > 3)
                val = get_bits(gb, val - 3) + (1 << (val - 3)) + 2;
            if (get_bits1(gb))
                val = -val;
            block[i][scan[idx]] = ((val * qqmat[scan[idx]] * factor) + 64) >> 7;
            nb_ac++;
            idx++;
        }

        if (ac_class)
            ac_class[i] |= ((nb_ac<8) + (nb_ac<4) + (nb_ac<1)) << 13;
    }

    return 0;
}

static void transpose_block(int16_t block[64])
{
    int16_t t[64];

    memcpy(t, block, sizeof(t));

    for (int y = 0; y < 8; y++) {
        for (int x = 0; x < 8; x++)
            block[y * 8 + x] = t[x * 8 + y];
    }
}

static void bink2g_set_block_info(Bink2Context *c, int bx, int by, int info)
{
    c->block_info[c->comp][by * c->block_info_stride[c->comp] + bx] = info;
}

static int bink2g_decode_intra_luma(Bink2Context *c,
                                    GetBitContext *gb, int16_t block[4][64],
                                    unsigned *prev_cbp, int q,
                                    BlockDSPContext *dsp, uint8_t *dst, int stride,
                                    int flags)
{
    int *dc = c->current_idc[c->mb_pos].dc[c->comp];
    unsigned cbp;
    int ret;

    *prev_cbp = cbp = bink2g_decode_cbp_luma(c, gb, *prev_cbp);

    bink2g_decode_dc(c, gb, dc, 1, q, 0, 2047, flags);

    for (int i = 0; i < 4; i++) {
        uint16_t ac_class[4] = { 0 };

        ret = bink2g_decode_ac(gb, bink2g_scan, block, cbp >> (4*i),
                               q, bink2g_luma_intra_qmat, ac_class);
        if (ret < 0)
            return ret;

        for (int j = 0; j < 4; j++) {
            const int pos = luma_repos[i * 4 + j];

            block[j][0] = dc[i * 4 + j] * 8 + 32;
            bink2g_idct(block[j]);
            transpose_block(block[j]);
            bink2g_idct_put(dst + (pos & 3) * 8 + (pos >> 2) * 8 * stride, stride, block[j]);
            bink2g_set_block_info(c, c->mb_pos * 4 + (pos & 3), c->mb_y * 4 + (pos >> 2),
                                  0x8000 | ac_class[j] | (dc[i * 4 + j] & 0x1FFF));
        }
    }

    return 0;
}

static int bink2g_decode_intra_chroma(Bink2Context *c,
                                      GetBitContext *gb, int16_t block[4][64],
                                      unsigned *prev_cbp, int q,
                                      BlockDSPContext *dsp, uint8_t *dst, int stride,
                                      int flags)
{
    int *dc = c->current_idc[c->mb_pos].dc[c->comp];
    uint16_t ac_class[4] = { 0 };
    unsigned cbp;
    int ret;

    *prev_cbp = cbp = bink2g_decode_cbp_chroma(gb, *prev_cbp);

    bink2g_decode_dc(c, gb, dc, 0, q, 0, 2047, flags);

    ret = bink2g_decode_ac(gb, bink2g_scan, block, cbp,
                           q, bink2g_chroma_intra_qmat, ac_class);
    if (ret < 0)
        return ret;

    for (int j = 0; j < 4; j++) {
        block[j][0] = dc[j] * 8 + 32;
        bink2g_idct(block[j]);
        transpose_block(block[j]);
        bink2g_idct_put(dst + (j & 1) * 8 +
                        (j >> 1) * 8 * stride, stride, block[j]);
        bink2g_set_block_info(c, c->mb_pos * 2 + (j & 1), c->mb_y * 2 + (j >> 1),
                              0x8000 | ac_class[j] | (dc[j] & 0x1FFF));
    }

    return 0;
}

/* Streams without frame_flags bit 18 (0x40000) also filter the residual of
 * inter macroblocks across the 8x8 block edges inside the macroblock, in
 * frames that use the loop filter, before it is added to the prediction.
 * Edge strengths come from the number of AC coefficients of each block as
 * for intra blocks. Two blocks without AC coefficients are filtered only if
 * their DCs differ by more than 32. The edge flag lists do not apply. */
static int bink2g_residual_filtered(const Bink2Context *c)
{
    return !(c->frame_flags & 0x40000) && (c->frame_flags & 0xC000) != 0xC000;
}

/* Filter one 8-sample block edge. pix is the first sample of block b, step
 * goes across the edge and next along it. sa and sb are the strengths of the
 * two blocks. The loop filter runs it on pixels, the residual filter on the
 * unclipped residual. */
#define BINK2G_FILTER_EDGE(name, type, clip)                                  \
static void name(type *pix, ptrdiff_t step, ptrdiff_t next, int sa, int sb)   \
{                                                                             \
    for (int k = 0; k < 8; k++, pix += next) {                                \
        const int p1 = pix[-2 * step], p0 = pix[-step];                       \
        const int q0 = pix[0], q1 = pix[step];                                \
        const int d = q0 - p0;                                                \
        const int a = (d + 2) >> 2, b = (d + 4) >> 3;                         \
                                                                              \
        if (sa >= 1)                                                          \
            pix[-step] = clip(p0 + a);                                        \
        if (sa >= 2)                                                          \
            pix[-2 * step] = clip(p1 + b);                                    \
        if (sb >= 1)                                                          \
            pix[0] = clip(q0 - a);                                            \
        if (sb >= 2)                                                          \
            pix[step] = clip(q1 - b);                                         \
    }                                                                         \
}

BINK2G_FILTER_EDGE(bink2g_filter_edge,          uint8_t, av_clip_uint8)
BINK2G_FILTER_EDGE(bink2g_filter_residual_edge, int16_t, )

/* res: nb x nb blocks of 8x8, row stride nb * 8; s and dc: per block, raster order */
static void bink2g_filter_residual(const Bink2Context *c, int16_t *res, int nb,
                                   const uint8_t *s, const int *dc)
{
    const int size = nb * 8;

    for (int vertical = 1; vertical >= 0; vertical--) {
        if (c->frame_flags & (vertical ? 0x4000 : 0x8000))
            continue;
        for (int by = !vertical; by < nb; by++) {
            for (int bx = vertical; bx < nb; bx++) {
                const int a = (by - !vertical) * nb + bx - vertical;
                const int b = by * nb + bx;
                int sa = s[a], sb = s[b];

                if (sa == 3 && sb == 3) {
                    if (FFABS(dc[a] - dc[b]) <= 32)
                        continue;
                    sa = sb = 2;
                } else if (!sa && !sb) {
                    continue;
                }

                if (vertical)
                    bink2g_filter_residual_edge(res + by * 8 * size + bx * 8, 1, size, sa, sb);
                else
                    bink2g_filter_residual_edge(res + by * 8 * size + bx * 8, size, 1, sa, sb);
            }
        }
    }
}

static void bink2g_add_filtered_residual(uint8_t *dst, int stride, const int16_t *res, int size)
{
    for (int y = 0; y < size; y++) {
        for (int x = 0; x < size; x++)
            dst[x] = av_clip_uint8(dst[x] + res[x]);
        dst += stride;
        res += size;
    }
}

static int bink2g_decode_inter_luma(Bink2Context *c,
                                    GetBitContext *gb, int16_t block[4][64],
                                    unsigned *prev_cbp, int q,
                                    BlockDSPContext *dsp, uint8_t *dst, int stride,
                                    int flags)
{
    const int clipdc = (c->frame_flags & 0x40000) ? 2047 : 1023;
    const int filtered = bink2g_residual_filtered(c);
    int *dc = c->current_idc[c->mb_pos].dc[c->comp];
    int16_t res[32 * 32];
    uint8_t s[16];
    int bdc[16];
    unsigned cbp;
    int ret;

    *prev_cbp = cbp = bink2g_decode_cbp_luma(c, gb, *prev_cbp);

    bink2g_decode_dc(c, gb, dc, 1, q, -clipdc, clipdc, 0xA8);

    for (int i = 0; i < 4; i++) {
        uint16_t ac_class[4] = { 0 };

        ret = bink2g_decode_ac(gb, bink2g_scan, block, cbp >> (4 * i),
                               q, bink2g_inter_qmat, filtered ? ac_class : NULL);
        if (ret < 0)
            return ret;

        for (int j = 0; j < 4; j++) {
            block[j][0] = dc[i * 4 + j] * 8 + 32;
            bink2g_idct(block[j]);
            transpose_block(block[j]);
        }

        if (filtered) {
            for (int j = 0; j < 4; j++) {
                const int pos = luma_repos[i * 4 + j];
                const int k = (pos >> 2) * 4 + (pos & 3);

                s[k]   = (ac_class[j] >> 13) & 3;
                bdc[k] = dc[i * 4 + j];
                for (int y = 0; y < 8; y++)
                    memcpy(res + ((pos >> 2) * 8 + y) * 32 + (pos & 3) * 8,
                           block[j] + y * 8, 8 * sizeof(*res));
            }
            continue;
        }

        for (int j = 0; j < 4; j++)
            bink2g_add_residual(dst + (luma_repos[i * 4 + j] & 3) * 8 +
                                (luma_repos[i * 4 + j] >> 2) * 8 * stride,
                                stride, block[j]);

        for (int j = 0; j < 4; j++)
            bink2g_clip_output(dst + (luma_repos[i * 4 + j] & 3) * 8 +
                               (luma_repos[i * 4 + j] >> 2) * 8 * stride,
                               stride, block[j]);
    }

    if (filtered) {
        bink2g_filter_residual(c, res, 4, s, bdc);
        bink2g_add_filtered_residual(dst, stride, res, 32);
    }

    return 0;
}

static int bink2g_decode_inter_chroma(Bink2Context *c,
                                      GetBitContext *gb, int16_t block[4][64],
                                      unsigned *prev_cbp, int q,
                                      BlockDSPContext *dsp, uint8_t *dst, int stride,
                                      int flags)
{
    const int clipdc = (c->frame_flags & 0x40000) ? 2047 : 1023;
    const int filtered = bink2g_residual_filtered(c);
    int *dc = c->current_idc[c->mb_pos].dc[c->comp];
    uint16_t ac_class[4] = { 0 };
    int16_t res[16 * 16];
    uint8_t s[4];
    unsigned cbp;
    int ret;

    *prev_cbp = cbp = bink2g_decode_cbp_chroma(gb, *prev_cbp);

    bink2g_decode_dc(c, gb, dc, 0, q, -clipdc, clipdc, 0xA8);

    ret = bink2g_decode_ac(gb, bink2g_scan, block, cbp,
                           q, bink2g_inter_qmat, filtered ? ac_class : NULL);
    if (ret < 0)
        return ret;

    for (int j = 0; j < 4; j++) {
        block[j][0] = dc[j] * 8 + 32;
        bink2g_idct(block[j]);
        transpose_block(block[j]);
    }

    if (filtered) {
        for (int j = 0; j < 4; j++) {
            s[j] = (ac_class[j] >> 13) & 3;
            for (int y = 0; y < 8; y++)
                memcpy(res + ((j >> 1) * 8 + y) * 16 + (j & 1) * 8,
                       block[j] + y * 8, 8 * sizeof(*res));
        }
        bink2g_filter_residual(c, res, 2, s, dc);
        bink2g_add_filtered_residual(dst, stride, res, 16);
        return 0;
    }

    for (int j = 0; j < 4; j++)
        bink2g_add_residual(dst + (j & 1) * 8 +
                            (j >> 1) * 8 * stride, stride, block[j]);

    for (int j = 0; j < 4; j++)
        bink2g_clip_output(dst + (j & 1) * 8 +
                           (j >> 1) * 8 * stride, stride, block[j]);

    return 0;
}

static void bink2g_predict_mv(Bink2Context *c, int x, int y, int flags, MVectors mv)
{
    MVectors *c_mv = &c->current_mv[c->mb_pos].mv;
    MVectors *l_mv = &c->current_mv[FFMAX(c->mb_pos - 1, 0)].mv;
    MVectors *lt_mv = &c->prev_mv[FFMAX(c->mb_pos - 1, 0)].mv;
    MVectors *t_mv = &c->prev_mv[c->mb_pos].mv;

    if (mv.nb_vectors == 1) {
        if (flags & 0x80) {
            if (!(flags & 0x20)) {
                mv.v[0][0] += mid_pred(l_mv->v[0][0], l_mv->v[1][0], l_mv->v[3][0]);
                mv.v[0][1] += mid_pred(l_mv->v[0][1], l_mv->v[1][1], l_mv->v[3][1]);
            }
        } else {
            if (!(flags & 0x20)) {
                mv.v[0][0] += mid_pred(lt_mv->v[3][0], t_mv->v[2][0], l_mv->v[1][0]);
                mv.v[0][1] += mid_pred(lt_mv->v[3][1], t_mv->v[2][1], l_mv->v[1][1]);
            } else {
                mv.v[0][0] += mid_pred(t_mv->v[0][0], t_mv->v[2][0], t_mv->v[3][0]);
                mv.v[0][1] += mid_pred(t_mv->v[0][1], t_mv->v[2][1], t_mv->v[3][1]);
            }
        }

        c_mv->v[0][0] = mv.v[0][0];
        c_mv->v[0][1] = mv.v[0][1];
        c_mv->v[1][0] = mv.v[0][0];
        c_mv->v[1][1] = mv.v[0][1];
        c_mv->v[2][0] = mv.v[0][0];
        c_mv->v[2][1] = mv.v[0][1];
        c_mv->v[3][0] = mv.v[0][0];
        c_mv->v[3][1] = mv.v[0][1];

        return;
    }

    if (!(flags & 0x80)) {
        if (flags & 0x20) {
            c_mv->v[0][0] = mv.v[0][0] + mid_pred(t_mv->v[0][0], t_mv->v[2][0], t_mv->v[3][0]);
            c_mv->v[0][1] = mv.v[0][1] + mid_pred(t_mv->v[0][1], t_mv->v[2][1], t_mv->v[3][1]);
            c_mv->v[1][0] = mv.v[1][0] + mid_pred(t_mv->v[2][0], t_mv->v[3][0], c_mv->v[0][0]);
            c_mv->v[1][1] = mv.v[1][1] + mid_pred(t_mv->v[2][1], t_mv->v[3][1], c_mv->v[0][1]);
            c_mv->v[2][0] = mv.v[2][0] + mid_pred(t_mv->v[2][0], c_mv->v[0][0], c_mv->v[1][0]);
            c_mv->v[2][1] = mv.v[2][1] + mid_pred(t_mv->v[2][1], c_mv->v[0][1], c_mv->v[1][1]);
            c_mv->v[3][0] = mv.v[3][0] + mid_pred(c_mv->v[0][0], c_mv->v[1][0], c_mv->v[2][0]);
            c_mv->v[3][1] = mv.v[3][1] + mid_pred(c_mv->v[0][1], c_mv->v[1][1], c_mv->v[2][1]);
        } else {
            c_mv->v[0][0] = mv.v[0][0] + mid_pred(t_mv->v[2][0], lt_mv->v[3][0], l_mv->v[1][0]);
            c_mv->v[0][1] = mv.v[0][1] + mid_pred(t_mv->v[2][1], lt_mv->v[3][1], l_mv->v[1][1]);
            c_mv->v[1][0] = mv.v[1][0] + mid_pred(t_mv->v[2][0], t_mv->v[3][0],  c_mv->v[0][0]);
            c_mv->v[1][1] = mv.v[1][1] + mid_pred(t_mv->v[2][1], t_mv->v[3][1],  c_mv->v[0][1]);
            c_mv->v[2][0] = mv.v[2][0] + mid_pred(l_mv->v[1][0], l_mv->v[3][0],  c_mv->v[0][0]);
            c_mv->v[2][1] = mv.v[2][1] + mid_pred(l_mv->v[1][1], l_mv->v[3][1],  c_mv->v[0][1]);
            c_mv->v[3][0] = mv.v[3][0] + mid_pred(c_mv->v[0][0], c_mv->v[1][0],  c_mv->v[2][0]);
            c_mv->v[3][1] = mv.v[3][1] + mid_pred(c_mv->v[0][1], c_mv->v[1][1],  c_mv->v[2][1]);
        }
    } else {
        if (flags & 0x20) {
            c_mv->v[0][0] = mv.v[0][0];
            c_mv->v[0][1] = mv.v[0][1];
            c_mv->v[1][0] = mv.v[1][0] + mv.v[0][0];
            c_mv->v[1][1] = mv.v[1][1] + mv.v[0][1];
            c_mv->v[2][0] = mv.v[2][0] + mv.v[0][0];
            c_mv->v[2][1] = mv.v[2][1] + mv.v[0][1];
            c_mv->v[3][0] = mv.v[3][0] + mid_pred(c_mv->v[0][0], c_mv->v[1][0], c_mv->v[2][0]);
            c_mv->v[3][1] = mv.v[3][1] + mid_pred(c_mv->v[0][1], c_mv->v[1][1], c_mv->v[2][1]);
        } else {
            c_mv->v[0][0] = mv.v[0][0] + mid_pred(l_mv->v[0][0], l_mv->v[1][0], l_mv->v[3][0]);
            c_mv->v[0][1] = mv.v[0][1] + mid_pred(l_mv->v[0][1], l_mv->v[1][1], l_mv->v[3][1]);
            c_mv->v[2][0] = mv.v[2][0] + mid_pred(l_mv->v[1][0], l_mv->v[3][0], c_mv->v[0][0]);
            c_mv->v[2][1] = mv.v[2][1] + mid_pred(l_mv->v[1][1], l_mv->v[3][1], c_mv->v[0][1]);
            c_mv->v[1][0] = mv.v[1][0] + mid_pred(l_mv->v[1][0], c_mv->v[0][0], c_mv->v[2][0]);
            c_mv->v[1][1] = mv.v[1][1] + mid_pred(l_mv->v[1][1], c_mv->v[0][1], c_mv->v[2][1]);
            c_mv->v[3][0] = mv.v[3][0] + mid_pred(c_mv->v[0][0], c_mv->v[1][0], c_mv->v[2][0]);
            c_mv->v[3][1] = mv.v[3][1] + mid_pred(c_mv->v[0][1], c_mv->v[1][1], c_mv->v[2][1]);
        }
    }
}

static int bink2g_decode_mv(Bink2Context *c, GetBitContext *gb, int x, int y,
                            MVectors *mv)
{
    int num_mvs = get_bits1(gb) ? 1 : 4;

    mv->nb_vectors = num_mvs;

    for (int i = 0; i < 2; i++) {
        for (int j = 0; j < num_mvs; j++) {
            int val = get_vlc2(gb, bink2g_mv_vlc.table, bink2g_mv_vlc.bits, 1);

            if (val < 0)
                return AVERROR_INVALIDDATA;
            if (val >= 8 && val != 15)
                val = val - 15;
            if (val == 15) {
                int bits = get_unary(gb, 1, 12) + 4;
                val = get_bits(gb, bits) + (1 << bits) - 1;
                if (val & 1)
                    val = (-(val >> 1)) - 1;
                else
                    val =    val >> 1;
            }
            mv->v[j][i] = val;
        }
    }

    return 0;
}

static int update_intra_q(Bink2Context *c, int8_t *intra_q, int dq, int flags)
{
    if ((flags & 0x20) && (flags & 0x80))
        *intra_q = 16 + dq;
    else if (flags & 0x80)
        *intra_q = c->current_q[c->mb_pos - 1].intra_q + dq;
    else if (flags & 0x20)
        *intra_q = c->prev_q[c->mb_pos].intra_q + dq;
    else
        *intra_q = mid_pred(c->prev_q[c->mb_pos].intra_q,
                            c->current_q[c->mb_pos - 1].intra_q,
                            c->prev_q[c->mb_pos - 1].intra_q) + dq;

    if (*intra_q < 0 || *intra_q >= FF_ARRAY_ELEMS(bink2g_dc_pat))
        return AVERROR_INVALIDDATA;

    return 0;
}

static int update_inter_q(Bink2Context *c, int8_t *inter_q, int dq, int flags)
{
    if ((flags & 0x20) && (flags & 0x80))
        *inter_q = 16 + dq;
    else if (flags & 0x80)
        *inter_q = c->current_q[c->mb_pos - 1].inter_q + dq;
    else if (flags & 0x20)
        *inter_q = c->prev_q[c->mb_pos].inter_q + dq;
    else
        *inter_q = mid_pred(c->prev_q[c->mb_pos].inter_q,
                            c->current_q[c->mb_pos - 1].inter_q,
                            c->prev_q[c->mb_pos - 1].inter_q) + dq;

    if (*inter_q < 0 || *inter_q >= FF_ARRAY_ELEMS(bink2g_dc_pat))
        return AVERROR_INVALIDDATA;

    return 0;
}

#undef CH1FILTER
#undef CH2FILTER
#undef CH3FILTER
#define CH1FILTER(src, shift) ((3*(src)[0] +   (src)[1] + (1<<shift)/2) >> shift)
#define CH2FILTER(src, shift) ((2*(src)[0] + 2*(src)[1] + (1<<shift)/2) >> shift)
#define CH3FILTER(src, shift) ((  (src)[0] + 3*(src)[1] + (1<<shift)/2) >> shift)

#undef CV1FILTER
#undef CV2FILTER
#undef CV3FILTER
#define CV1FILTER(src, i, shift) ((3*(src)[0] +   (src)[i] + (1<<shift)/2) >> shift)
#define CV2FILTER(src, i, shift) ((2*(src)[0] + 2*(src)[i] + (1<<shift)/2) >> shift)
#define CV3FILTER(src, i, shift) ((  (src)[0] + 3*(src)[i] + (1<<shift)/2) >> shift)

/* A half-pel motion vector component (luma half-pel units) that places a
 * visible 16x16 luma block exactly 19 pixels before the end of the
 * reference frame, the last position where the 6-tap filter still fits,
 * is replaced by the full-pel position 2 pixels before it. Chroma blocks
 * use the replaced luma vector. KB2g streams have such vectors; streams
 * from later encoders only have them on blocks below the picture, which
 * are clamped instead. */
static int bink2g_edge_mv(int mv, int pos, int size)
{
    if ((mv & 1) && pos + 16 <= size && (mv >> 1) + pos == size - 19)
        mv -= 5;
    return mv;
}

/* Clamp the vertical component of a motion vector (luma half-pel units)
 * so that a 16x16 luma block at row y, plus the rows its 6-tap filter reads
 * below it for half-pel positions, comes from inside the reference frame.
 * The fractional part is kept. This only triggers for blocks below the
 * picture, in the last macroblock row when the height is not a multiple
 * of 32. Chroma blocks use the clamped luma vector. */
static int bink2g_clamp_mv_y(int mv, int y, int height)
{
    const int lim = height - 16 - ((mv & 1) ? 3 : 0);

    if ((mv >> 1) + y > lim)
        return 2 * (lim - y) + (mv & 1);
    return bink2g_edge_mv(mv, y, height);
}

static void bink2g_c_mc(Bink2Context *c, int x, int y,
                        uint8_t *dst, int stride,
                        uint8_t *src, int sstride,
                        int width, int height,
                        int mv_x, int mv_y,
                        int mode)
{
    uint8_t mtemp[9*9];
    uint16_t temp[8*9];
    uint8_t *msrc;

    for (int y = 0; y < 9; y++) {
        for (int x = 0; x < 9; x++)
            mtemp[y*9 + x] = src[av_clip(mv_x+x, 0, width-1) + av_clip(mv_y+y, 0, height-1) * sstride];
    }

    msrc = mtemp;

    switch (mode) {
    case 0:
        copy_block8(dst, msrc, stride, 9, 8);
        break;
    case 1:
        for (int j = 0; j < 8; j++) {
            for (int i = 0; i < 8; i++)
                dst[i] = av_clip_uint8(CH1FILTER(msrc + i, 2));
            dst  += stride;
            msrc += 9;
        }
        break;
    case 2:
        for (int j = 0; j < 8; j++) {
            for (int i = 0; i < 8; i++)
                dst[i] = av_clip_uint8(CH2FILTER(msrc + i, 2));
            dst  += stride;
            msrc += 9;
        }
        break;
    case 3:
        for (int j = 0; j < 8; j++) {
            for (int i = 0; i < 8; i++)
                dst[i] = av_clip_uint8(CH3FILTER(msrc + i, 2));
            dst  += stride;
            msrc += 9;
        }
        break;
    case 4:
        for (int j = 0; j < 8; j++) {
            for (int i = 0; i < 8; i++)
                dst[i*stride] = av_clip_uint8(CV1FILTER(msrc + i*9, 9, 2));
            dst  += 1;
            msrc += 1;
        }
        break;
    case 5:
        for (int i = 0; i < 9; i++) {
            for (int j = 0; j < 8; j++)
                temp[i*8+j] = CH1FILTER(msrc + j, 0);
            msrc += 9;
        }
        for (int j = 0; j < 8; j++) {
            for (int i = 0; i < 8; i++)
                dst[i] = av_clip_uint8(CV1FILTER(temp+j*8+i, 8, 4));
            dst  += stride;
        }
        break;
    case 6:
        for (int i = 0; i < 9; i++) {
            for (int j = 0; j < 8; j++)
                temp[i*8+j] = CH2FILTER(msrc + j, 0);
            msrc += 9;
        }
        for (int j = 0; j < 8; j++) {
            for (int i = 0; i < 8; i++)
                dst[i] = av_clip_uint8(CV1FILTER(temp+j*8+i, 8, 4));
            dst  += stride;
        }
        break;
    case 7:
        for (int i = 0; i < 9; i++) {
            for (int j = 0; j < 8; j++)
                temp[i*8+j] = CH3FILTER(msrc + j, 0);
            msrc += 9;
        }
        for (int j = 0; j < 8; j++) {
            for (int i = 0; i < 8; i++)
                dst[i] = av_clip_uint8(CV1FILTER(temp+j*8+i, 8, 4));
            dst  += stride;
        }
        break;
    case 8:
        for (int j = 0; j < 8; j++) {
            for (int i = 0; i < 8; i++)
                dst[i*stride] = av_clip_uint8(CV2FILTER(msrc + i*9, 9, 2));
            dst  += 1;
            msrc += 1;
        }
        break;
    case 9:
        for (int i = 0; i < 9; i++) {
            for (int j = 0; j < 8; j++)
                temp[i*8+j] = CH1FILTER(msrc + j, 0);
            msrc += 9;
        }
        for (int j = 0; j < 8; j++) {
            for (int i = 0; i < 8; i++)
                dst[i] = av_clip_uint8(CV2FILTER(temp+j*8+i, 8, 4));
            dst  += stride;
        }
        break;
    case 10:
        for (int i = 0; i < 9; i++) {
            for (int j = 0; j < 8; j++)
                temp[i*8+j] = CH2FILTER(msrc + j, 0);
            msrc += 9;
        }
        for (int j = 0; j < 8; j++) {
            for (int i = 0; i < 8; i++)
                dst[i] = av_clip_uint8(CV2FILTER(temp+j*8+i, 8, 4));
            dst  += stride;
        }
        break;
    case 11:
        for (int i = 0; i < 9; i++) {
            for (int j = 0; j < 8; j++)
                temp[i*8+j] = CH3FILTER(msrc + j, 0);
            msrc += 9;
        }
        for (int j = 0; j < 8; j++) {
            for (int i = 0; i < 8; i++)
                dst[i] = av_clip_uint8(CV2FILTER(temp+j*8+i, 8, 4));
            dst  += stride;
        }
        break;
    case 12:
        for (int j = 0; j < 8; j++) {
            for (int i = 0; i < 8; i++)
                dst[i*stride] = av_clip_uint8(CV3FILTER(msrc + i*9, 9, 2));
            dst  += 1;
            msrc += 1;
        }
        break;
    case 13:
        for (int i = 0; i < 9; i++) {
            for (int j = 0; j < 8; j++)
                temp[i*8+j] = CH1FILTER(msrc + j, 0);
            msrc += 9;
        }
        for (int j = 0; j < 8; j++) {
            for (int i = 0; i < 8; i++)
                dst[i] = av_clip_uint8(CV3FILTER(temp+j*8+i, 8, 4));
            dst  += stride;
        }
        break;
    case 14:
        for (int i = 0; i < 9; i++) {
            for (int j = 0; j < 8; j++)
                temp[i*8+j] = CH2FILTER(msrc + j, 0);
            msrc += 9;
        }
        for (int j = 0; j < 8; j++) {
            for (int i = 0; i < 8; i++)
                dst[i] = av_clip_uint8(CV3FILTER(temp+j*8+i, 8, 4));
            dst  += stride;
        }
        break;
    case 15:
        for (int i = 0; i < 9; i++) {
            for (int j = 0; j < 8; j++)
                temp[i*8+j] = CH3FILTER(msrc + j, 0);
            msrc += 9;
        }
        for (int j = 0; j < 8; j++) {
            for (int i = 0; i < 8; i++)
                dst[i] = av_clip_uint8(CV3FILTER(temp+j*8+i, 8, 4));
            dst  += stride;
        }
        break;
    }
}

static int bink2g_mcompensate_chroma(Bink2Context *c, int x, int y,
                                     uint8_t *dst, int stride,
                                     uint8_t *src, int sstride,
                                     int width, int height)
{
    MVectors *mv = &c->current_mv[c->mb_pos].mv;
    int mv_x, mv_y, mode, vx, vy;

    vx    = bink2g_edge_mv(mv->v[0][0], 2 * x, 2 * width);
    mv_x  = (vx >> 2) + x;
    vy    = bink2g_clamp_mv_y(mv->v[0][1], 2 * y, 2 * height);
    mv_y  = (vy >> 2) + y;
    mode  =  vx & 3;
    mode |= (vy & 3) << 2;
    bink2g_c_mc(c, x, y, dst + x, stride, src, sstride, width, height, mv_x, mv_y, mode);

    vx    = bink2g_edge_mv(mv->v[1][0], 2 * x + 16, 2 * width);
    mv_x  = (vx >> 2) + x + 8;
    vy    = bink2g_clamp_mv_y(mv->v[1][1], 2 * y, 2 * height);
    mv_y  = (vy >> 2) + y;
    mode  =  vx & 3;
    mode |= (vy & 3) << 2;
    bink2g_c_mc(c, x, y, dst + x + 8, stride, src, sstride, width, height, mv_x, mv_y, mode);

    vx    = bink2g_edge_mv(mv->v[2][0], 2 * x, 2 * width);
    mv_x  = (vx >> 2) + x;
    vy    = bink2g_clamp_mv_y(mv->v[2][1], 2 * y + 16, 2 * height);
    mv_y  = (vy >> 2) + y + 8;
    mode  =  vx & 3;
    mode |= (vy & 3) << 2;
    bink2g_c_mc(c, x, y, dst + x + 8 * stride, stride, src, sstride, width, height, mv_x, mv_y, mode);

    vx    = bink2g_edge_mv(mv->v[3][0], 2 * x + 16, 2 * width);
    mv_x  = (vx >> 2) + x + 8;
    vy    = bink2g_clamp_mv_y(mv->v[3][1], 2 * y + 16, 2 * height);
    mv_y  = (vy >> 2) + y + 8;
    mode  =  vx & 3;
    mode |= (vy & 3) << 2;
    bink2g_c_mc(c, x, y, dst + x + 8 + 8 * stride, stride, src, sstride, width, height, mv_x, mv_y, mode);

    return 0;
}

static void bink2g_y_mc(Bink2Context *c, int x, int y,
                        uint8_t *dst, int stride,
                        uint8_t *src, int sstride,
                        int width, int height,
                        int mv_x, int mv_y, int mode)
{
    uint8_t mtemp[21 * 21];
    uint8_t *msrc;

    for (int y = 0; y < 21; y++) {
        for (int x = 0; x < 21; x++)
            mtemp[y*21 + x] = src[av_clip(mv_x+x-2, 0, width-1) + av_clip(mv_y+y-2, 0, height-1) * sstride];
    }

    msrc = mtemp + 21 * 2 + 2;

    if (mode == 0) {
        copy_block16(dst, msrc, stride, 21, 16);
    } else if (mode == 1) {
        for (int j = 0; j < 16; j++) {
            for (int i = 0; i < 16; i++)
                dst[i] = av_clip_uint8(LHFILTER(msrc + i));
            dst  += stride;
            msrc += 21;
        }
    } else if (mode == 2) {
        for (int j = 0; j < 16; j++) {
            for (int i = 0; i < 16; i++)
                dst[i*stride] = av_clip_uint8(LVFILTER(msrc + i*21, 21));
            dst  += 1;
            msrc += 1;
        }
    } else if (mode == 3) {
        int16_t temp[21 * 16];

        msrc -= 2*21;
        for (int i = 0; i < 21; i++) {
            for (int j = 0; j < 16; j++)
                temp[i*16+j] = LHFILTER(msrc + j);
            msrc += 21;
        }
        for (int j = 0; j < 16; j++) {
            for (int i = 0; i < 16; i++)
                dst[i] = av_clip_uint8(LVFILTER(temp+(j+2)*16+i, 16));
            dst  += stride;
        }
    }
}

static int bink2g_mcompensate_luma(Bink2Context *c, int x, int y,
                                   uint8_t *dst, int stride,
                                   uint8_t *src, int sstride,
                                   int width, int height)
{
    MVectors *mv = &c->current_mv[c->mb_pos].mv;
    int mv_x, mv_y, mode, vx, vy;

    vx    = bink2g_edge_mv(mv->v[0][0], x, width);
    mv_x  = (vx >> 1) + x;
    vy    = bink2g_clamp_mv_y(mv->v[0][1], y, height);
    mv_y  = (vy >> 1) + y;
    mode  =  vx & 1;
    mode |= (vy & 1) << 1;
    bink2g_y_mc(c, x, y, dst + x, stride, src, sstride, width, height, mv_x, mv_y, mode);

    vx    = bink2g_edge_mv(mv->v[1][0], x + 16, width);
    mv_x  = (vx >> 1) + x + 16;
    vy    = bink2g_clamp_mv_y(mv->v[1][1], y, height);
    mv_y  = (vy >> 1) + y;
    mode  =  vx & 1;
    mode |= (vy & 1) << 1;
    bink2g_y_mc(c, x, y, dst + x + 16, stride, src, sstride, width, height, mv_x, mv_y, mode);

    vx    = bink2g_edge_mv(mv->v[2][0], x, width);
    mv_x  = (vx >> 1) + x;
    vy    = bink2g_clamp_mv_y(mv->v[2][1], y + 16, height);
    mv_y  = (vy >> 1) + y + 16;
    mode  =  vx & 1;
    mode |= (vy & 1) << 1;
    bink2g_y_mc(c, x, y, dst + x + 16 * stride, stride, src, sstride, width, height, mv_x, mv_y, mode);

    vx    = bink2g_edge_mv(mv->v[3][0], x + 16, width);
    mv_x  = (vx >> 1) + x + 16;
    vy    = bink2g_clamp_mv_y(mv->v[3][1], y + 16, height);
    mv_y  = (vy >> 1) + y + 16;
    mode  =  vx & 1;
    mode |= (vy & 1) << 1;
    bink2g_y_mc(c, x, y, dst + x + 16 + 16 * stride, stride, src, sstride, width, height, mv_x, mv_y, mode);

    return 0;
}

static int bink2g_average_block(uint8_t *src, int stride)
{
    int sum = 0;

    for (int i = 0; i < 8; i++) {
        int avg_a = (src[i+0*stride] + src[i+1*stride] + 1) >> 1;
        int avg_b = (src[i+2*stride] + src[i+3*stride] + 1) >> 1;
        int avg_c = (src[i+4*stride] + src[i+5*stride] + 1) >> 1;
        int avg_d = (src[i+6*stride] + src[i+7*stride] + 1) >> 1;
        int avg_e = (avg_a + avg_b + 1) >> 1;
        int avg_f = (avg_c + avg_d + 1) >> 1;
        int avg_g = (avg_e + avg_f + 1) >> 1;
        sum += avg_g;
    }

    return sum;
}

static void bink2g_average_chroma(Bink2Context *c, int x, int y,
                                  uint8_t *src, int stride,
                                  int *dc)
{
    for (int i = 0; i < 4; i++) {
        int X = i & 1;
        int Y = i >> 1;
        dc[i] = bink2g_average_block(src + x + X * 8 + (y + Y * 8) * stride, stride);
    }
}

static void bink2g_average_luma(Bink2Context *c, int x, int y,
                                uint8_t *src, int stride,
                                int *dc)
{
    for (int i = 0; i < 16; i++) {
        int I = luma_repos[i];
        int X = I & 3;
        int Y = I >> 2;
        dc[i] = bink2g_average_block(src + x + X * 8 + (y + Y * 8) * stride, stride);
    }
}

/* Record what the in-loop filter needs from a macroblock that is not intra. */
static void bink2g_store_mb_info(Bink2Context *c, int type)
{
    const MVectors *mv = &c->current_mv[c->mb_pos].mv;
    const int has_mv = type == MOTION_BLOCK || type == RESIDUE_BLOCK;
    const int qx = c->mb_pos * 2, qy = c->mb_y * 2;

    for (int j = 0; j < 4; j++) {
        int16_t *dst = c->quad_mv[(qy + (j >> 1)) * c->quad_mv_stride + qx + (j & 1)];

        dst[0] = has_mv ? mv->v[j][0] : 0;
        dst[1] = has_mv ? mv->v[j][1] : 0;
    }

    if (type == INTRA_BLOCK)
        return;

    for (int p = 0; p < 4; p += 3) {
        for (int by = 0; by < 4; by++)
            memset(c->block_info[p] + (c->mb_y * 4 + by) * c->block_info_stride[p] + c->mb_pos * 4,
                   0, 4 * sizeof(**c->block_info));
    }
    for (int p = 1; p < 3; p++) {
        for (int by = 0; by < 2; by++)
            memset(c->block_info[p] + (c->mb_y * 2 + by) * c->block_info_stride[p] + c->mb_pos * 2,
                   0, 2 * sizeof(**c->block_info));
    }
}

static int bink2g_dc_smooth_weight(int d, int i)
{
    switch (i) {
    case 0: return (d * 26624) >> 16;
    case 1: return (d * 18432) >> 16;
    case 2: return (d * 12288) >> 16;
    case 3: return (d *  7168) >> 16;
    case 4: return d >> 4;
    case 5: return d >> 5;
    case 6: return d >> 7;
    }
    return 0;
}

/* Replace an intra block without AC coefficients by a smooth surface
 * through the DCs of its neighbours that are similar flat intra blocks. */
static void bink2g_dc_smooth_block(uint8_t *dst, int stride, const uint16_t *info,
                                   int info_stride, int bx, int by, int bw, int bh,
                                   int thr)
{
    const int16_t c = info[0];
    int g[3][3], h[3][8];

    for (int dy = -1; dy <= 1; dy++) {
        for (int dx = -1; dx <= 1; dx++) {
            g[dy + 1][dx + 1] = -1;
            if (bx + dx >= 0 && bx + dx < bw && by + dy >= 0 && by + dy < bh) {
                const int16_t n = info[dy * info_stride + dx];

                if (FFABS((int16_t)(n - c)) < thr)
                    g[dy + 1][dx + 1] = n & 0x1FFF;
            }
        }
    }

    g[1][1] = c & 0x1FFF;
    if (g[0][1] < 0)
        g[0][1] = g[1][1];
    if (g[2][1] < 0)
        g[2][1] = g[1][1];
    if (g[1][0] < 0)
        g[1][0] = g[1][1];
    if (g[1][2] < 0)
        g[1][2] = g[1][1];
    for (int r = 0; r < 3; r += 2) {
        if (g[r][0] < 0)
            g[r][0] = g[1][0];
        if (g[r][2] < 0)
            g[r][2] = g[1][2];
    }

    for (int r = 0; r < 3; r++) {
        for (int i = 0; i < 8; i++)
            h[r][i] = g[r][1] + 4 + bink2g_dc_smooth_weight(g[r][0] - g[r][1], i) +
                                    bink2g_dc_smooth_weight(g[r][2] - g[r][1], 7 - i);
    }

    for (int j = 0; j < 8; j++) {
        for (int i = 0; i < 8; i++) {
            const int v = h[1][i] + bink2g_dc_smooth_weight(h[0][i] - h[1][i], j) +
                                    bink2g_dc_smooth_weight(h[2][i] - h[1][i], 7 - j);

            dst[i] = av_clip_uint8(v >> 3);
        }
        dst += stride;
    }
}

/* Edges past the end of a flag list are not filtered. */
static int bink2g_edge_disabled(const uint8_t *flags, int count, int idx)
{
    if (idx >= count)
        return 1;
    return (flags[idx >> 3] >> (idx & 7)) & 1;
}

static void bink2g_filter_edges(Bink2Context *c, uint8_t *data, int stride,
                                int comp, int vertical)
{
    const uint16_t *info = c->block_info[comp];
    const int info_stride = c->block_info_stride[comp];
    const int shift = comp ? 1 : 0;
    const int bw = (c->avctx->coded_width  >> shift) >> 3;
    const int bh = (c->avctx->coded_height >> shift) >> 3;
    const int ncols = (c->avctx->coded_width >> 3) - 1;
    const int nrows = (FFALIGN(c->avctx->height, 16) >> 3) - 1;

    for (int by = !vertical; by < bh; by++) {
        for (int bx = vertical; bx < bw; bx++) {
            const int ax = bx - vertical;
            const int ay = by - !vertical;
            const uint16_t ia = info[ay * info_stride + ax];
            const uint16_t ib = info[by * info_stride + bx];
            int sa = (ia & 0x8000) ? (ia >> 13) & 3 : 0;
            int sb = (ib & 0x8000) ? (ib >> 13) & 3 : 0;

            if (vertical) {
                if (bink2g_edge_disabled(c->col_cbp, ncols, (bx << shift) - 1))
                    continue;
            } else if (comp == 0 && by == bh - 1) {
                /* RAD's decoder ignores the row flag of the last luma row edge. */
                if (by - 1 >= nrows)
                    continue;
            } else if (bink2g_edge_disabled(c->row_cbp, nrows, (by << shift) - 1)) {
                continue;
            }

            if (!(ia & 0x8000) && !(ib & 0x8000)) {
                const int16_t *mva = c->quad_mv[((ay << shift) >> 1) * c->quad_mv_stride + ((ax << shift) >> 1)];
                const int16_t *mvb = c->quad_mv[((by << shift) >> 1) * c->quad_mv_stride + ((bx << shift) >> 1)];

                if (FFABS(mva[0] - mvb[0]) >= 2 || FFABS(mva[1] - mvb[1]) >= 2) {
                    sa |= 2;
                    sb |= 2;
                }
            }

            if (sa == sb && (sa == 0 || sa == 3))
                continue;

            if (vertical)
                bink2g_filter_edge(data + by * 8 * stride + bx * 8, 1, stride, sa, sb);
            else
                bink2g_filter_edge(data + by * 8 * stride + bx * 8, stride, 1, sa, sb);
        }
    }
}

static const struct { uint8_t n, idx[8]; float w[8]; } bink2f_smooth_taps[64] = {
    { 4, { 0, 3, 1, 4 }, { 0x1.8b0a3ap-6f, 0x1.f91638p-6f, 0x1.f91638p-6f, 0x1.41ace6p-5f } },
    { 4, { 0, 3, 1, 4 }, { 0x1.1fd098p-6f, 0x1.723578p-6f, 0x1.3227eep-5f, 0x1.851d46p-5f } },
    { 4, { 0, 3, 1, 4 }, { 0x1.7a1c14p-7f, 0x1.eafa6ep-7f, 0x1.638934p-5f, 0x1.c37968p-5f } },
    { 6, { 0, 3, 1, 4, 2, 5 }, { 0x1.a19d1ap-8f, 0x1.136638p-7f, 0x1.7a1c14p-5f, 0x1.de900cp-5f, 0x1.3c082ep-9f, 0x1.ace688p-9f } },
    { 6, { 0, 3, 1, 4, 2, 5 }, { 0x1.3c082ep-9f, 0x1.ace688p-9f, 0x1.7a1c14p-5f, 0x1.de900cp-5f, 0x1.a19d1ap-8f, 0x1.136638p-7f } },
    { 4, { 1, 4, 2, 5 }, { 0x1.638934p-5f, 0x1.c37968p-5f, 0x1.7a1c14p-7f, 0x1.eafa6ep-7f } },
    { 4, { 1, 4, 2, 5 }, { 0x1.3227eep-5f, 0x1.851d46p-5f, 0x1.1fd098p-6f, 0x1.723578p-6f } },
    { 4, { 1, 4, 2, 5 }, { 0x1.f91638p-6f, 0x1.41ace6p-5f, 0x1.8b0a3ap-6f, 0x1.f91638p-6f } },
    { 4, { 0, 3, 1, 4 }, { 0x1.1fd098p-6f, 0x1.3227eep-5f, 0x1.723578p-6f, 0x1.851d46p-5f } },
    { 4, { 0, 3, 1, 4 }, { 0x1.9f5b36p-7f, 0x1.c25876p-6f, 0x1.c25876p-6f, 0x1.d618fap-5f } },
    { 4, { 0, 3, 1, 4 }, { 0x1.0ca08ep-7f, 0x1.2c3afap-6f, 0x1.05dae6p-5f, 0x1.1093dcp-4f } },
    { 6, { 0, 3, 1, 4, 2, 5 }, { 0x1.20f18ap-8f, 0x1.53bcp-7f, 0x1.17e9fep-5f, 0x1.206112p-4f, 0x1.9f5b36p-10f, 0x1.0ca08ep-8f } },
    { 6, { 0, 3, 1, 4, 2, 5 }, { 0x1.9f5b36p-10f, 0x1.0ca08ep-8f, 0x1.17e9fep-5f, 0x1.206112p-4f, 0x1.20f18ap-8f, 0x1.53bcp-7f } },
    { 4, { 1, 4, 2, 5 }, { 0x1.05dae6p-5f, 0x1.1093dcp-4f, 0x1.0ca08ep-7f, 0x1.2c3afap-6f } },
    { 4, { 1, 4, 2, 5 }, { 0x1.c25876p-6f, 0x1.d618fap-5f, 0x1.9f5b36p-7f, 0x1.c25876p-6f } },
    { 4, { 1, 4, 2, 5 }, { 0x1.723578p-6f, 0x1.851d46p-5f, 0x1.1fd098p-6f, 0x1.3227eep-5f } },
    { 4, { 0, 3, 1, 4 }, { 0x1.7a1c14p-7f, 0x1.638934p-5f, 0x1.eafa6ep-7f, 0x1.c37968p-5f } },
    { 4, { 0, 3, 1, 4 }, { 0x1.0ca08ep-7f, 0x1.05dae6p-5f, 0x1.2c3afap-6f, 0x1.1093dcp-4f } },
    { 4, { 0, 3, 1, 4 }, { 0x1.529b0ep-8f, 0x1.5de47ep-6f, 0x1.5de47ep-6f, 0x1.3c082ep-4f } },
    { 6, { 0, 3, 1, 4, 2, 5 }, { 0x1.5ba29ap-9f, 0x1.8d4c1ep-7f, 0x1.78fb22p-6f, 0x1.4e1748p-4f, 0x1.c37968p-11f, 0x1.3c082ep-8f } },
    { 6, { 0, 3, 1, 4, 2, 5 }, { 0x1.c37968p-11f, 0x1.3c082ep-8f, 0x1.78fb22p-6f, 0x1.4e1748p-4f, 0x1.5ba29ap-9f, 0x1.8d4c1ep-7f } },
    { 4, { 1, 4, 2, 5 }, { 0x1.5de47ep-6f, 0x1.3c082ep-4f, 0x1.529b0ep-8f, 0x1.5de47ep-6f } },
    { 4, { 1, 4, 2, 5 }, { 0x1.2c3afap-6f, 0x1.1093dcp-4f, 0x1.0ca08ep-7f, 0x1.05dae6p-5f } },
    { 4, { 1, 4, 2, 5 }, { 0x1.eafa6ep-7f, 0x1.c37968p-5f, 0x1.7a1c14p-7f, 0x1.638934p-5f } },
    { 6, { 0, 3, 6, 1, 4, 7 }, { 0x1.a19d1ap-8f, 0x1.7a1c14p-5f, 0x1.3c082ep-9f, 0x1.136638p-7f, 0x1.de900cp-5f, 0x1.ace688p-9f } },
    { 6, { 0, 3, 6, 1, 4, 7 }, { 0x1.20f18ap-8f, 0x1.17e9fep-5f, 0x1.9f5b36p-10f, 0x1.53bcp-7f, 0x1.206112p-4f, 0x1.0ca08ep-8f } },
    { 6, { 0, 3, 6, 1, 4, 7 }, { 0x1.5ba29ap-9f, 0x1.78fb22p-6f, 0x1.c37968p-11f, 0x1.8d4c1ep-7f, 0x1.4e1748p-4f, 0x1.3c082ep-8f } },
    { 8, { 0, 3, 6, 1, 4, 7, 2, 5 }, { 0x1.450fbcp-10f, 0x1.b16a5p-7f, 0x1.450fbcp-12f, 0x1.b16a5p-7f, 0x1.60266p-4f, 0x1.60266p-8f, 0x1.450fbcp-12f, 0x1.60266p-8f } },
    { 8, { 0, 3, 1, 4, 7, 2, 5, 8 }, { 0x1.450fbcp-12f, 0x1.60266p-8f, 0x1.b16a5p-7f, 0x1.60266p-4f, 0x1.60266p-8f, 0x1.450fbcp-10f, 0x1.b16a5p-7f, 0x1.450fbcp-12f } },
    { 6, { 1, 4, 7, 2, 5, 8 }, { 0x1.8d4c1ep-7f, 0x1.4e1748p-4f, 0x1.3c082ep-8f, 0x1.5ba29ap-9f, 0x1.78fb22p-6f, 0x1.c37968p-11f } },
    { 6, { 1, 4, 7, 2, 5, 8 }, { 0x1.53bcp-7f, 0x1.206112p-4f, 0x1.0ca08ep-8f, 0x1.20f18ap-8f, 0x1.17e9fep-5f, 0x1.9f5b36p-10f } },
    { 6, { 1, 4, 7, 2, 5, 8 }, { 0x1.136638p-7f, 0x1.de900cp-5f, 0x1.ace688p-9f, 0x1.a19d1ap-8f, 0x1.7a1c14p-5f, 0x1.3c082ep-9f } },
    { 6, { 0, 3, 6, 1, 4, 7 }, { 0x1.3c082ep-9f, 0x1.7a1c14p-5f, 0x1.a19d1ap-8f, 0x1.ace688p-9f, 0x1.de900cp-5f, 0x1.136638p-7f } },
    { 6, { 0, 3, 6, 1, 4, 7 }, { 0x1.9f5b36p-10f, 0x1.17e9fep-5f, 0x1.20f18ap-8f, 0x1.0ca08ep-8f, 0x1.206112p-4f, 0x1.53bcp-7f } },
    { 6, { 0, 3, 6, 1, 4, 7 }, { 0x1.c37968p-11f, 0x1.78fb22p-6f, 0x1.5ba29ap-9f, 0x1.3c082ep-8f, 0x1.4e1748p-4f, 0x1.8d4c1ep-7f } },
    { 8, { 0, 3, 6, 1, 4, 7, 5, 8 }, { 0x1.450fbcp-12f, 0x1.b16a5p-7f, 0x1.450fbcp-10f, 0x1.60266p-8f, 0x1.60266p-4f, 0x1.b16a5p-7f, 0x1.60266p-8f, 0x1.450fbcp-12f } },
    { 8, { 6, 3, 1, 4, 7, 2, 5, 8 }, { 0x1.450fbcp-12f, 0x1.60266p-8f, 0x1.60266p-8f, 0x1.60266p-4f, 0x1.b16a5p-7f, 0x1.450fbcp-12f, 0x1.b16a5p-7f, 0x1.450fbcp-10f } },
    { 6, { 1, 4, 7, 2, 5, 8 }, { 0x1.3c082ep-8f, 0x1.4e1748p-4f, 0x1.8d4c1ep-7f, 0x1.c37968p-11f, 0x1.78fb22p-6f, 0x1.5ba29ap-9f } },
    { 6, { 1, 4, 7, 2, 5, 8 }, { 0x1.0ca08ep-8f, 0x1.206112p-4f, 0x1.53bcp-7f, 0x1.9f5b36p-10f, 0x1.17e9fep-5f, 0x1.20f18ap-8f } },
    { 6, { 1, 4, 7, 2, 5, 8 }, { 0x1.ace688p-9f, 0x1.de900cp-5f, 0x1.136638p-7f, 0x1.3c082ep-9f, 0x1.7a1c14p-5f, 0x1.a19d1ap-8f } },
    { 4, { 6, 3, 4, 7 }, { 0x1.7a1c14p-7f, 0x1.638934p-5f, 0x1.c37968p-5f, 0x1.eafa6ep-7f } },
    { 4, { 6, 3, 4, 7 }, { 0x1.0ca08ep-7f, 0x1.05dae6p-5f, 0x1.1093dcp-4f, 0x1.2c3afap-6f } },
    { 4, { 6, 3, 4, 7 }, { 0x1.529b0ep-8f, 0x1.5de47ep-6f, 0x1.3c082ep-4f, 0x1.5de47ep-6f } },
    { 6, { 6, 3, 4, 7, 5, 8 }, { 0x1.5ba29ap-9f, 0x1.8d4c1ep-7f, 0x1.4e1748p-4f, 0x1.78fb22p-6f, 0x1.3c082ep-8f, 0x1.c37968p-11f } },
    { 6, { 6, 3, 4, 7, 5, 8 }, { 0x1.c37968p-11f, 0x1.3c082ep-8f, 0x1.4e1748p-4f, 0x1.78fb22p-6f, 0x1.8d4c1ep-7f, 0x1.5ba29ap-9f } },
    { 4, { 4, 7, 5, 8 }, { 0x1.3c082ep-4f, 0x1.5de47ep-6f, 0x1.5de47ep-6f, 0x1.529b0ep-8f } },
    { 4, { 4, 7, 5, 8 }, { 0x1.1093dcp-4f, 0x1.2c3afap-6f, 0x1.05dae6p-5f, 0x1.0ca08ep-7f } },
    { 4, { 4, 7, 5, 8 }, { 0x1.c37968p-5f, 0x1.eafa6ep-7f, 0x1.638934p-5f, 0x1.7a1c14p-7f } },
    { 4, { 6, 3, 4, 7 }, { 0x1.1fd098p-6f, 0x1.3227eep-5f, 0x1.851d46p-5f, 0x1.723578p-6f } },
    { 4, { 6, 3, 4, 7 }, { 0x1.9f5b36p-7f, 0x1.c25876p-6f, 0x1.d618fap-5f, 0x1.c25876p-6f } },
    { 4, { 6, 3, 4, 7 }, { 0x1.0ca08ep-7f, 0x1.2c3afap-6f, 0x1.1093dcp-4f, 0x1.05dae6p-5f } },
    { 6, { 6, 3, 4, 7, 5, 8 }, { 0x1.20f18ap-8f, 0x1.53bcp-7f, 0x1.206112p-4f, 0x1.17e9fep-5f, 0x1.0ca08ep-8f, 0x1.9f5b36p-10f } },
    { 6, { 6, 3, 4, 7, 5, 8 }, { 0x1.9f5b36p-10f, 0x1.0ca08ep-8f, 0x1.206112p-4f, 0x1.17e9fep-5f, 0x1.53bcp-7f, 0x1.20f18ap-8f } },
    { 4, { 4, 7, 5, 8 }, { 0x1.1093dcp-4f, 0x1.05dae6p-5f, 0x1.2c3afap-6f, 0x1.0ca08ep-7f } },
    { 4, { 4, 7, 5, 8 }, { 0x1.d618fap-5f, 0x1.c25876p-6f, 0x1.c25876p-6f, 0x1.9f5b36p-7f } },
    { 4, { 4, 7, 5, 8 }, { 0x1.851d46p-5f, 0x1.723578p-6f, 0x1.3227eep-5f, 0x1.1fd098p-6f } },
    { 4, { 6, 3, 4, 7 }, { 0x1.8b0a3ap-6f, 0x1.f91638p-6f, 0x1.41ace6p-5f, 0x1.f91638p-6f } },
    { 4, { 6, 3, 4, 7 }, { 0x1.1fd098p-6f, 0x1.723578p-6f, 0x1.851d46p-5f, 0x1.3227eep-5f } },
    { 4, { 6, 3, 4, 7 }, { 0x1.7a1c14p-7f, 0x1.eafa6ep-7f, 0x1.c37968p-5f, 0x1.638934p-5f } },
    { 6, { 6, 3, 4, 7, 5, 8 }, { 0x1.a19d1ap-8f, 0x1.136638p-7f, 0x1.de900cp-5f, 0x1.7a1c14p-5f, 0x1.ace688p-9f, 0x1.3c082ep-9f } },
    { 6, { 6, 3, 4, 7, 5, 8 }, { 0x1.3c082ep-9f, 0x1.ace688p-9f, 0x1.de900cp-5f, 0x1.7a1c14p-5f, 0x1.136638p-7f, 0x1.a19d1ap-8f } },
    { 4, { 4, 7, 5, 8 }, { 0x1.c37968p-5f, 0x1.638934p-5f, 0x1.eafa6ep-7f, 0x1.7a1c14p-7f } },
    { 4, { 4, 7, 5, 8 }, { 0x1.851d46p-5f, 0x1.3227eep-5f, 0x1.723578p-6f, 0x1.1fd098p-6f } },
    { 4, { 4, 7, 5, 8 }, { 0x1.41ace6p-5f, 0x1.f91638p-6f, 0x1.f91638p-6f, 0x1.8b0a3ap-6f } },
};

#define B2W16(v) ((int16_t)(v))

static int bink2f_smooth_pick(int n, int centre, int thr, int fallback)
{
    int d = FFABS(B2W16(centre - n));
    if (d == 0x8000)
        d = -0x8000;
    return thr > d ? n & 0x1FFF : fallback;
}

static void bink2f_smooth_select(const uint16_t nb[3][3], int thr, int v[9])
{
    int ctr = nb[1][1], c = ctr & 0x1FFF;
    v[4] = c;
    v[3] = bink2f_smooth_pick(nb[1][0], ctr, thr, c);
    v[5] = bink2f_smooth_pick(nb[1][2], ctr, thr, c);
    v[1] = bink2f_smooth_pick(nb[0][1], ctr, thr, c);
    v[7] = bink2f_smooth_pick(nb[2][1], ctr, thr, c);
    v[0] = bink2f_smooth_pick(nb[0][0], ctr, thr, v[3]);
    v[2] = bink2f_smooth_pick(nb[0][2], ctr, thr, v[5]);
    v[6] = bink2f_smooth_pick(nb[2][0], ctr, thr, v[3]);
    v[8] = bink2f_smooth_pick(nb[2][2], ctr, thr, v[5]);
}

static void bink2f_dc_smooth_block(uint8_t *dst, int stride, const uint16_t *info,
                                   int info_stride, int bx, int by, int bw, int bh,
                                   int thr)
{
    uint16_t g[3][3] = { 0 };
    int v[9];

    for (int dy = -1; dy <= 1; dy++) {
        for (int dx = -1; dx <= 1; dx++) {
            g[dy + 1][dx + 1] = -1;
            if (bx + dx >= 0 && bx + dx < bw && by + dy >= 0 && by + dy < bh) {
                const uint16_t n = info[dy * info_stride + dx];

                g[dy + 1][dx + 1] = n;
            }
        }
    }

    bink2f_smooth_select(g, thr, v);

    for (int i = 0; i < 64; i++) {
        float acc = v[bink2f_smooth_taps[i].idx[0]] * bink2f_smooth_taps[i].w[0];
        for (int k = 1; k < bink2f_smooth_taps[i].n; k++) {
            float t = v[bink2f_smooth_taps[i].idx[k]] * bink2f_smooth_taps[i].w[k];
            acc += t;
        }
        acc += 0.49999991f;
        dst[(i >> 3) * stride + (i & 7)] = av_clip_uint8((int)acc);
    }
}

/* In-loop filter, run on the whole frame after all slices: smoothing of flat
 * intra blocks, then vertical and horizontal 8x8 block edges. The result is
 * both the output and the reference for the next frame. */
static void bink2_loop_filter(Bink2Context *c, AVFrame *frame, int has_alpha)
{
    const int thr = (c->frame_flags & 0xFF) * 8;

    for (int comp = 0; comp < 3 + has_alpha; comp++) {
        const int plane = (comp == 1 || comp == 2) ? 3 - comp : comp;
        const int shift = (comp == 1 || comp == 2);
        const int bw = (c->avctx->coded_width  >> shift) >> 3;
        const int bh = (c->avctx->coded_height >> shift) >> 3;
        const uint16_t *info = c->block_info[comp];
        const int info_stride = c->block_info_stride[comp];
        uint8_t *data = frame->data[plane];
        const int stride = frame->linesize[plane];

        for (int by = 0; by < bh; by++) {
            for (int bx = 0; bx < bw; bx++) {
                const uint16_t *bi = info + by * info_stride + bx;

                if ((*bi & 0xE000) == 0xE000) {
                    if (c->frame_flags & 0x2000) {
                        bink2g_dc_smooth_block(data + by * 8 * stride + bx * 8, stride,
                                               bi, info_stride, bx, by, bw, bh, thr);
                    } else {
                        bink2f_dc_smooth_block(data + by * 8 * stride + bx * 8, stride,
                                               bi, info_stride, bx, by, bw, bh, thr);
                    }
                }
            }
        }

        /* RAD smooths flat alpha blocks but never filters alpha block edges. */
        if (comp == 3)
            continue;
        if (!(c->frame_flags & 0x4000))
            bink2g_filter_edges(c, data, stride, comp, 1);
        if (!(c->frame_flags & 0x8000))
            bink2g_filter_edges(c, data, stride, comp, 0);
    }
}

static int bink2g_decode_slice(Bink2Context *c,
                               uint8_t *dst[4], int stride[4],
                               uint8_t *src[4], int sstride[4],
                               int is_kf, int start, int end)
{
    const int has_alpha = c->has_alpha && !(c->frame_flags & 0x80000);
    GetBitContext *gb = &c->gb;
    const int w = c->avctx->width;
    const int h = c->avctx->height;
    /* RAD's reference frames are the width rounded up to 32 (whole
     * macroblocks) and the height rounded up to 16 */
    const int ref_w = FFALIGN(w, 32);
    const int ref_h = FFALIGN(h, 16);
    int ret = 0, dq, flags;

    if (c->has_alpha && !has_alpha) {
        const uint8_t alpha = c->frame_flags >> 24;

        for (int y = 0; y < end-start; y++)
            memset(dst[3] + y * stride[3], alpha, w);
    }

    memset(c->prev_q, 0, ((w + 31) / 32) * sizeof(*c->prev_q));
    memset(c->prev_mv, 0, ((w + 31) / 32) * sizeof(*c->prev_mv));

    for (int y = start; y < end; y += 32) {
        int types_lru[4] = { MOTION_BLOCK, RESIDUE_BLOCK, SKIP_BLOCK, INTRA_BLOCK };
        unsigned y_cbp_intra = 0, u_cbp_intra = 0, v_cbp_intra = 0, a_cbp_intra = 0;
        unsigned y_cbp_inter = 0, u_cbp_inter = 0, v_cbp_inter = 0, a_cbp_inter = 0;

        memset(c->current_q, 0, ((w + 31) / 32) * sizeof(*c->current_q));
        memset(c->current_mv, 0, ((w + 31) / 32) * sizeof(*c->current_mv));

        for (int x = 0; x < w; x += 32) {
            int type = is_kf ? INTRA_BLOCK : bink2g_get_type(gb, types_lru);
            int8_t *intra_q = &c->current_q[x / 32].intra_q;
            int8_t *inter_q = &c->current_q[x / 32].inter_q;
            MVectors mv = { 0 };

            c->mb_pos = x / 32;
            c->mb_y = y / 32;
            c->current_idc[c->mb_pos].block_type = type;
            flags = 0;
            if (y == start)
                flags |= 0x80;
            if (!x)
                flags |= 0x20;
            if (x & 63)
                flags |= 0x200;
            if (x + 32 < w)
                flags |= 0x40;
            switch (type) {
            case INTRA_BLOCK:
                bink2g_predict_mv(c, x, y, flags, mv);
                ret = update_inter_q(c, inter_q, 0, flags);
                if (ret < 0)
                    return ret;
                dq = bink2g_decode_dq(gb);
                ret = update_intra_q(c, intra_q, dq, flags);
                if (ret < 0)
                    return ret;
                c->comp = 0;
                ret = bink2g_decode_intra_luma(c, gb, c->iblock, &y_cbp_intra, *intra_q, &c->dsp,
                                               dst[0] + x, stride[0], flags);
                if (ret < 0)
                    goto fail;
                c->comp = 1;
                ret = bink2g_decode_intra_chroma(c, gb, c->iblock, &u_cbp_intra, *intra_q, &c->dsp,
                                                 dst[2] + x/2, stride[2], flags);
                if (ret < 0)
                    goto fail;
                c->comp = 2;
                ret = bink2g_decode_intra_chroma(c, gb, c->iblock, &v_cbp_intra, *intra_q, &c->dsp,
                                                 dst[1] + x/2, stride[1], flags);
                if (ret < 0)
                    goto fail;
                if (has_alpha) {
                    c->comp = 3;
                    ret = bink2g_decode_intra_luma(c, gb, c->iblock, &a_cbp_intra, *intra_q, &c->dsp,
                                                   dst[3] + x, stride[3], flags);
                    if (ret < 0)
                        goto fail;
                }
                break;
            case SKIP_BLOCK:
                ret = update_intra_q(c, intra_q, 0, flags);
                if (ret < 0)
                    return ret;
                ret = update_inter_q(c, inter_q, 0, flags);
                if (ret < 0)
                    return ret;
                if (y + 32 > ref_h) {
                    /* zero motion, clamped into the reference like MC does */
                    bink2g_mcompensate_luma(c, x, y, dst[0], stride[0],
                                            src[0], sstride[0], ref_w, ref_h);
                    bink2g_mcompensate_chroma(c, x/2, y/2, dst[2], stride[2],
                                              src[2], sstride[2], ref_w/2, ref_h/2);
                    bink2g_mcompensate_chroma(c, x/2, y/2, dst[1], stride[1],
                                              src[1], sstride[1], ref_w/2, ref_h/2);
                    if (has_alpha)
                        bink2g_mcompensate_luma(c, x, y, dst[3], stride[3],
                                                src[3], sstride[3], ref_w, ref_h);
                    break;
                }
                copy_block16(dst[0] + x, src[0] + x + sstride[0] * y,
                             stride[0], sstride[0], 32);
                copy_block16(dst[0] + x + 16, src[0] + x + 16 + sstride[0] * y,
                             stride[0], sstride[0], 32);
                copy_block16(dst[1] + (x/2), src[1] + (x/2) + sstride[1] * (y/2),
                             stride[1], sstride[1], 16);
                copy_block16(dst[2] + (x/2), src[2] + (x/2) + sstride[2] * (y/2),
                             stride[2], sstride[2], 16);
                if (has_alpha) {
                    copy_block16(dst[3] + x, src[3] + x + sstride[3] * y,
                                 stride[3], sstride[3], 32);
                    copy_block16(dst[3] + x + 16, src[3] + x + 16 + sstride[3] * y,
                                 stride[3], sstride[3], 32);
                }
                break;
            case MOTION_BLOCK:
                ret = update_intra_q(c, intra_q, 0, flags);
                if (ret < 0)
                    return ret;
                ret = update_inter_q(c, inter_q, 0, flags);
                if (ret < 0)
                    return ret;
                ret = bink2g_decode_mv(c, gb, x, y, &mv);
                if (ret < 0)
                    goto fail;
                bink2g_predict_mv(c, x, y, flags, mv);
                c->comp = 0;
                ret = bink2g_mcompensate_luma(c, x, y,
                                              dst[0], stride[0],
                                              src[0], sstride[0],
                                              ref_w, ref_h);
                if (ret < 0)
                    goto fail;
                c->comp = 1;
                ret = bink2g_mcompensate_chroma(c, x/2, y/2,
                                                dst[2], stride[2],
                                                src[2], sstride[2],
                                                ref_w/2, ref_h/2);
                if (ret < 0)
                    goto fail;
                c->comp = 2;
                ret = bink2g_mcompensate_chroma(c, x/2, y/2,
                                                dst[1], stride[1],
                                                src[1], sstride[1],
                                                ref_w/2, ref_h/2);
                if (ret < 0)
                    goto fail;
                if (has_alpha) {
                    c->comp = 3;
                    ret = bink2g_mcompensate_luma(c, x, y,
                                                  dst[3], stride[3],
                                                  src[3], sstride[3],
                                                  ref_w, ref_h);
                    if (ret < 0)
                        goto fail;
                }
                break;
            case RESIDUE_BLOCK:
                ret = update_intra_q(c, intra_q, 0, flags);
                if (ret < 0)
                    return ret;
                ret = bink2g_decode_mv(c, gb, x, y, &mv);
                if (ret < 0)
                    goto fail;
                bink2g_predict_mv(c, x, y, flags, mv);
                dq = bink2g_decode_dq(gb);
                ret = update_inter_q(c, inter_q, dq, flags);
                if (ret < 0)
                    return ret;
                c->comp = 0;
                ret = bink2g_mcompensate_luma(c, x, y,
                                              dst[0], stride[0],
                                              src[0], sstride[0],
                                              ref_w, ref_h);
                if (ret < 0)
                    goto fail;
                c->comp = 1;
                ret = bink2g_mcompensate_chroma(c, x/2, y/2,
                                                dst[2], stride[2],
                                                src[2], sstride[2],
                                                ref_w/2, ref_h/2);
                if (ret < 0)
                    goto fail;
                c->comp = 2;
                ret = bink2g_mcompensate_chroma(c, x/2, y/2,
                                                dst[1], stride[1],
                                                src[1], sstride[1],
                                                ref_w/2, ref_h/2);
                if (ret < 0)
                    goto fail;
                if (has_alpha) {
                    c->comp = 3;
                    ret = bink2g_mcompensate_luma(c, x, y,
                                                  dst[3], stride[3],
                                                  src[3], sstride[3],
                                                  ref_w, ref_h);
                    if (ret < 0)
                        goto fail;
                }
                c->comp = 0;
                ret = bink2g_decode_inter_luma(c, gb, c->iblock, &y_cbp_inter, *inter_q, &c->dsp,
                                               dst[0] + x, stride[0], flags);
                if (ret < 0)
                    goto fail;
                if (get_bits1(gb)) {
                    c->comp = 1;
                    ret = bink2g_decode_inter_chroma(c, gb, c->iblock, &u_cbp_inter, *inter_q, &c->dsp,
                                                     dst[2] + x/2, stride[2], flags);
                    if (ret < 0)
                        goto fail;
                    c->comp = 2;
                    ret = bink2g_decode_inter_chroma(c, gb, c->iblock, &v_cbp_inter, *inter_q, &c->dsp,
                                                     dst[1] + x/2, stride[1], flags);
                    if (ret < 0)
                        goto fail;
                } else {
                    u_cbp_inter = 0;
                    v_cbp_inter = 0;
                }
                if (has_alpha) {
                    c->comp = 3;
                    ret = bink2g_decode_inter_luma(c, gb, c->iblock, &a_cbp_inter, *inter_q, &c->dsp,
                                                   dst[3] + x, stride[3], flags);
                    if (ret < 0)
                        goto fail;
                }
                break;
            default:
                return AVERROR_INVALIDDATA;
            }

            bink2g_store_mb_info(c, type);

            if (c->current_idc[c->mb_pos].block_type != INTRA_BLOCK) {
                bink2g_average_luma  (c, x, 0, dst[0], stride[0], c->current_idc[c->mb_pos].dc[0]);
                bink2g_average_chroma(c, x/2, 0, dst[2], stride[2], c->current_idc[c->mb_pos].dc[1]);
                bink2g_average_chroma(c, x/2, 0, dst[1], stride[1], c->current_idc[c->mb_pos].dc[2]);
                if (has_alpha)
                    bink2g_average_luma(c, x, 0, dst[3], stride[3], c->current_idc[c->mb_pos].dc[3]);
            }
        }

        dst[0] += stride[0] * 32;
        dst[1] += stride[1] * 16;
        dst[2] += stride[2] * 16;
        dst[3] += stride[3] * 32;

        FFSWAP(MVPredict *, c->current_mv, c->prev_mv);
        FFSWAP(QuantPredict *, c->current_q, c->prev_q);
        FFSWAP(DCIPredict *, c->current_idc, c->prev_idc);
    }
fail:

    return ret;
}

#endif /* AVCODEC_BINK2G_H */
