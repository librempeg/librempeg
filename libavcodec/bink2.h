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

#ifndef AVCODEC_BINK2_H
#define AVCODEC_BINK2_H

#include <stdint.h>

#include "libavutil/mem_internal.h"
#include "avcodec.h"
#include "blockdsp.h"
#include "copy_block.h"
#include "unary.h"
#include "get_bits.h"

static VLC bink2f_quant_vlc;
static VLC bink2f_ac_val0_vlc;
static VLC bink2f_ac_val1_vlc;
static VLC bink2f_ac_skip0_vlc;
static VLC bink2f_ac_skip1_vlc;
static VLC bink2g_ac_skip0_vlc;
static VLC bink2g_ac_skip1_vlc;
static VLC bink2g_mv_vlc;

static const uint8_t kb2h_num_slices[] = {
    2, 3, 4, 8,
};

static const uint8_t luma_repos[] = {
    0, 1, 4, 5, 2, 3, 6, 7, 8, 9, 12, 13, 10, 11, 14, 15,
};

static const uint8_t bink2_next_skips[] = {
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0,
};

#define NUM_AC_SKIPS 14
#define BINK2_MAX_SLICES 8
#define BINK2_FILTER_BANDS 8
#define BINK_FLAG_ALPHA 0x00100000
#define BINK_FLAG_PLANE5 0x00000004 ///< a fifth full-size plane, coded after alpha
#define LHFILTER(src)    ((((((src)[0]+(src)[1])*19)>> 1)-((src)[-1]+(src)[2  ])*2+(((src)[-2  ]+(src)[3  ])>>1)+8)>>4)
#define LVFILTER(src, i) ((((((src)[0]+(src)[i])*19)>> 1)-((src)[-i]+(src)[2*i])*2+(((src)[-2*i]+(src)[3*i])>>1)+8)>>4)

typedef struct QuantPredict {
    int8_t intra_q;
    int8_t inter_q;
} QuantPredict;

typedef struct DCPredict {
    float dc[4][16];
    int   block_type;
} DCPredict;

typedef struct DCIPredict {
    int dc[5][16];
    int block_type;
} DCIPredict;

typedef struct MVectors {
    int v[4][2];
    int nb_vectors;
} MVectors;

typedef struct MVPredict {
    MVectors mv;
} MVPredict;

/*
 * Decoder context
 */
typedef struct Bink2Context {
    AVCodecContext  *avctx;
    GetBitContext   gb;
    BlockDSPContext dsp;
    AVFrame         *last;
    int             version;              ///< internal Bink file version
    int             has_alpha;
    int             has_plane5;           ///< BINK_FLAG_PLANE5: decoded to keep in step, not output
    int             swap_uv;              ///< the two chroma planes are coded in the other order
    uint8_t         *plane5_buf[2];
    uint8_t         *plane5[2];           ///< this frame's and the last frame's fifth plane
    int             plane5_stride;
    int             plane5_cur;

    DECLARE_ALIGNED(16, float, block[4][64]);
    DECLARE_ALIGNED(16, int16_t, iblock[4][64]);

    QuantPredict    *current_q;
    QuantPredict    *prev_q;

    DCPredict       *current_dc;
    DCPredict       *prev_dc;

    DCIPredict      *current_idc;
    DCIPredict      *prev_idc;

    MVPredict       *current_mv;
    MVPredict       *prev_mv;

    int             col_cbp_size;
    int             row_cbp_size;

    uint8_t         *col_cbp;
    uint8_t         *row_cbp;

    int             num_slices;
    int             slice_height[8];

    uint16_t        *block_info[5];       ///< per 8x8 block (Y, U, V, A, plane 5): intra << 15 | AC class << 13 | DC
    int             block_info_stride[5];
    int16_t         (*quad_mv)[2];        ///< motion vector of each 16x16 luma quadrant
    int             quad_mv_stride;

    int             comp;
    int             mb_pos;
    int             mb_y;
    unsigned        flags;
    unsigned        frame_flags;

    /* A slice decodes with its own copy of this context: bit reader, blocks
     * and prediction rows. The maps above are shared, each slice writing its
     * own rows of them. */
    struct Bink2Context *slice;
} Bink2Context;

typedef struct Bink2SliceJob {
    AVFrame  *frame;
    uint32_t start[BINK2_MAX_SLICES];     ///< bit position in the packet
    uint32_t end[BINK2_MAX_SLICES];       ///< byte position in the packet
    const AVPacket *pkt;
    int      is_kf;
} Bink2SliceJob;

typedef struct Bink2FilterJob {
    AVFrame *frame;
    int     horizontal;                   ///< horizontal edges, else smoothing and vertical edges
} Bink2FilterJob;

/**
 * Bink2 video block types
 */
enum BlockTypes {
    INTRA_BLOCK = 0, ///< intra DCT block
    SKIP_BLOCK,      ///< skipped block
    MOTION_BLOCK,    ///< block is copied from previous frame with some offset
    RESIDUE_BLOCK,   ///< motion block with some difference added
};

#endif /* AVCODEC_BINK2_H */
