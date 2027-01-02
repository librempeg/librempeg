#ifndef AVCODEC_MPEG12DEC_STRUCT_H
#define AVCODEC_MPEG12DEC_STRUCT_H

#include "mpeg12dec_export.h"
#include "mpegvideo.h"
#include "get_bits.h"
#include "libavutil/mem_internal.h"

typedef struct Mpeg12SliceContext {
    MPVContext c;
    GetBitContext gb;

    int last_dc[3];                ///< last DC values

    DECLARE_ALIGNED_32(int16_t, block)[12][64];
} Mpeg12SliceContext;

int mpeg1_decode_block_inter(Mpeg12SliceContext *const s, int16_t *block, int n);
int mpeg2_decode_block_intra(Mpeg12SliceContext *const s, int16_t *block, int n);
int mpeg2_decode_block_non_intra(Mpeg12SliceContext *const s, int16_t *block, int n);

#endif /* AVCODEC_MPEG12DEC_EXPORT_H */
