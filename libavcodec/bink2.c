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

#define CACHED_BITSTREAM_READER !ARCH_X86_32

#include "libavutil/avassert.h"
#include "libavutil/attributes.h"
#include "libavutil/imgutils.h"
#include "libavutil/internal.h"
#include "libavutil/mem.h"
#include "libavutil/thread.h"

#include "avcodec.h"
#include "blockdsp.h"
#include "codec_internal.h"
#include "copy_block.h"
#include "decode.h"
#include "idctdsp.h"
#include "internal.h"
#include "mathops.h"

#define BITSTREAM_READER_LE
#include "get_bits.h"
#include "unary.h"
#include "bink2.h"

#include "bink2f.h"
#include "bink2g.h"

static void bink2_set_flags(uint8_t *dst, int pos, int n, int flag)
{
    for (int i = pos; i < pos + n; i++) {
        if (flag)
            dst[i >> 3] |=   1 << (i & 7);
        else
            dst[i >> 3] &= ~(1 << (i & 7));
    }
}

/* Read a list of size flags, one bit each from bit 0 of dst on. */
static void bink2_get_block_flags(GetBitContext *gb, int size, uint8_t *dst)
{
    int pos = 0, left = size, toggle = 0, flag = 0;

    if (get_bits1(gb) == 0) {
        for (int j = 0; j < size; j++)
            bink2_set_flags(dst, j, 1, get_bits1(gb));
        return;
    }

    while (left > 0) {
        if (get_bits1(gb) == 0) {
            const int n = FFMIN(left, 5);

            flag = toggle ? !flag : get_bits1(gb);
            toggle = 0;
            bink2_set_flags(dst, pos, 1, flag);
            for (int j = 1; j < n; j++)
                bink2_set_flags(dst, pos + j, 1, get_bits1(gb));
            pos  += n;
            left -= n;
        } else {
            const int bits = left < 4 ? 2 : left < 16 ? 4 : 5;
            int run;

            if (toggle) {
                flag = !flag;
                run  = bits + 1;
            } else {
                flag = get_bits1(gb);
                run  = bits + 2;
            }
            run    = FFMIN(run, left);
            left  -= run;
            toggle = 0;
            if (left > 0) {
                const int extra = get_bits(gb, bits);

                toggle = extra != (1 << bits) - 1;
                run   += FFMIN(extra, left);
                left  -= FFMIN(extra, left);
            }
            bink2_set_flags(dst, pos, run, flag);
            pos += run;
        }
    }
}

static int bink2_decode_slice(AVCodecContext *avctx, void *arg, int jobnr, int threadnr)
{
    Bink2Context * const c = avctx->priv_data;
    const Bink2SliceJob *job = arg;
    Bink2Context * const s = &c->slice[jobnr];
    GetBitContext *gb = &s->gb;
    const int start = jobnr ? c->slice_height[jobnr - 1] : 0;
    const int end   = c->slice_height[jobnr];
    uint8_t *dst[5], *src[5];
    int stride[5], sstride[5];
    int ret, left;

    for (int i = 0; i < 4; i++) {
        const int shift = (i == 1 || i == 2);
        const int p     = shift && c->swap_uv ? 3 - i : i;

        src[i]     = c->last->data[p];
        sstride[i] = c->last->linesize[p];
        stride[i]  = job->frame->linesize[p];
        dst[i]     = job->frame->data[p] ? job->frame->data[p] + (start >> shift) * (ptrdiff_t)stride[i] : NULL;
    }
    stride[4] = sstride[4] = c->plane5_stride;
    dst[4]    = c->has_plane5 ? c->plane5[c->plane5_cur] + start * (ptrdiff_t)stride[4] : NULL;
    src[4]    = c->plane5[!c->plane5_cur];

    s->frame_flags = c->frame_flags;
    if ((ret = init_get_bits8(gb, job->pkt->data, job->pkt->size)) < 0)
        return ret;
    skip_bits_long(gb, job->start[jobnr]);

    if (c->version <= 'f')
        ret = bink2f_decode_slice(s, dst, stride, src, sstride, job->is_kf, start, end);
    else
        ret = bink2g_decode_slice(s, dst, stride, src, sstride, job->is_kf, start, end);
    if (ret < 0)
        return ret;

    align_get_bits(gb);
    left = 8 * ((int)job->end[jobnr] - (get_bits_count(gb) >> 3));
    if (left < 0)
        av_log(avctx, AV_LOG_WARNING, "slice %d: overread\n", jobnr);
    if (left > 24)
        av_log(avctx, AV_LOG_WARNING, "slice %d: underread %d\n", jobnr, left);

    return 0;
}

static int bink2_decode_frame(AVCodecContext *avctx, AVFrame *frame,
                              int *got_frame, AVPacket *pkt)
{
    Bink2Context * const c = avctx->priv_data;
    GetBitContext *gb = &c->gb;
    Bink2SliceJob job = { .frame = frame, .pkt = pkt };
    int rets[BINK2_MAX_SLICES] = { 0 };
    int is_kf = !!(pkt->flags & AV_PKT_FLAG_KEY);
    int height_a;
    int ret;

    if ((ret = ff_get_buffer(avctx, frame, AV_GET_BUFFER_FLAG_REF)) < 0)
        return ret;

    if (!is_kf && (!c->last->data[0] || !c->last->data[1] || !c->last->data[2]))
        return AVERROR_INVALIDDATA;

    if (pkt->size < 4)
        return AVERROR_INVALIDDATA;
    c->frame_flags = AV_RL32(pkt->data);
    av_log(avctx, AV_LOG_DEBUG, "frame flags %X\n", c->frame_flags);

    if ((ret = init_get_bits8(gb, pkt->data, pkt->size)) < 0)
        return ret;

    height_a = (avctx->height + 31) & 0xFFFFFFE0;
    if (c->version <= 'f') {
        c->num_slices = 2;
        c->slice_height[0] = (avctx->height / 2 + 16) & 0xFFFFFFE0;
    } else if (c->version == 'g') {
        if (height_a < 128) {
            c->num_slices = 1;
        } else {
            c->num_slices = 2;
            /* not the same rounding as 'f': for heights of 64n + 32 the
             * first slice is 32n rows, not 32n + 32 */
            c->slice_height[0] = ((avctx->height + 31) / 2) & 0xFFFFFFE0;
        }
    } else {
        int start, end;

        c->num_slices = kb2h_num_slices[c->flags & 3];
        start = 0;
        end = height_a + 32 * c->num_slices - 1;
        for (int i = 0; i < c->num_slices - 1; i++) {
            start += ((end - start) / (c->num_slices - i)) & 0xFFFFFFE0;
            end -= 32;
            c->slice_height[i] = start;
        }
    }
    c->slice_height[c->num_slices - 1] = height_a;

    if (pkt->size < 4 * c->num_slices)
        return AVERROR_INVALIDDATA;

    skip_bits_long(gb, 32 + 32 * (c->num_slices - 1));

    if (c->frame_flags & 0x10000) {
        if (!(c->frame_flags & 0x8000))
            bink2_get_block_flags(gb, (((avctx->height + 15) & ~15) >> 3) - 1, c->row_cbp);
        else
            memset(c->row_cbp, 0, c->row_cbp_size);

        if (!(c->frame_flags & 0x4000))
            bink2_get_block_flags(gb, (avctx->coded_width >> 3) - 1, c->col_cbp);
        else
            memset(c->col_cbp, 0, c->col_cbp_size);
    } else {
        memset(c->row_cbp, 0, c->row_cbp_size);
        memset(c->col_cbp, 0, c->col_cbp_size);
    }

    job.is_kf    = is_kf;
    job.start[0] = get_bits_count(gb);
    for (int i = 0; i < c->num_slices; i++) {
        job.end[i] = i == c->num_slices - 1 ? pkt->size : AV_RL32(pkt->data + 4 + i * 4);
        if (job.end[i] > pkt->size || job.end[i] < (i ? job.end[i - 1] : job.start[0] >> 3))
            return AVERROR_INVALIDDATA;
        if (i < c->num_slices - 1)
            job.start[i + 1] = 8 * job.end[i];
    }

    avctx->execute2(avctx, bink2_decode_slice, &job, rets, c->num_slices);
    for (int i = 0; i < c->num_slices; i++)
        if (rets[i] < 0)
            return rets[i];

    if (c->version >= 'f')
        bink2_loop_filter(c, frame, c->has_alpha && !(c->frame_flags & 0x80000));

    if (is_kf)
        frame->flags |= AV_FRAME_FLAG_KEY;
    else
        frame->flags &= ~AV_FRAME_FLAG_KEY;
    frame->pict_type = is_kf ? AV_PICTURE_TYPE_I : AV_PICTURE_TYPE_P;

    if ((ret = av_frame_replace(c->last, frame)) < 0)
        return ret;
    if (c->has_plane5)
        c->plane5_cur = !c->plane5_cur;

    *got_frame = 1;

    /* always report that the buffer was completely consumed */
    return pkt->size;
}

#define INIT_VLC_STATIC_LE(vlc, nb_bits, nb_codes,                 \
                           bits, bits_wrap, bits_size,             \
                           codes, codes_wrap, codes_size,          \
                           symbols, symbols_wrap, symbols_size,    \
                           static_size)                            \
    do {                                                           \
        static VLCElem table[static_size];                         \
        (vlc)->table           = table;                            \
        (vlc)->table_allocated = static_size;                      \
        ff_vlc_init_sparse(vlc, nb_bits, nb_codes,                 \
                           bits, bits_wrap, bits_size,             \
                           codes, codes_wrap, codes_size,          \
                           symbols, symbols_wrap, symbols_size,    \
                           VLC_INIT_LE | VLC_INIT_USE_STATIC);     \
    } while (0)

static av_cold void bink2_init_vlcs(void)
{
    INIT_VLC_STATIC_LE(&bink2f_quant_vlc, 9, FF_ARRAY_ELEMS(bink2f_quant_codes),
                       bink2f_quant_bits, 1, 1, bink2f_quant_codes, 1, 1, NULL, 0, 0, 512);
    INIT_VLC_STATIC_LE(&bink2f_ac_val0_vlc, 9, FF_ARRAY_ELEMS(bink2f_ac_val_bits[0]),
                       bink2f_ac_val_bits[0], 1, 1, bink2f_ac_val_codes[0], 2, 2, NULL, 0, 0, 512);
    INIT_VLC_STATIC_LE(&bink2f_ac_val1_vlc, 9, FF_ARRAY_ELEMS(bink2f_ac_val_bits[1]),
                       bink2f_ac_val_bits[1], 1, 1, bink2f_ac_val_codes[1], 2, 2, NULL, 0, 0, 512);
    INIT_VLC_STATIC_LE(&bink2f_ac_skip0_vlc, 9, FF_ARRAY_ELEMS(bink2f_ac_skip_bits[0]),
                       bink2f_ac_skip_bits[0], 1, 1, bink2f_ac_skip_codes[0], 2, 2, NULL, 0, 0, 512);
    INIT_VLC_STATIC_LE(&bink2f_ac_skip1_vlc, 9, FF_ARRAY_ELEMS(bink2f_ac_skip_bits[1]),
                       bink2f_ac_skip_bits[1], 1, 1, bink2f_ac_skip_codes[1], 2, 2, NULL, 0, 0, 512);

    INIT_VLC_STATIC_LE(&bink2g_ac_skip0_vlc, 9, FF_ARRAY_ELEMS(bink2g_ac_skip_bits[0]),
                       bink2g_ac_skip_bits[0], 1, 1, bink2g_ac_skip_codes[0], 2, 2, NULL, 0, 0, 512);
    INIT_VLC_STATIC_LE(&bink2g_ac_skip1_vlc, 9, FF_ARRAY_ELEMS(bink2g_ac_skip_bits[1]),
                       bink2g_ac_skip_bits[1], 1, 1, bink2g_ac_skip_codes[1], 2, 2, NULL, 0, 0, 512);
    INIT_VLC_STATIC_LE(&bink2g_mv_vlc, 9, FF_ARRAY_ELEMS(bink2g_mv_bits),
                       bink2g_mv_bits, 1, 1, bink2g_mv_codes, 1, 1, NULL, 0, 0, 512);
}

static av_cold int bink2_decode_init(AVCodecContext *avctx)
{
    static AVOnce init_static_once = AV_ONCE_INIT;
    Bink2Context * const c = avctx->priv_data;
    int ret, w, h;

    w = avctx->width;
    h = avctx->height;
    ret = ff_set_dimensions(avctx, FFALIGN(w, 32), FFALIGN(h, 32));
    if (ret < 0)
        return ret;
    avctx->width  = w;
    avctx->height = h;

    c->version = avctx->codec_tag >> 24;
    if (avctx->extradata_size < 4) {
        av_log(avctx, AV_LOG_ERROR, "Extradata missing or too short\n");
        return AVERROR_INVALIDDATA;
    }
    c->flags = AV_RL32(avctx->extradata);
    av_log(avctx, AV_LOG_DEBUG, "flags: 0x%X\n", c->flags);
    c->has_alpha = c->flags & BINK_FLAG_ALPHA;
    c->has_plane5 = (c->flags & BINK_FLAG_PLANE5) && c->version >= 'g';
    if (c->has_plane5) {
        /* These files carry PQ-coded ICtCp, full range, with the two chroma
         * planes in the other order. The chroma neutral is not 128 (about
         * 101/148 in the files seen); it is left to the application. */
        c->swap_uv             = 1;
        avctx->color_primaries = AVCOL_PRI_BT2020;
        avctx->color_trc       = AVCOL_TRC_SMPTE2084;
        avctx->colorspace      = AVCOL_SPC_ICTCP;
    }
    c->avctx = avctx;

    c->last = av_frame_alloc();
    if (!c->last)
        return AVERROR(ENOMEM);

    if ((ret = av_image_check_size(avctx->width, avctx->height, 0, avctx)) < 0)
        return ret;

    avctx->color_range = AVCOL_RANGE_JPEG;
    avctx->pix_fmt = c->has_alpha ? AV_PIX_FMT_YUVA420P : AV_PIX_FMT_YUV420P;

    ff_blockdsp_init(&c->dsp);

    c->col_cbp_size = (((avctx->width + 31) >> 3) + 7) >> 3;
    c->col_cbp = av_calloc(c->col_cbp_size, sizeof(*c->col_cbp));
    if (!c->col_cbp)
        return AVERROR(ENOMEM);

    c->row_cbp_size = (((avctx->height + 31) >> 3) + 7) >> 3;
    c->row_cbp = av_calloc(c->row_cbp_size, sizeof(*c->row_cbp));
    if (!c->row_cbp)
        return AVERROR(ENOMEM);

    for (int i = 0; i < 4 + c->has_plane5; i++) {
        const int shift = (i == 1 || i == 2) ? 4 : 3;

        c->block_info_stride[i] = avctx->coded_width >> shift;
        c->block_info[i] = av_calloc(c->block_info_stride[i] * (avctx->coded_height >> shift),
                                     sizeof(*c->block_info[i]));
        if (!c->block_info[i])
            return AVERROR(ENOMEM);
    }

    c->quad_mv_stride = avctx->coded_width >> 4;
    c->quad_mv = av_calloc(c->quad_mv_stride * (avctx->coded_height >> 4), sizeof(*c->quad_mv));
    if (!c->quad_mv)
        return AVERROR(ENOMEM);

    if (c->has_plane5) {
        /* like a luma plane of the reference: whole macroblocks plus a
         * margin for the motion compensation's reads around the edges */
        c->plane5_stride = avctx->coded_width + 64;
        for (int i = 0; i < 2; i++) {
            c->plane5_buf[i] = av_calloc(c->plane5_stride, avctx->coded_height + 64);
            if (!c->plane5_buf[i])
                return AVERROR(ENOMEM);
            c->plane5[i] = c->plane5_buf[i] + 32 * c->plane5_stride + 32;
        }
    }

    c->slice = av_calloc(BINK2_MAX_SLICES, sizeof(*c->slice));
    if (!c->slice)
        return AVERROR(ENOMEM);
    for (int i = 0; i < BINK2_MAX_SLICES; i++) {
        Bink2Context *s = &c->slice[i];
        const int mb_w = (avctx->width + 31) / 32;

        *s = *c;
        s->slice       = NULL;
        s->current_q   = av_calloc(mb_w, sizeof(*s->current_q));
        s->prev_q      = av_calloc(mb_w, sizeof(*s->prev_q));
        s->current_dc  = av_calloc(mb_w, sizeof(*s->current_dc));
        s->prev_dc     = av_calloc(mb_w, sizeof(*s->prev_dc));
        s->current_idc = av_calloc(mb_w, sizeof(*s->current_idc));
        s->prev_idc    = av_calloc(mb_w, sizeof(*s->prev_idc));
        s->current_mv  = av_calloc(mb_w, sizeof(*s->current_mv));
        s->prev_mv     = av_calloc(mb_w, sizeof(*s->prev_mv));
        if (!s->current_q || !s->prev_q || !s->current_dc || !s->prev_dc ||
            !s->current_idc || !s->prev_idc || !s->current_mv || !s->prev_mv)
            return AVERROR(ENOMEM);
    }

    ff_thread_once(&init_static_once, bink2_init_vlcs);

    return 0;
}

static void bink2_flush(AVCodecContext *avctx)
{
    Bink2Context *c = avctx->priv_data;

    av_frame_unref(c->last);
}

static av_cold int bink2_decode_end(AVCodecContext *avctx)
{
    Bink2Context * const c = avctx->priv_data;

    av_frame_free(&c->last);
    for (int i = 0; c->slice && i < BINK2_MAX_SLICES; i++) {
        Bink2Context *s = &c->slice[i];

        av_freep(&s->current_q);
        av_freep(&s->prev_q);
        av_freep(&s->current_dc);
        av_freep(&s->prev_dc);
        av_freep(&s->current_idc);
        av_freep(&s->prev_idc);
        av_freep(&s->current_mv);
        av_freep(&s->prev_mv);
    }
    av_freep(&c->slice);
    av_freep(&c->col_cbp);
    av_freep(&c->row_cbp);
    for (int i = 0; i < 5; i++)
        av_freep(&c->block_info[i]);
    av_freep(&c->plane5_buf[0]);
    av_freep(&c->plane5_buf[1]);
    av_freep(&c->quad_mv);

    return 0;
}

const FFCodec ff_bink2_decoder = {
    .p.name         = "binkvideo2",
    .p.long_name    = NULL_IF_CONFIG_SMALL("Bink video 2"),
    .p.type         = AVMEDIA_TYPE_VIDEO,
    .p.id           = AV_CODEC_ID_BINKVIDEO2,
    .priv_data_size = sizeof(Bink2Context),
    .init           = bink2_decode_init,
    .close          = bink2_decode_end,
    FF_CODEC_DECODE_CB(bink2_decode_frame),
    .flush          = bink2_flush,
    .p.capabilities = AV_CODEC_CAP_DR1 | AV_CODEC_CAP_SLICE_THREADS,
    .caps_internal  = FF_CODEC_CAP_INIT_CLEANUP,
};
