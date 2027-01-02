/*
 * SquareSoft->SquareEnix PS2 FMV video+audio demuxer
 * Copyright (c) 2026 librempeg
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

#include "avio.h"
#include "libavutil/bswap.h"
#include "libavutil/channel_layout.h"
#include "libavutil/intreadwrite.h"
#include "libavutil/intfloat.h"
#include "libavutil/mem.h"
#include "avformat.h"
#include "avio_internal.h"
#include "demux.h"
#include "internal.h"
#include "libavcodec/mpeg12dec_export.h"
#include "libavcodec/packet_internal.h"

/*
 * todo list for this demuxer:
 *
 * 1. dat+sz file format can house B-picture IPU frame data,
 *    may require uploaded (as-is) I-picture IPU frame data to parse it correctly tho.
 *
 * 6. dat+sz file format can sometimes house compressed raw PCM16 data, and only that.
 *    said data may either be grouped with AC-3 data or stored stand-alone.
 *    (in which case the above two cases wrt. that AC-3 codec are expected to be handed out very similarly)
 *    this practice is only seen with FFX PS2 FMVs.
 *
 * 7. PS2 FMV format may come in dat+sz file pairs, or may be just standalone dat file.
 *    additionally, FFX PS2 ver, the game that uses the former pair format,
 *    do not call such files by name.
 *    said format also had latter standalone file format being revised over time.
 *    (v1->v2->v3)
 *
 * 8. check libavformat\demux.h and libavformat\avformat
 *    on how to fill this info over time.
 *
 * 9. a proper seek function, as well as actual seeking capabilities, if any.
 */

typedef struct SquarePS2FMVDATSZIPUContext
{
    unsigned long int frame_size;
    unsigned long int macroblocks;
    int x; // width
    int y; // height;
    int is_p_picture;
    int ipic_q_scale_code;
    int ppic_q_scale_code;
    int ivf_ascn_cfg;
    int idcp_cfg;
    int mp1_qscst_cfg;
} SquarePS2FMVDATSZIPUContext;

typedef struct SquarePS2FMVDATSZSoundContext {
    unsigned long int frame_size;
    int codec1_ima;
    int codec1_psxc;
    int codec1_pcm_s16le;
    int codec1_dd;
    int codec2_dd;
    int dual_codecs;
    int dual_tracks;
    int one_codec1_track;
    int one_codec2_track;
    int codec1_size;
    int codec2_size;
    int ac3_bin;
    int pcm16_is_compressed;
} SquarePS2FMVDATSZSoundContext;

typedef struct SquarePS2FMVDATSZDemuxContext {
    AVIOContext *dat;
    AVIOContext *sz;
    char *dat_fn;
    char *sz_fn;
    int twoquant_matrix;
    size_t intra_quant_matrix_offset;
    size_t non_intra_quant_matrix_offset;
    size_t frame_size_pos;
    SquarePS2FMVDATSZIPUContext ipu;
    SquarePS2FMVDATSZSoundContext snd;
    int stop_reading_iqtable;
    int new_packet;
    int incoming_packet;
    size_t pkt_size;
    size_t pkt_pos;
    int pkt_i;
    int ast_i;
    int ast_cfg_done;
    int ignore_frame_config;
    int ast_delimiter;
    int res_not_set;
    int processing_ast;
} SquarePS2FMVDATSZDemuxContext;

typedef struct SquarePS2FMVDemuxContext {
    int is_standalone_v1_dat;
    int dat_sz_is_dat;
    int dat_sz_is_sz;
    SquarePS2FMVDATSZDemuxContext dat_sz;
    int twoquant_matrix_exists;
    int twoquant_matrix_read;
    int lock_out_the_matrix_read;
    int video_stream_index;
    unsigned int block_frames;
    unsigned int block_size;
    int audio_streams;
    int audio_stream_index;
    int reopen_cap;
} SquarePS2FMVDemuxContext;

static int grab_basepath_from_url(const char *base_url, char **target)
{
    if (!base_url)
        return AVERROR_INVALIDDATA;

    int url_size = 0;
    const char *moving_url = base_url;
    while (1)
    {
        if (!(*moving_url))
            break;
        moving_url++;
        url_size++;
    }

    if (!url_size)
        return AVERROR_INVALIDDATA;

    int sym_pos = url_size-1;
    moving_url = base_url;
    while (sym_pos > 0)
    {
        if ((moving_url[sym_pos] == '\\')
            ||
            (moving_url[sym_pos] == '/'))
            break;
        sym_pos--;
    }
    sym_pos++;

    if (!(*target))
    {
        *target = av_malloc(sym_pos);

        if (!(*target))
            return AVERROR_INVALIDDATA;

        int fill_pos = 0;
        int read_pos = 0;
        char *fill_target = *target;
        while (fill_pos < sym_pos)
        {
            fill_target[fill_pos] = moving_url[read_pos];
            fill_pos++;
            read_pos++;
        }

        fill_target[fill_pos] = 0;
    }

    return 0;
}

static int grab_basename_from_url(const char *base_url, char **target)
{
    if (!base_url)
        return AVERROR_INVALIDDATA;

    int url_size = 0;
    const char *moving_url = base_url;
    while (1)
    {
        if (!(*moving_url))
            break;
        moving_url++;
        url_size++;
    }

    if (!url_size)
        return AVERROR_INVALIDDATA;

    int sym_pos = url_size-1;
    moving_url = base_url;
    while (sym_pos > 0)
    {
        if ((moving_url[sym_pos] == '\\')
            ||
            (moving_url[sym_pos] == '/'))
            break;
        sym_pos--;
    }
    sym_pos++;

    int bext_pos = sym_pos;
    while (bext_pos < url_size)
    {
        if (moving_url[bext_pos] == '.')
            break;
        bext_pos++;
    }

    if (!(*target))
    {
        int basename_size = bext_pos - sym_pos;
        *target = av_malloc(basename_size+1);

        if (!(*target))
            return AVERROR_INVALIDDATA;

        int fill_pos = 0;
        int read_pos = sym_pos;
        char *fill_target = *target;
        while (fill_pos < basename_size)
        {
            fill_target[fill_pos] = moving_url[read_pos];
            fill_pos++;
            read_pos++;
        }

        fill_target[fill_pos] = 0;
    }

    return 0;
}

static int append_this_string(char **string, char **append_target)
{
    if (!(*append_target))
        return AVERROR_INVALIDDATA;

    int append_size = 0;
    const char *append_data = *append_target;
    while (1)
    {
        if (!(*append_data))
            break;
        append_data++;
        append_size++;
    }

    if (!append_size)
        return AVERROR_INVALIDDATA;

    int append_start_pos = 0;
    if (!(*string))
    {
        *string = av_malloc(append_size+1);

        if (!(*string))
            return AVERROR_INVALIDDATA;

        int append_data_pos = 0;
        char *string_write_data = *string;
        append_data = *append_target;
        while (append_start_pos < append_size)
        {
            string_write_data[append_start_pos] = append_data[append_data_pos];
            append_start_pos++;
            append_data_pos++;
        }

        string_write_data[append_start_pos] = 0;
    }
    else
    {
        int string_size = 0;
        const char *string_data = *string;
        while (1)
        {
            if (!(*string_data))
                break;
            string_data++;
            string_size++;
        }

        if (!string_size)
            return AVERROR_INVALIDDATA;

        append_start_pos = string_size;
        string_size += append_size;

        char *string_new = av_realloc(*string, string_size+1);
        if (!(string_new))
            return AVERROR_INVALIDDATA;

        *string = string_new;
        int append_data_pos = 0;
        char *string_write_data = *string;
        append_data = *append_target;
        while (append_start_pos < string_size)
        {
            string_write_data[append_start_pos] = append_data[append_data_pos];
            append_start_pos++;
            append_data_pos++;
        }

        string_write_data[append_start_pos] = 0;
    }

    return 0;
}

static void erase_this_string(char **target)
{
    if ((*target))
        av_freep(target);
}

static int erase_from_string(char **string, char *erase_target)
{
    return 0;
}

static int convert_string_to_lowercase(char **string)
{
    return 0;
}

static int duplicate_this_string(char *target, char **result)
{
    if (!target)
        return AVERROR_INVALIDDATA;
    if (!result)
        return AVERROR_INVALIDDATA;

    int target_size = 0;
    const char *moving_char = target;
    while (1)
    {
        if (!(*moving_char))
            break;
        moving_char++;
        target_size++;
    }

    if (!(*result)) {
        *result = av_mallocz(target_size+1);

        if (!(*result))
            return AVERROR_INVALIDDATA;

        memcpy(*result, target, target_size);
    }

    return 0;
}

static int probe_try_standalone_v1_dat(const AVProbeData *p)
{
    int ret = 0;

    if (AV_RB32(p->buf) == 0)
        ret++;

    if (p->buf_size < 36)
        return 0;

    if (AV_RL16(p->buf + 4) != 0)
        ret++;

    if (AV_RL16(p->buf + 8) != 0)
        ret++;

    if (AV_RL16(p->buf + 12) != 0)
        ret++;

    if (AV_RL16(p->buf + 14) != 0)
        ret++;

    if (AV_RL32(p->buf + 16) == 0xffffffff)
        ret++;

    if (AV_RL32(p->buf + 20) == 0xffffffff)
        ret++;

    if (AV_RL32(p->buf + 24) == 0xffffffff)
        ret++;

    if (AV_RL32(p->buf + 28) == 0xffffffff)
        ret++;

    if (AV_RL32(p->buf + 32) == 0xffffffff)
        ret++;

    if (ret < 10)
        return 0;

    return ret;
}

static int probe_try_dat_sz_sz(const AVProbeData *p)
{
    int ret = 0;
    unsigned char im_byte, nim_byte;
    int intra_matrix = 0, non_intra_matrix = 0;
    int toc_pos = 0;
    signed long toc_4byte;
    int toc_not_empty = 0;

    // intra matrix (optional feature of sz format)
    for (int i = 0; i < 64; i++)
    {
        im_byte = AV_RB8(p->buf + i);
        switch (im_byte)
        {
            case 0x08:
            case 0x10:
            case 0x13:
            case 0x16:
            case 0x18:
            case 0x1a:
            case 0x1b:
            case 0x1d:
            case 0x20:
            case 0x22:
            case 0x23:
            case 0x25:
            case 0x26:
            case 0x28:
            case 0x2e:
            case 0x30:
            case 0x38:
            case 0x3a:
            case 0x45:
            case 0x53:
                intra_matrix++;
                break;
            default:
                break;
        }
    }

    if ((intra_matrix == 64) | (intra_matrix < 64))
        ret++;

    // non-intra matrix (optional feature of sz format)
    for (int i = 0; i < 64; i++)
    {
        nim_byte = AV_RB8(p->buf + 64 + i);
        switch (nim_byte)
        {
            case 0x10:
            case 0x11:
            case 0x12:
            case 0x13:
            case 0x14:
            case 0x15:
            case 0x16:
            case 0x17:
            case 0x18:
            case 0x19:
            case 0x1a:
            case 0x1b:
            case 0x1c:
            case 0x1e:
            case 0x1f:
            case 0x21:
                non_intra_matrix++;
                break;
            default:
                break;
        }
    }

    if ((non_intra_matrix == 64) | (non_intra_matrix < 64))
        ret++;

    if ((intra_matrix == 64) && (non_intra_matrix == 64))
        toc_pos = 128;

    while (toc_pos < p->buf_size) {
        toc_4byte = AV_RL32(p->buf + toc_pos);
        if (toc_4byte && (toc_4byte < 0x1e600))
            toc_not_empty++;
        else
            break;
        toc_pos += 4;
    }

    if (toc_not_empty)
        ret++;

    if (ret < 3)
        return 0;

    return ret;
}

static int probe_try_dat_sz_dat(const AVProbeData *p)
{
    int ret = 0;
    unsigned long int config1, config2;
    char cfg_b;

    if (AV_RL32(p->buf) < 0xe300)
        ret++;

    if (AV_RL32(p->buf + 4) < 0x510)
        ret++;

    config1 = AV_RB32(p->buf + 8);
    config2 = AV_RB32(p->buf + 12);

    cfg_b = (config1 >> 24) & 0xff;
    if (!cfg_b)
        ret++;

    cfg_b = (config1 >> 16) & 0xff;
    if ((cfg_b == 2) | (cfg_b == 3))
        ret++;

    cfg_b = (config1 >> 8) & 0xff;
    if ((cfg_b == 2) | (cfg_b == 3))
        ret++;

    cfg_b = config1 & 0xff;
    if ((cfg_b == 0x14) | (cfg_b == 0x28))
        ret++;

    cfg_b = (config2 >> 24) & 0xff;
    if ((cfg_b == 0x1c) | (cfg_b == 0x20))
        ret++;

    cfg_b = (config2 >> 16) & 0xff;
    if (!(cfg_b) | (cfg_b == 2))
        ret++;

    cfg_b = (config2 >> 8) & 0xff;
    if (!(cfg_b) | (cfg_b == 1))
        ret++;

    cfg_b = config2 & 0xff;
    if (!cfg_b)
        ret++;

    if (AV_RB32(p->buf + 16) >= 0xf1000000UL)
        ret++;

    if (ret < 11)
        return 0;

    return ret;
}

static int read_probe(const AVProbeData *p)
{
    if (!(probe_try_standalone_v1_dat(p))) {
        if (!(probe_try_dat_sz_dat(p))) {
            if (!(probe_try_dat_sz_sz(p))) {
                return 0;
            } else
                goto goto_score;
        }
        else
            goto goto_score;
    } else
        goto goto_score;

goto_score:
    return AVPROBE_SCORE_MAX;
}

static int header_try_standalone_v1_dat(AVFormatContext *s)
{
    SquarePS2FMVDemuxContext *ps2fmv = s->priv_data;
    AVIOContext *pb = s->pb;

    if (!avio_rl32(pb))
        ps2fmv->is_standalone_v1_dat++;
    if (avio_rl16(pb))
        ps2fmv->is_standalone_v1_dat++;
    avio_rl16(pb);
    if (avio_rl16(pb))
        ps2fmv->is_standalone_v1_dat++;
    avio_rl16(pb);
    if (avio_rl16(pb))
        ps2fmv->is_standalone_v1_dat++;
    if (avio_rl16(pb))
        ps2fmv->is_standalone_v1_dat++;
    if (avio_rl32(pb) == 0xffffffff)
        ps2fmv->is_standalone_v1_dat++;
    if (avio_rl32(pb) == 0xffffffff)
        ps2fmv->is_standalone_v1_dat++;
    if (avio_rl32(pb) == 0xffffffff)
        ps2fmv->is_standalone_v1_dat++;
    if (avio_rl32(pb) == 0xffffffff)
        ps2fmv->is_standalone_v1_dat++;
    if (avio_rl32(pb) == 0xffffffff)
        ps2fmv->is_standalone_v1_dat++;

    if (ps2fmv->is_standalone_v1_dat < 10)
        return 0;

    return 1;
}

static int header_try_dat_sz_sz(AVFormatContext *s)
{
    SquarePS2FMVDemuxContext *ps2fmv = s->priv_data;
    SquarePS2FMVDATSZDemuxContext *dat_sz = &ps2fmv->dat_sz;
    AVIOContext *pb = s->pb;
    unsigned char im_byte, nim_byte;
    int intra_matrix = 0, non_intra_matrix = 0;
    int toc_pos = 0;
    signed long toc_4byte;
    int toc_not_empty = 0;

    // intra matrix (optional feature of sz format)
    for (int i = 0; i < 64; i++)
    {
        im_byte = avio_r8(pb);
        switch (im_byte)
        {
            case 0x08:
            case 0x10:
            case 0x13:
            case 0x16:
            case 0x18:
            case 0x1a:
            case 0x1b:
            case 0x1d:
            case 0x20:
            case 0x22:
            case 0x23:
            case 0x25:
            case 0x26:
            case 0x28:
            case 0x2e:
            case 0x30:
            case 0x38:
            case 0x3a:
            case 0x45:
            case 0x53:
                intra_matrix++;
                break;
            default:
                break;
        }
    }

    if ((intra_matrix == 64) | (intra_matrix < 64))
        ps2fmv->dat_sz_is_sz++;

    // non-intra matrix (optional feature of sz format)
    for (int i = 0; i < 64; i++)
    {
        nim_byte = avio_r8(pb);
        switch (nim_byte)
        {
            case 0x10:
            case 0x11:
            case 0x12:
            case 0x13:
            case 0x14:
            case 0x15:
            case 0x16:
            case 0x17:
            case 0x18:
            case 0x19:
            case 0x1a:
            case 0x1b:
            case 0x1c:
            case 0x1e:
            case 0x1f:
            case 0x21:
                non_intra_matrix++;
                break;
            default:
                break;
        }
    }

    if ((non_intra_matrix == 64) | (non_intra_matrix < 64))
        ps2fmv->dat_sz_is_sz++;

    if ((intra_matrix == 64) && (non_intra_matrix == 64))
        toc_pos = 128;
    avio_seek(pb, toc_pos, SEEK_SET);

    while (toc_pos < pb->buffer_size) {
        toc_4byte = avio_rl32(pb);
        if (toc_4byte && (toc_4byte < 0x1e600))
            toc_not_empty++;
        else
            break;
        toc_pos += 4;
    }

    if (toc_not_empty)
        ps2fmv->dat_sz_is_sz++;

    if (ps2fmv->dat_sz_is_sz < 3)
        return 0;

    if ((intra_matrix == 64) && (non_intra_matrix == 64))
        dat_sz->twoquant_matrix = 1;

    return 1;
}

static int header_try_dat_sz_dat(AVFormatContext *s)
{
    SquarePS2FMVDemuxContext *ps2fmv = s->priv_data;
    AVIOContext *pb = s->pb;
    unsigned long int config1, config2;
    char cfg_b;

    if (avio_rl32(pb) < 0xe300)
        ps2fmv->dat_sz_is_dat++;

    if (avio_rl32(pb) < 0x510)
        ps2fmv->dat_sz_is_dat++;

    config1 = avio_rb32(pb);
    config2 = avio_rb32(pb);

    cfg_b = (config1 >> 24) & 0xff;
    if (!cfg_b)
        ps2fmv->dat_sz_is_dat++;

    cfg_b = (config1 >> 16) & 0xff;
    if ((cfg_b == 2) | (cfg_b == 3))
        ps2fmv->dat_sz_is_dat++;

    cfg_b = (config1 >> 8) & 0xff;
    if ((cfg_b == 2) | (cfg_b == 3))
        ps2fmv->dat_sz_is_dat++;

    cfg_b = config1 & 0xff;
    if ((cfg_b == 0x14) | (cfg_b == 0x28))
        ps2fmv->dat_sz_is_dat++;

    cfg_b = (config2 >> 24) & 0xff;
    if ((cfg_b == 0x1c) | (cfg_b == 0x20))
        ps2fmv->dat_sz_is_dat++;

    cfg_b = (config2 >> 16) & 0xff;
    if (!(cfg_b) | (cfg_b == 2))
        ps2fmv->dat_sz_is_dat++;

    cfg_b = (config2 >> 8) & 0xff;
    if (!(cfg_b) | (cfg_b == 1))
        ps2fmv->dat_sz_is_dat++;

    cfg_b = config2 & 0xff;
    if (!cfg_b)
        ps2fmv->dat_sz_is_dat++;

    if (avio_rb32(pb) >= 0xf1000000UL)
        ps2fmv->dat_sz_is_dat++;

    if (ps2fmv->dat_sz_is_dat < 11)
        return 0;

    return 1;
}

/* similar to ff_mpeg1_default_intra_matrix (from libavcodec/mpeg12data.[h/c]), although it doesn't looked zig-zagged */
static unsigned char datv1_intra_quant_matrix[64] = {
     8, 16, 16, 19, 16, 19, 22, 22,
    22, 22, 22, 22, 26, 24, 26, 27,
    27, 27, 26, 26, 26, 26, 27, 27,
    27, 29, 29, 29, 34, 34, 34, 29,
    29, 29, 27, 27, 29, 29, 32, 32,
    34, 34, 37, 38, 37, 35, 35, 34,
    35, 38, 38, 40, 40, 40, 48, 48,
    46, 46, 56, 56, 58, 69, 69, 83
};

/* 100% identical to ff_mpeg1_default_non_intra_matrix (from libavcodec/mpeg12data.[h/c]) */
static unsigned char datv1_nonintra_quant_matrix[64] = {
    16, 16, 16, 16, 16, 16, 16, 16,
    16, 16, 16, 16, 16, 16, 16, 16,
    16, 16, 16, 16, 16, 16, 16, 16,
    16, 16, 16, 16, 16, 16, 16, 16,
    16, 16, 16, 16, 16, 16, 16, 16,
    16, 16, 16, 16, 16, 16, 16, 16,
    16, 16, 16, 16, 16, 16, 16, 16,
    16, 16, 16, 16, 16, 16, 16, 16
};

#define IPU_EXTRADATA_SIZE 3 + (2 + 64) + (2 + 64) + 4 + 4
#define IPU_EXTRADATA_INTRA_QUANT_MATRIX_OFFSET 3
#define IPU_EXTRADATA_NONINTRA_QUANT_MATRIX_OFFSET 3 + (2 + 64)
#define IPU_EXTRADATA_MACROBLOCKS_OFFSET 3 + (2 + 64) + (2 + 64)
#define IPU_EXTRADATA_PREV_MACROBLOCKS_OFFSET 3 + (2 + 64) + (2 + 64) + 4

static int read_header(AVFormatContext *s)
{
    SquarePS2FMVDemuxContext *ps2fmv = s->priv_data;
    SquarePS2FMVDATSZDemuxContext *dat_sz = &ps2fmv->dat_sz;
    AVIOContext *pb = s->pb;
    AVStream *st = NULL;
    int64_t start_offset = 0;
    int32_t nb_frames;
    int16_t frame_h, frame_w;
    int ret;

    /* (todo) again, only the standalone v1 dat format is parsed here. */

    if (!(header_try_standalone_v1_dat(s))) {
        avio_seek(pb, 0, SEEK_SET);
        if (!(header_try_dat_sz_dat(s))) {
            avio_seek(pb, 0, SEEK_SET);
            if (!(header_try_dat_sz_sz(s))) {
                return AVERROR_INVALIDDATA;
            } else
                goto goto_parse;
        } else
            goto goto_parse;
    } else
        goto goto_parse;

goto_parse:
    avio_seek(pb, 0, SEEK_SET);

    if (ps2fmv->is_standalone_v1_dat == 10)
    {
        SquarePS2FMVDATSZIPUContext *ipu = &dat_sz->ipu;
        avio_skip(pb, 4);
        ipu->idcp_cfg = avio_r8(pb);
        avio_skip(pb, 3);
        nb_frames = avio_rl32(pb);
        frame_w = avio_rl16(pb);
        frame_h = avio_rl16(pb);

        if (nb_frames <= 0 || frame_w <= 0 || frame_h <= 0)
            return AVERROR_INVALIDDATA;

        start_offset = 36;

        st = avformat_new_stream(s, NULL);
        if (!st)
            return AVERROR(ENOMEM);

        st->codecpar->codec_type   = AVMEDIA_TYPE_VIDEO;
        st->codecpar->codec_id     = AV_CODEC_ID_IPU;
        st->codecpar->width        = frame_w;
        st->codecpar->height       = frame_h;
        st->start_time             = 0;
        st->duration               =
        st->nb_frames              = nb_frames;
        avpriv_set_pts_info(st, 64, 1, 25);
        ps2fmv->video_stream_index = st->index;
        ffstream(st)->need_parsing = AVSTREAM_PARSE_FULL_RAW;

        if ((ret = ff_alloc_extradata(st->codecpar, IPU_EXTRADATA_SIZE)) < 0)
            return ret;

        if (st->codecpar->extradata_size != IPU_EXTRADATA_SIZE)
            return AVERROR_INVALIDDATA;

        AV_WB8(st->codecpar->extradata, 1);
        AV_WB8(st->codecpar->extradata+1, 0);
        AV_WB8(st->codecpar->extradata+2, 1);
        AV_WB8(st->codecpar->extradata+(IPU_EXTRADATA_INTRA_QUANT_MATRIX_OFFSET+0), 1);
        AV_WB8(st->codecpar->extradata+(IPU_EXTRADATA_INTRA_QUANT_MATRIX_OFFSET+1), 0);
        AV_WB8(st->codecpar->extradata+(IPU_EXTRADATA_NONINTRA_QUANT_MATRIX_OFFSET+0), 1);
        AV_WB8(st->codecpar->extradata+(IPU_EXTRADATA_NONINTRA_QUANT_MATRIX_OFFSET+1), 0);

        for (int i = 0; i < 64; i++) {
            AV_WB8(st->codecpar->extradata+(IPU_EXTRADATA_INTRA_QUANT_MATRIX_OFFSET+2)+i, datv1_intra_quant_matrix[i]);
            AV_WB8(st->codecpar->extradata+(IPU_EXTRADATA_NONINTRA_QUANT_MATRIX_OFFSET+2)+i, datv1_nonintra_quant_matrix[i]);
        }

        avio_seek(pb, start_offset, SEEK_SET);
    } else if ((ps2fmv->dat_sz_is_sz == 3) | (ps2fmv->dat_sz_is_dat == 11)) {
        SquarePS2FMVDATSZDemuxContext *dat_sz = &ps2fmv->dat_sz;

        char *basepath = NULL;
        char *basename = NULL;
        char *pair_url = NULL;

        ret = grab_basepath_from_url(s->url, &basepath);
        if (ret < 0)
            return ret;

        ret = grab_basename_from_url(s->url, &basename);
        if (ret < 0)
            return ret;

        if (ps2fmv->dat_sz_is_dat == 11)
            dat_sz->dat = pb;
        else if (ps2fmv->dat_sz_is_sz == 3)
            dat_sz->sz = pb;

        ret = append_this_string(&pair_url, &basepath);
        if (ret < 0)
            return ret;

        ret = append_this_string(&pair_url, &basename);
        if (ret < 0)
            return ret;

        if (ps2fmv->dat_sz_is_dat == 11) {
            char *dot_sz = (char*)".SZ";
            ret = append_this_string(&pair_url, &dot_sz);
            if (ret < 0)
                return ret;

            if ((avio_open(&dat_sz->sz, pair_url, AVIO_FLAG_READ)) < 0) {
                erase_from_string(&pair_url, dot_sz);
                convert_string_to_lowercase(&dot_sz);

                ret = append_this_string(&pair_url, &dot_sz);
                if (ret < 0)
                    return ret;

                ret = avio_open(&dat_sz->sz, pair_url, AVIO_FLAG_READ);
                if (ret < 0)
                    return ret;
            }

            duplicate_this_string(s->url, &dat_sz->dat_fn);
            duplicate_this_string(pair_url, &dat_sz->sz_fn);
        } else if (ps2fmv->dat_sz_is_sz == 3) {
            char *dot_dat = (char*)".DAT";
            ret = append_this_string(&pair_url, &dot_dat);
            if (ret < 0)
                return ret;

            if ((avio_open(&dat_sz->dat, pair_url, AVIO_FLAG_READ)) < 0) {
                erase_from_string(&pair_url, dot_dat);
                convert_string_to_lowercase(&dot_dat);

                ret = append_this_string(&pair_url, &dot_dat);
                if (ret < 0)
                    return ret;

                ret = avio_open(&dat_sz->dat, pair_url, AVIO_FLAG_READ);
                if (ret < 0)
                    return ret;
            }

            duplicate_this_string(s->url, &dat_sz->sz_fn);
            duplicate_this_string(pair_url, &dat_sz->dat_fn);
        }

        erase_this_string(&basepath);
        erase_this_string(&basename);
        erase_this_string(&pair_url);

        avio_seek(dat_sz->sz, 0, SEEK_SET);
        avio_seek(dat_sz->dat, 0, SEEK_SET);

        ps2fmv->video_stream_index = -1;
        ps2fmv->audio_stream_index = -1;

        s->ctx_flags |= AVFMTCTX_NOHEADER;
    }

    return 0;
}

static int square_ps2fmv_set_iq_read_from_sz(SquarePS2FMVDemuxContext *ps2fmv)
{
    if (!ps2fmv)
        return -1;

    if (!ps2fmv->lock_out_the_matrix_read) {
        SquarePS2FMVDATSZDemuxContext *dat_sz = &ps2fmv->dat_sz;
        if (!dat_sz->sz)
            return -2;

        size_t sz_pos = avio_tell(dat_sz->sz);
        if ((sz_pos == 0) && !dat_sz->twoquant_matrix && !ps2fmv->twoquant_matrix_exists) {
            unsigned char im_byte, nim_byte;
            int intra_matrix = 0, non_intra_matrix = 0;
            int twoquant_matrix_candidate = 0;
            for (int i = 0; i < 64; i++)
            {
                im_byte = avio_r8(dat_sz->sz);
                switch (im_byte)
                {
                    case 0x08:
                    case 0x10:
                    case 0x13:
                    case 0x16:
                    case 0x18:
                    case 0x1a:
                    case 0x1b:
                    case 0x1d:
                    case 0x20:
                    case 0x22:
                    case 0x23:
                    case 0x25:
                    case 0x26:
                    case 0x28:
                    case 0x2e:
                    case 0x30:
                    case 0x38:
                    case 0x3a:
                    case 0x45:
                    case 0x53:
                        intra_matrix++;
                        break;
                    default:
                        break;
                }
            }

            if (intra_matrix == 64)
                twoquant_matrix_candidate++;

            for (int i = 0; i < 64; i++)
            {
                nim_byte = avio_r8(dat_sz->sz);
                switch (nim_byte)
                {
                    case 0x10:
                    case 0x11:
                    case 0x12:
                    case 0x13:
                    case 0x14:
                    case 0x15:
                    case 0x16:
                    case 0x17:
                    case 0x18:
                    case 0x19:
                    case 0x1a:
                    case 0x1b:
                    case 0x1c:
                    case 0x1e:
                    case 0x1f:
                    case 0x21:
                        non_intra_matrix++;
                        break;
                    default:
                        break;
                }
            }

            if (non_intra_matrix == 64)
                twoquant_matrix_candidate++;

            if (twoquant_matrix_candidate == 2) {
                dat_sz->intra_quant_matrix_offset = 0;
                dat_sz->non_intra_quant_matrix_offset = 64;
                dat_sz->frame_size_pos = 128;
                dat_sz->twoquant_matrix = 1;
                ps2fmv->twoquant_matrix_exists = 1;
            } else {
                avio_seek(dat_sz->sz, 0, SEEK_SET);
            }
            ps2fmv->lock_out_the_matrix_read = 1;
        }
        else if ((sz_pos == 0) && dat_sz->twoquant_matrix && !ps2fmv->twoquant_matrix_exists) {
            dat_sz->intra_quant_matrix_offset = 0;
            dat_sz->non_intra_quant_matrix_offset = 64;
            dat_sz->frame_size_pos = 128;
            ps2fmv->twoquant_matrix_exists = 1;
            ps2fmv->lock_out_the_matrix_read = 1;
        }
    }

    return 1;
}

static int square_ps2fmv_read_iq_from_sz(AVFormatContext *s)
{
    if (!s)
        return AVERROR_INVALIDDATA;

    SquarePS2FMVDemuxContext *ps2fmv = s->priv_data;
    SquarePS2FMVDATSZDemuxContext *dat_sz = &ps2fmv->dat_sz;
    AVStream *st = NULL;
    int ret;

    if (!dat_sz->sz)
        return AVERROR_INVALIDDATA;

    if (!dat_sz->stop_reading_iqtable) {
        if (dat_sz->twoquant_matrix && ps2fmv->twoquant_matrix_exists && !ps2fmv->twoquant_matrix_read) {
            if (ps2fmv->video_stream_index == -1) {
                st = avformat_new_stream(s, NULL);
                if (!st)
                    return AVERROR(ENOMEM);

                st->codecpar->codec_type   = AVMEDIA_TYPE_VIDEO;
                st->codecpar->codec_id     = AV_CODEC_ID_IPU;
                st->start_time             = 0;
                ffstream(st)->need_parsing = AVSTREAM_PARSE_FULL_RAW;
                avpriv_set_pts_info(st, 64, 1, 25);
                ps2fmv->video_stream_index = st->index;

                if ((ret = ff_alloc_extradata(st->codecpar, IPU_EXTRADATA_SIZE)) < 0)
                    return ret;

                if (st->codecpar->extradata_size != IPU_EXTRADATA_SIZE)
                    return AVERROR_INVALIDDATA;

                AV_WB8(st->codecpar->extradata, 1);
                AV_WB8(st->codecpar->extradata+1, 0);
                AV_WB8(st->codecpar->extradata+2, 2);
                AV_WB8(st->codecpar->extradata+(IPU_EXTRADATA_INTRA_QUANT_MATRIX_OFFSET+0), 1);
                AV_WB8(st->codecpar->extradata+(IPU_EXTRADATA_INTRA_QUANT_MATRIX_OFFSET+1), 0);
                AV_WB8(st->codecpar->extradata+(IPU_EXTRADATA_NONINTRA_QUANT_MATRIX_OFFSET+0), 1);
                AV_WB8(st->codecpar->extradata+(IPU_EXTRADATA_NONINTRA_QUANT_MATRIX_OFFSET+1), 0);

                avio_seek(dat_sz->sz, dat_sz->intra_quant_matrix_offset, SEEK_SET);
                avio_read(dat_sz->sz, st->codecpar->extradata+(IPU_EXTRADATA_INTRA_QUANT_MATRIX_OFFSET+2), 64);
                avio_seek(dat_sz->sz, dat_sz->non_intra_quant_matrix_offset, SEEK_SET);
                avio_read(dat_sz->sz, st->codecpar->extradata+(IPU_EXTRADATA_NONINTRA_QUANT_MATRIX_OFFSET+2), 64);

                ps2fmv->twoquant_matrix_read = 1;
                dat_sz->res_not_set = 1;
            }
        }

        dat_sz->stop_reading_iqtable = 1;
    }

    return 0;
}

static int square_ps2fmv_packetize_dolby_digital(AVIOContext *pb, AVPacket *pkt, int size)
{
    int pos = 0;
    uint32_t data1, data2;
    int data_size = 0;
    int empty_size = 0;
    int new_data = 0;
    int64_t new_data_pos;
    int64_t new_data_diff;
    int ret;

    if (!pb)
        return AVERROR_INVALIDDATA;
    if (avio_feof(pb))
        return AVERROR_EOF;
    if (!pkt)
        return AVERROR_INVALIDDATA;
    if (size <= 0)
        return AVERROR_INVALIDDATA;
    if (size % 8)
        return AVERROR_INVALIDDATA;

    while (pos < size) {
        data1 = avio_rl32(pb);
        pos += 4;
        data2 = avio_rl32(pb);
        pos += 4;

        if (data1 && data2) {
            if (!new_data) {
                new_data = 1;
                new_data_pos = avio_tell(pb) - 8;
            }
            data_size += 8;
        } else if (data1 && !data2) {
            data_size += 4;
            empty_size += 4;
        } else if (!data1 && data2) {
            if (!new_data) {
                new_data = 1;
                new_data_pos = avio_tell(pb) - 4;
            }
            empty_size += 4;
            data_size += 4;
        } else if (!data1 && !data2) {
            empty_size += 8;
        }
    }

    ret = av_grow_packet(pkt, data_size);
    if (ret < 0)
        return ret;
    avio_seek(pb, -size, SEEK_CUR);
    if (new_data) {
        new_data_diff = avio_tell(pb) - new_data_pos;
        if (new_data_diff == 0) {
            ret = av_grow_packet(pkt, data_size);
            if (ret < 0)
                return ret;
            ret = avio_read(pb, pkt->data, data_size);
            if (ret != data_size)
                return AVERROR_INVALIDDATA;
            avio_skip(pb, empty_size);
            return data_size;
        } else {
            return 0;
        }
    }

    return 0;
}

static int square_ps2fmv_read_sz_packet(AVFormatContext *s, AVPacket *pkt)
{
    if (!s)
        return AVERROR_INVALIDDATA;

    if (!pkt)
        return AVERROR_INVALIDDATA;

    SquarePS2FMVDemuxContext *ps2fmv = s->priv_data;
    SquarePS2FMVDATSZDemuxContext *dat_sz = &ps2fmv->dat_sz;
    SquarePS2FMVDATSZIPUContext *ipu = &dat_sz->ipu;
    SquarePS2FMVDATSZSoundContext *snd = &dat_sz->snd;

    if (!(dat_sz->dat))
        return AVERROR_INVALIDDATA;

    AVStream *vst = NULL;
    AVStream *ast = NULL;
    int ret;

    if (dat_sz->new_packet == 1) {
        dat_sz->pkt_i = 0;
        dat_sz->pkt_pos = 0;
        dat_sz->new_packet = 0;
        dat_sz->ast_i = 0;
        dat_sz->ast_cfg_done = 0;
        dat_sz->processing_ast = 0;
    }

    unsigned long int config1, config2, config3, config4;
    int64_t pkt_pos;
    while ((dat_sz->pkt_pos < dat_sz->pkt_size) || (dat_sz->processing_ast < 2)) {
        pkt_pos = avio_tell(dat_sz->dat);
        if (pkt_pos % 16)
            break;

        if (!dat_sz->ignore_frame_config) {
            config1 = avio_rl32(dat_sz->dat);
            config2 = avio_rl32(dat_sz->dat);
            config3 = avio_rl32(dat_sz->dat);
            config4 = avio_rl32(dat_sz->dat);
            dat_sz->pkt_pos += 16;

            if ((config1 == config2) && (config2 == config3) && (config3 == config4)) {
                if (config1 == 0)
                    break;
            }
        }

        pkt_pos = avio_tell(dat_sz->dat);
        if (dat_sz->pkt_i == 0) {
            config3 = av_bswap32(config3);
            config4 = av_bswap32(config4);

            ipu->frame_size = config1;
            ipu->macroblocks = config2;
            ipu->is_p_picture = (config3 >> 24) & 0xff;
            ipu->ipic_q_scale_code = (config3 >> 16) & 0xff;
            ipu->ppic_q_scale_code = (config3 >> 8) & 0xff;
            ipu->x = (config3 & 0xff) << 4;
            ipu->y = ((config4 >> 24) & 0xff) << 4;
            ipu->idcp_cfg = (config4 >> 16) & 0xff;
            ipu->ivf_ascn_cfg = (config4 >> 8) & 0xff;
            ipu->mp1_qscst_cfg = config4 & 0xff;

            dat_sz->pkt_pos += ipu->frame_size;

            if (ps2fmv->video_stream_index == -1) {
                vst = avformat_new_stream(s, NULL);
                if (!vst)
                    return AVERROR(ENOMEM);

                vst->codecpar->codec_type = AVMEDIA_TYPE_VIDEO;
                vst->codecpar->codec_id = AV_CODEC_ID_IPU;
                vst->codecpar->width = ipu->x;
                vst->codecpar->height = ipu->y;
                vst->start_time = 0;
                ffstream(vst)->need_parsing = AVSTREAM_PARSE_FULL_RAW;
                avpriv_set_pts_info(vst, 64, 1, 25);
                ps2fmv->video_stream_index = vst->index;

                if ((ret = ff_alloc_extradata(vst->codecpar, IPU_EXTRADATA_SIZE) < 0))
                    return ret;

                if (vst->codecpar->extradata_size != IPU_EXTRADATA_SIZE)
                    return AVERROR_INVALIDDATA;

                AV_WB8(vst->codecpar->extradata, 1);
                AV_WB8(vst->codecpar->extradata+1, 0);
                AV_WB8(vst->codecpar->extradata+2, 2);
            } else {
                if (!s->streams)
                    return AVERROR_INVALIDDATA;
                if ((ps2fmv->video_stream_index < 0) | (ps2fmv->video_stream_index > s->nb_streams))
                    return AVERROR_INVALIDDATA;

                if (dat_sz->res_not_set) {
                    vst = s->streams[ps2fmv->video_stream_index];
                    if (vst) {
                        vst->codecpar->width = ipu->x;
                        vst->codecpar->height = ipu->y;
                        dat_sz->res_not_set = 0;
                    }
                }
            }

            dat_sz->pkt_i++;

            ret = av_get_packet(dat_sz->dat, pkt, ipu->frame_size);
            if (ret < 0)
                return ret;
            if (ret != ipu->frame_size)
                return AVERROR_INVALIDDATA;

            pkt->pos = pkt_pos;
            pkt->duration = 1;
            pkt->stream_index = ps2fmv->video_stream_index;

            uint8_t *ipu_frame_info = av_packet_new_side_data(pkt, AV_PKT_DATA_NEW_EXTRADATA, sizeof(IPUSquareSoftDATSZDecodingInfo));
            if (!ipu_frame_info) {
                av_log(s, AV_LOG_ERROR, "Failed to allocate IPU decoding info from dat+sz file pair.\n");
                return AVERROR(ENOMEM);
            }

            IPUSquareSoftDATSZDecodingInfo info;
            memset(&info, 0, sizeof(IPUSquareSoftDATSZDecodingInfo));
            info.macroblocks = ipu->macroblocks;
            info.is_p_picture = ipu->is_p_picture;
            info.ipic_q_scale_code = ipu->ipic_q_scale_code;
            info.ppic_q_scale_code = ipu->ppic_q_scale_code;
            info.ivf_ascn_cfg = ipu->ivf_ascn_cfg;
            info.idcp_cfg = ipu->idcp_cfg;
            info.mp1_qscst_cfg = ipu->mp1_qscst_cfg;
            ff_ipu_upload_decoding_info_from_dat_sz_packet(pkt, &info);

            return ret;
        } else if (dat_sz->pkt_i == 1) {
            if (!dat_sz->ast_cfg_done) {
                if ((config1 == config2) && (config2 == config3) && (config3 == config4)) {
                    snd->frame_size = config1;
                    switch (snd->frame_size) {
                        case 0x1510:
                            snd->codec1_dd = 1;
                            break;
                        case 0x1c30:
                            snd->codec1_psxc = 1;
                            break;
                        case 0x2000:
                            snd->codec1_dd = 1;
                            break;
                        case 0x2a20:
                            snd->codec1_dd = 1;
                            snd->dual_tracks = 1;
                            snd->codec1_size = 0x1510;
                            break;
                        case 0x3c00:
                            snd->codec1_pcm_s16le = 1;
                            break;
                        case 0x4000:
                            snd->codec1_dd = 1;
                            snd->dual_tracks = 1;
                            snd->codec1_size = 0x2000;
                            break;
                        case 0x5110:
                            snd->codec1_pcm_s16le = 1;
                            snd->codec2_dd = 1;
                            snd->dual_codecs = 1;
                            snd->codec1_size = 0x3c00;
                            snd->codec2_size = 0x1510;
                            break;
                        case 0x6400:
                            snd->codec1_pcm_s16le = 1;
                            break;
                        case 0x6620:
                            snd->codec1_pcm_s16le = 1;
                            snd->codec2_dd = 1;
                            snd->dual_codecs = 1;
                            snd->dual_tracks = 1;
                            snd->one_codec1_track = 1;
                            snd->codec1_size = 0x3c00;
                            snd->codec2_size = 0x1510;
                            break;
                        case 0x7800:
                            snd->codec1_pcm_s16le = 1;
                            snd->dual_tracks = 1;
                            snd->codec1_size = 0x3c00;
                            break;
                        case 0x8400:
                            snd->codec1_pcm_s16le = 1;
                            snd->codec2_dd = 1;
                            snd->dual_codecs = 1;
                            snd->codec1_size = 0x6400;
                            snd->codec2_size = 0x2000;
                            break;
                        case 0x8d10:
                            snd->codec1_pcm_s16le = 1;
                            snd->codec2_dd = 1;
                            snd->dual_codecs = 1;
                            snd->dual_tracks = 1;
                            snd->one_codec2_track = 1;
                            snd->codec1_size = 0x3c00;
                            snd->codec2_size = 0x1510;
                            break;
                        case 0xa220:
                            snd->codec1_pcm_s16le = 1;
                            snd->codec2_dd = 1;
                            snd->dual_codecs = 1;
                            snd->dual_tracks = 1;
                            snd->codec1_size = 0x3c00;
                            snd->codec2_size = 0x1510;
                            break;
                        case 0xa400:
                            snd->codec1_pcm_s16le = 1;
                            snd->codec1_pcm_s16le = 1;
                            snd->dual_codecs = 1;
                            snd->dual_tracks = 1;
                            snd->one_codec1_track = 1;
                            snd->codec1_size = 0x6400;
                            snd->codec2_size = 0x2000;
                            break;
                        case 0xc800:
                            snd->codec1_pcm_s16le = 1;
                            snd->dual_tracks = 1;
                            snd->codec1_size = 0x6400;
                            break;
                        case 0xc810:
                            snd->ac3_bin = 1;
                            break;
                        case 0xe800:
                            snd->codec1_pcm_s16le = 1;
                            snd->codec2_dd = 1;
                            snd->dual_codecs = 1;
                            snd->dual_tracks = 1;
                            snd->one_codec2_track = 1;
                            snd->codec1_size = 0x6400;
                            snd->codec2_size = 0x2000;
                            break;
                        case 0x10800:
                            snd->codec1_pcm_s16le = 1;
                            snd->codec2_dd = 1;
                            snd->dual_codecs = 1;
                            snd->dual_tracks = 1;
                            snd->codec1_size = 0x6400;
                            snd->codec2_size = 0x2000;
                            break;
                        default:
                            av_log(s, AV_LOG_INFO, "unknown audio block size (%ld) \n", snd->frame_size);
                            break;
                    }
                } else if (config1 == 0x1900) {
                    snd->codec1_ima = 1;
                    snd->frame_size = config1;
                } else {
                    av_log(s, AV_LOG_ERROR, "unknown audio frame configuration (config1 = %ld) \n", config1);
                    return AVERROR_INVALIDDATA;
                }
                /* (todo) config1 has 0x50 and 0x51, respectively (FINAL FANTASY X) */

                if (!snd->ac3_bin) {
                    ps2fmv->audio_streams = (snd->dual_tracks && snd->dual_codecs && !snd->one_codec1_track && !snd->one_codec2_track)
                                            ? 4 : (snd->dual_tracks && snd->dual_codecs && snd->one_codec1_track && !snd->one_codec2_track)
                                            ? 3 : (snd->dual_tracks && snd->dual_codecs && !snd->one_codec1_track && snd->one_codec2_track)
                                            ? 3 : (snd->dual_tracks && !snd->dual_codecs && !snd->one_codec1_track && !snd->one_codec2_track)
                                            ? 2 : (!snd->dual_tracks && snd->dual_codecs && !snd->one_codec1_track && !snd->one_codec2_track)
                                            ? 2 : 1;

                    dat_sz->ignore_frame_config = (ps2fmv->audio_streams > 1);
                    dat_sz->ast_delimiter = (snd->dual_tracks && snd->dual_codecs && !snd->one_codec1_track && !snd->one_codec2_track)
                                          ? (ps2fmv->audio_streams / 2)
                                          : (snd->dual_tracks && snd->dual_codecs && snd->one_codec1_track && !snd->one_codec2_track)
                                          ? (ps2fmv->audio_streams - 2)
                                          : (snd->dual_tracks && snd->dual_codecs && !snd->one_codec1_track && snd->one_codec2_track)
                                          ? (ps2fmv->audio_streams - 1)
                                          : (!snd->dual_tracks && snd->dual_codecs && !snd->one_codec1_track && !snd->one_codec2_track)
                                          ? (ps2fmv->audio_streams / 2)
                                          : ps2fmv->audio_streams;
                }
                dat_sz->pkt_pos += snd->frame_size;
                if (snd->ac3_bin) {
                    av_log(s, AV_LOG_ERROR, "unknown AC-3 data layout for this particular audio frame\n");
                    return AVERROR_INVALIDDATA;
                }

                dat_sz->ast_cfg_done = 1;
            }

            if (ps2fmv->audio_stream_index == -1) {
                enum AVCodecID codec;
                int align;
                for (int i = dat_sz->ast_i; i < ps2fmv->audio_streams; i++) {
                    ast = NULL;
                    dat_sz->ast_i++;

                    if (i < dat_sz->ast_delimiter) {
                        codec = (snd->codec1_ima)
                              ? AV_CODEC_ID_ADPCM_IMA_SQUARE_PS2FMV
                              : (snd->codec1_psxc)
                              ? AV_CODEC_ID_ADPCM_PSXC_SQUARE_PS2FMV
                              : (snd->codec1_pcm_s16le)
                              ? AV_CODEC_ID_PCM_S16LE
                              : (snd->codec1_dd)
                              ? AV_CODEC_ID_AC3
                              : AV_CODEC_ID_ANULL;
                        align = (snd->codec1_ima) ? 256 * 2 : (snd->codec1_psxc) ? 144 * 2 : (snd->codec1_pcm_s16le) ? 512 * 2 : 0;

                        if ((codec == AV_CODEC_ID_ANULL) && (align <= 0))
                            return AVERROR_INVALIDDATA;

                        ast = avformat_new_stream(s, NULL);
                        if (!ast)
                            return AVERROR(ENOMEM);

                        if (codec == AV_CODEC_ID_AC3) {
                            goto define_dolby_digital_codecpar;
                        } else {
                            ast->start_time = 0;
                            ast->codecpar->codec_type = AVMEDIA_TYPE_AUDIO;
                            ast->codecpar->codec_id = codec;
                            ast->codecpar->ch_layout = (AVChannelLayout)AV_CHANNEL_LAYOUT_STEREO;
                            ast->codecpar->sample_rate = 48000;
                            ast->codecpar->block_align = align;
                            ps2fmv->audio_stream_index = ast->index;
                        }

                        avpriv_set_pts_info(ast, 64, 1, ast->codecpar->sample_rate);
                    } else {
                        codec = (snd->codec2_dd) ? AV_CODEC_ID_AC3 : AV_CODEC_ID_ANULL;

                        if (codec == AV_CODEC_ID_ANULL)
                            return AVERROR_INVALIDDATA;

                        ast = avformat_new_stream(s, NULL);
                        if (!ast)
                            return AVERROR(ENOMEM);

                        define_dolby_digital_codecpar:
                        ast->start_time = 0;
                        ast->codecpar->codec_type = AVMEDIA_TYPE_AUDIO;
                        ast->codecpar->codec_id = codec;
                        ps2fmv->audio_stream_index = ast->index;
                        ffstream(ast)->need_parsing = AVSTREAM_PARSE_FULL;
                    }
                }
                dat_sz->ast_i = 0;
            } else {
                if (!s->streams)
                    return AVERROR_INVALIDDATA;
                if ((ps2fmv->audio_stream_index < 0) | (ps2fmv->audio_stream_index > s->nb_streams))
                    return AVERROR_INVALIDDATA;
            }

            for (int i = dat_sz->ast_i, ast_size; i < ps2fmv->audio_streams; i++) {
                if (!dat_sz->processing_ast)
                    dat_sz->processing_ast = 1;

                switch (ps2fmv->audio_streams) {
                    case 1:
                        ast_size = snd->frame_size;
                        break;
                    default:
                        ast_size = (i < dat_sz->ast_delimiter) ? snd->codec1_size : snd->codec2_size;
                        break;
                }

                ast = s->streams[i + 1];

                pkt_pos = avio_tell(dat_sz->dat);
                ret = (ast->codecpar->codec_id != AV_CODEC_ID_AC3)
                    ? av_get_packet(dat_sz->dat, pkt, ast_size)
                    : square_ps2fmv_packetize_dolby_digital(dat_sz->dat, pkt, ast_size);
                if (ast->codecpar->codec_id != AV_CODEC_ID_AC3) {
                    if (ret < 0)
                        return ret;
                    if (ret != ast_size)
                        return AVERROR_INVALIDDATA;
                } else {
                    if (ret <= 0)
                        return ret;
                }

                pkt->pos = pkt_pos;
                if (ast->codecpar->codec_id != AV_CODEC_ID_AC3) {
                    pkt->duration = av_get_audio_frame_duration2(ast->codecpar, ast_size);
                    av_log(s, AV_LOG_INFO, "packet duration = %lld\n", pkt->duration);
                }
                pkt->stream_index = i + 1;

                dat_sz->ast_i++;
                if (i == (ps2fmv->audio_streams - 1)) {
                    dat_sz->ignore_frame_config = 0;
                    dat_sz->pkt_i++;
                    dat_sz->processing_ast = 2;
                }
                return ret;
            }
        }
    }

    if (dat_sz->pkt_pos >= dat_sz->pkt_size) {
        if ((dat_sz->processing_ast == 0) || (dat_sz->processing_ast == 2)) {
            dat_sz->incoming_packet = 2;
            if (dat_sz->incoming_packet == 2)
                dat_sz->incoming_packet = 0;
        }
    }

    return 0;
}

#if 0
/* This function is designed to fight off potential memory corruption coming from any AVIOContext object.
 * Not necessary in practice as frequent reopening of the files can drain a hard drive's functional health,
 * so should only be used as a last resort.
 */
static int square_ps2fmv_reopen(AVFormatContext *s)
{
    SquarePS2FMVDemuxContext *ps2fmv = s->priv_data;
    SquarePS2FMVDATSZDemuxContext *dat_sz = &ps2fmv->dat_sz;
    int ret;
    int64_t pos, seek_ret;

    if (dat_sz->dat && (dat_sz->dat != s->pb)) {
        pos = avio_tell(dat_sz->dat);
        ret = avio_close(dat_sz->dat);
        if (ret < 0)
            return ret;
        ret = avio_open(&dat_sz->dat, dat_sz->dat_fn, AVIO_FLAG_READ);
        if (ret < 0)
            return ret;
        seek_ret = avio_seek(dat_sz->dat, pos, SEEK_SET);
        if (seek_ret < 0)
            return ret;
    }
    if (dat_sz->sz && (dat_sz->sz != s->pb)) {
        pos = avio_tell(dat_sz->sz);
        ret = avio_close(dat_sz->sz);
        if (ret < 0)
            return ret;
        ret = avio_open(&dat_sz->sz, dat_sz->sz_fn, AVIO_FLAG_READ);
        if (ret < 0)
            return ret;
        seek_ret = avio_seek(dat_sz->sz, pos, SEEK_SET);
        if (seek_ret < 0)
            return ret;
    }

    return 0;
}
#endif

static int read_packet(AVFormatContext *s, AVPacket *pkt)
{
    SquarePS2FMVDemuxContext *ps2fmv = s->priv_data;
    AVIOContext *pb = s->pb;
    int64_t pos;
    int ret;
    int cannot_process_this_block;

    if (ps2fmv->is_standalone_v1_dat == 10)
    {
        if (avio_feof(pb))
            return AVERROR_EOF;

        pos = avio_tell(pb);

        ps2fmv->block_size = avio_rl32(pb);
        ps2fmv->block_frames = avio_rl32(pb);

        cannot_process_this_block =
            (!ps2fmv->block_size) || (ps2fmv->block_size > 0x40000);

        if (!cannot_process_this_block) {
            ret = av_get_packet(pb, pkt, ps2fmv->block_size);
            if (ret < 0)
                return ret;
            if (ret != ps2fmv->block_size)
                return AVERROR_INVALIDDATA;

            pkt->pos = pos + 8;
            pkt->duration = ps2fmv->block_frames;
            pkt->stream_index = ps2fmv->video_stream_index;

            uint8_t *ipu_frame_info = av_packet_new_side_data(pkt, AV_PKT_DATA_NEW_EXTRADATA, sizeof(IPUSquareSoftDATSZDecodingInfo));
            if (!ipu_frame_info) {
                av_log(s, AV_LOG_ERROR, "Failed to allocate IPU decoding info from v1 dat file.\n");
                return AVERROR(ENOMEM);
            }

            IPUSquareSoftDATSZDecodingInfo info;
            memset(&info, 0, sizeof(IPUSquareSoftDATSZDecodingInfo));
            info.idcp_cfg = ps2fmv->dat_sz.ipu.idcp_cfg;
            ff_ipu_upload_decoding_info_from_dat_sz_packet(pkt, &info);

            return ret;
        } else {
            // (TODO) last block is reported as having 0 bytes and no actual frames in it
            // (denoted by block_frames being 0xffffffff instead).
            // despite this, there is a possibility that a block
            // that *isn't* stored at the tail end of the file may have similar block info data,
            // which consists of "block size" and "block frames", respectively.
            return AVERROR_EOF;
        }
    } else if ((ps2fmv->dat_sz_is_sz == 3) | (ps2fmv->dat_sz_is_dat == 11)) {
        SquarePS2FMVDATSZDemuxContext *dat_sz = &ps2fmv->dat_sz;

        if ((avio_feof(dat_sz->sz)) && (avio_feof(dat_sz->dat)))
            return AVERROR_EOF;

        ret = square_ps2fmv_set_iq_read_from_sz(ps2fmv);
        if (ret < 0)
            return ret;

        ps2fmv->reopen_cap++; /* (todo) gut */
        while ((!(avio_feof(dat_sz->sz))) && (!(avio_feof(dat_sz->dat))))
        {
            if (!(dat_sz->stop_reading_iqtable)) {
                ret = square_ps2fmv_read_iq_from_sz(s);
                if (ret < 0)
                    return ret;
            }

            if (!(dat_sz->incoming_packet)) {
                #if 0
                if (ps2fmv->reopen_cap >= 10) {
                    ret = square_ps2fmv_reopen(s);
                    if (ret < 0)
                        return ret;
                    ps2fmv->reopen_cap = 0;
                }
                #endif

                dat_sz->pkt_size = avio_rl32(dat_sz->sz);
                if (!dat_sz->pkt_size)
                    return AVERROR_EOF;

                dat_sz->incoming_packet = 1;
                dat_sz->new_packet = 1;
            } else {
                ret = square_ps2fmv_read_sz_packet(s, pkt);
                if ((ret < 0) | (ret > 16))
                    return ret;
            }
        }
    }

    return AVERROR_EOF;
}

static int read_close(AVFormatContext *s)
{
    SquarePS2FMVDemuxContext *ps2fmv = s->priv_data;
    SquarePS2FMVDATSZDemuxContext *dat_sz = &ps2fmv->dat_sz;

    if (dat_sz->dat && (dat_sz->dat != s->pb))
        avio_close(dat_sz->dat);
    if (dat_sz->sz && (dat_sz->sz != s->pb))
        avio_close(dat_sz->sz);
    if (dat_sz->dat_fn)
        av_freep(&dat_sz->dat_fn);
    if (dat_sz->sz_fn)
        av_freep(&dat_sz->sz_fn);

    return 0;
}

const FFInputFormat ff_square_ps2fmv_demuxer = {
    .p.name = "square_ps2fmv",
    .p.long_name = NULL_IF_CONFIG_SMALL("SquareSoft->SquareEnix PS2 FMV"),
    .p.flags = AVFMT_GENERIC_INDEX,
    .priv_data_size = sizeof(SquarePS2FMVDemuxContext),
    .read_probe = read_probe,
    .read_header = read_header,
    .read_packet = read_packet,
    .read_close = read_close,
};
