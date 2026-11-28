/*
 * LucasArts VIMA decoder
 * Copyright (c) 2012 Paul B Mahol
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

/**
 * @file
 * LucasArts VIMA audio decoder
 * @author Paul B Mahol
 */

#include "libavutil/channel_layout.h"
#include "libavutil/thread.h"

#include "adpcm.h"
#include "adpcm_data.h"
#include "avcodec.h"
#include "codec_internal.h"
#include "decode.h"
#include "get_bits.h"

static uint16_t predict_table[5786];

static const uint8_t size_table_v1[] = {
    2, 2, 2, 2, 2, 2, 2, 3, 3, 3, 3, 3, 3, 3, 4, 4, 4, 4, 4, 4, 4, 4,
    5, 5, 5, 5, 5, 5, 5, 6, 6, 6, 6, 6, 6, 6, 7, 7, 7, 7, 7, 7, 7, 7,
    7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7,
    7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7,
};

static const uint8_t size_table[] = {
    4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4,
    4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4,
    4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4,
    5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5,
    6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6,
    7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7
};

static const int8_t index_table1[] = {
    -1, 4, -1, 4
};

static const int8_t index_table2[] = {
    -1, -1, 2, 6, -1, -1, 2, 6
};

static const int8_t index_table3[] = {
    -1, -1, -1, -1, 1, 2, 4, 6, -1, -1, -1, -1, 1, 2, 4, 6
};

static const int8_t index_table4[] = {
    -1, -1, -1, -1, -1, -1, -1, -1, 1,  1,  1,  2,  2,  4,  5,  6,
    -1, -1, -1, -1, -1, -1, -1, -1, 1,  1,  1,  2,  2,  4,  5,  6
};

static const int8_t index_table5[] = {
    -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
     1,  1,  1,  1,  1,  2,  2,  2,  2,  4,  4,  4,  5,  5,  6,  6,
    -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
     1,  1,  1,  1,  1,  2,  2,  2,  2,  4,  4,  4,  5,  5,  6,  6
};

static const int8_t index_table6[] = {
    -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
    -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
     1,  1,  1,  1,  1,  1,  1,  1,  1,  1,  2,  2,  2,  2,  2,  2,
     2,  2,  4,  4,  4,  4,  4,  4,  5,  5,  5,  5,  6,  6,  6,  6,
    -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
    -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
     1,  1,  1,  1,  1,  1,  1,  1,  1,  1,  2,  2,  2,  2,  2,  2,
     2,  2,  4,  4,  4,  4,  4,  4,  5,  5,  5,  5,  6,  6,  6,  6
};

static const int8_t *const step_index_tables[] = {
    index_table1, index_table2, index_table3,
    index_table4, index_table5, index_table6
};

static const int8_t index_table2_v1[] = {
    -1,-1, 2, 8, -1,-1, 2, 8
};

static const int8_t index_table4_v1[] = {
    -1,-1,-1,-1,-1,-1,-1,-1, 1, 2, 4, 6, 8,12,16,32,
    -1,-1,-1,-1,-1,-1,-1,-1, 1, 2, 4, 6, 8,12,16,32,
};

static const int8_t index_table5_v1[] = {
    -1, -1, -1, -1, -1, -1, -1, -1,  -1, -1, -1, -1, -1, -1, -1, -1,  1,
     2,  4,  6,  8, 10, 12, 14,  16, 18, 20, 22, 24, 26, 28, 32, -1, -1,
    -1, -1, -1, -1, -1, -1,  -1, -1, -1, -1, -1, -1, -1, -1,  1,  2,  4,
     6,  8, 10, 12, 14,  16, 18, 20, 22, 24, 26, 28, 32,
};

static const int8_t index_table6_v1[] = {
    -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
     1, 2, 3, 4, 5, 6, 7, 8, 9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31,32,
    -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
     1, 2, 3, 4, 5, 6, 7, 8, 9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31,32,
};

static const int8_t *const step_index_tables_v1[] = {
    index_table1,    index_table2_v1, index_table3,
    index_table4_v1, index_table5_v1, index_table6_v1
};

static av_cold void predict_table_init(void)
{
    for (int start_pos = 0; start_pos < 64; start_pos++) {
        unsigned int dest_pos, table_pos;

        for (table_pos = 0, dest_pos = start_pos;
             table_pos < FF_ARRAY_ELEMS(ff_adpcm_step_table);
             table_pos++, dest_pos += 64) {
            int put = 0, count, table_value;

            table_value = ff_adpcm_step_table[table_pos];
            for (count = 32; count != 0; count >>= 1) {
                if (start_pos & count)
                    put += table_value;
                table_value >>= 1;
            }
            predict_table[dest_pos] = put;
        }
    }
}

static av_cold int decode_init(AVCodecContext *avctx)
{
    static AVOnce init_static_once = AV_ONCE_INIT;

    if (avctx->sample_rate <= 0)
        return AVERROR(EINVAL);

    avctx->sample_fmt = AV_SAMPLE_FMT_S16;
    if (avctx->profile && avctx->ch_layout.nb_channels <= 0)
        return AVERROR(EINVAL);

    ff_thread_once(&init_static_once, predict_table_init);

    return 0;
}

static int decode_frame(AVCodecContext *avctx, AVFrame *frame,
                        int *got_frame_ptr, AVPacket *pkt)
{
    const int profile = avctx->profile;
    GetBitContext gb;
    int16_t pcm_data[2];
    uint32_t samples;
    int8_t channel_hint[2];
    int ret, chan;
    int channels = 1;

    if (pkt->size < 13)
        return AVERROR_INVALIDDATA;

    if ((ret = init_get_bits8(&gb, pkt->data, pkt->size)) < 0)
        return ret;

    samples = get_bits_long(&gb, 32);
    if (samples == 0xffffffff) {
        skip_bits_long(&gb, 32);
        samples = get_bits_long(&gb, 32);
    }

    if (samples > pkt->size * 2)
        return AVERROR_INVALIDDATA;

    if (profile == 1) {
        channels = avctx->ch_layout.nb_channels;
        get_bits(&gb, 16);
        for (int ch = 0; ch < avctx->ch_layout.nb_channels; ch++) {
            channel_hint[ch] = get_sbits(&gb, 8);
            skip_bits_long(&gb, 32);
            pcm_data[ch] = get_sbits_long(&gb, 32);
        }
    } else {
        channel_hint[0] = get_sbits(&gb, 8);
        if (channel_hint[0] & 0x80) {
            channel_hint[0] = ~channel_hint[0];
            channels = 2;
        }
        av_channel_layout_uninit(&avctx->ch_layout);
        av_channel_layout_default(&avctx->ch_layout, channels);
        pcm_data[0] = get_sbits(&gb, 16);
        if (channels > 1) {
            channel_hint[1] = get_sbits(&gb, 8);
            pcm_data[1]     = get_sbits(&gb, 16);
        }
    }

    frame->nb_samples = samples;
    if ((ret = ff_get_buffer(avctx, frame, 0)) < 0)
        return ret;

    if (show_bits_long(&gb, 32) == MKBETAG('I','M','A','4')) {
        int16_t *dest = (int16_t *)frame->data[0];
        ADPCMChannelStatus cs;

        skip_bits_long(&gb, 32);        /* skip the 'IMA4' tag */
        cs.predictor = (int16_t)get_xbits_le(&gb, 16);
        cs.step_index = av_clip(get_bits(&gb, 8), 0, 88);
        for (int i = 0; i < samples; i++) {
            ff_adpcm_ima_qt_expand_nibble(&cs, get_bits(&gb, 4));
            for (int j = 0; j < channels; j++)
                *dest++ = cs.predictor;
        }
    } else {
        for (chan = 0; chan < channels; chan++) {
            uint16_t *dest = (uint16_t *)frame->data[0] + chan;
            int step_index = channel_hint[chan];
            int output = pcm_data[chan];
            int sample;

            for (sample = 0; sample < samples; sample++) {
                int lookup_size, lookup, highbit, lowbits;

                step_index  = av_clip(step_index, 0, 88);
                lookup_size = profile ? size_table_v1[step_index] : size_table[step_index];
                lookup      = get_bits(&gb, lookup_size);
                highbit     = 1 << (lookup_size - 1);
                lowbits     = highbit - 1;

                if (lookup & highbit)
                    lookup ^= highbit;
                else
                    highbit = 0;

                if (!profile && (lookup == lowbits)) {
                    output = get_sbits(&gb, 16);
                } else {
                    int predict_index, diff;

                    predict_index = (lookup << (7 - lookup_size)) | (step_index << 6);
                    predict_index = av_clip(predict_index, 0, 5785);
                    diff          = predict_table[predict_index];
                    if ((profile == 1) || (!profile && lookup))
                        diff += ff_adpcm_step_table[step_index] >> (lookup_size - 1);
                    if (highbit)
                        diff = -diff;

                    output = av_clip_int16(output + diff);
                }

                *dest = output;
                dest += channels;

                step_index += profile ? step_index_tables_v1[lookup_size - 2][lookup] : step_index_tables[lookup_size - 2][lookup];
            }
        }
    }

    *got_frame_ptr = 1;

    return pkt->size;
}

const FFCodec ff_adpcm_vima_decoder = {
    .p.name       = "adpcm_vima",
    CODEC_LONG_NAME("LucasArts VIMA audio"),
    .p.type       = AVMEDIA_TYPE_AUDIO,
    .p.id         = AV_CODEC_ID_ADPCM_VIMA,
    .init         = decode_init,
    FF_CODEC_DECODE_CB(decode_frame),
    .p.capabilities = AV_CODEC_CAP_DR1 | AV_CODEC_CAP_CHANNEL_CONF,
};
