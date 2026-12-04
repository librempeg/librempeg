/*
 * P2BT/MOVE/VISA demuxer
 *
 * Copyright (c) 2026 Paul B Mahol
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

#include "libavutil/intreadwrite.h"
#include "libavutil/mem.h"
#include "avformat.h"
#include "demux.h"
#include "internal.h"
#include "pcm.h"

static int read_probe(const AVProbeData *p)
{
    if (AV_RB32(p->buf) != MKBETAG('P','2','B','T') &&
        AV_RB32(p->buf) != MKBETAG('M','O','V','E') &&
        AV_RB32(p->buf) != MKBETAG('V','I','S','A'))
        return 0;

    if (p->buf_size < 36)
        return 0;
    if ((int)AV_RL32(p->buf+8) <= 0)
        return 0;
    if ((int)AV_RL32(p->buf+20) <= 0)
        return 0;
    if ((int)AV_RL32(p->buf+32) <= 0)
        return 0;

    return AVPROBE_SCORE_MAX;
}

static int read_header(AVFormatContext *s)
{
    int align, rate, channels, ret;
    char title[0x11] = { 0 };
    AVIOContext *pb = s->pb;
    AVStream *st;

    avio_skip(pb, 8);
    rate = avio_rl32(pb);
    avio_skip(pb, 8);
    align = avio_rl32(pb);
    avio_skip(pb, 8);
    channels = avio_rl32(pb);
    if (align <= 0 || rate <= 0 || channels <= 0 || channels >= INT_MAX/align)
        return AVERROR_INVALIDDATA;

    st = avformat_new_stream(s, NULL);
    if (!st)
        return AVERROR(ENOMEM);

    avio_seek(pb, 40, SEEK_SET);
    if ((ret = avio_get_str(pb, 0x10, title, sizeof(title))) < 0)
        return ret;

    if (title[0] != '\0')
        av_dict_set(&st->metadata, "title", title, 0);

    st->start_time = 0;
    st->codecpar->codec_type = AVMEDIA_TYPE_AUDIO;
    st->codecpar->codec_id = AV_CODEC_ID_ADPCM_PSX;
    st->codecpar->ch_layout.nb_channels = channels;
    st->codecpar->sample_rate = rate;
    st->codecpar->block_align = align * channels;
    st->codecpar->bit_rate = 16LL * channels * 8 * rate / 28;

    avpriv_set_pts_info(st, 64, 1, st->codecpar->sample_rate);

    avio_seek(pb, 0x800, SEEK_SET);

    return 0;
}

const FFInputFormat ff_visa_demuxer = {
    .p.name         = "visa",
    .p.long_name    = NULL_IF_CONFIG_SMALL("Konami P2BT/MOVE/VISA"),
    .p.flags        = AVFMT_GENERIC_INDEX,
    .p.extensions   = "p2bt,move,visa",
    .read_probe     = read_probe,
    .read_header    = read_header,
    .read_packet    = ff_pcm_read_packet,
};
