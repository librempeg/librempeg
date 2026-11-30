/*
 * MusyX ESMP demuxer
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
    if (AV_RB32(p->buf) != MKBETAG('E','S','M','P'))
        return 0;

    if (p->buf_size < 10)
        return 0;
    if (AV_RN16(p->buf+4) == 0)
        return 0;
    if (AV_RN16(p->buf+6) == 0)
        return 0;
    if (AV_RN16(p->buf+8) == 0)
        return 0;

    return AVPROBE_SCORE_MAX;
}

static int read_header(AVFormatContext *s)
{
    AVIOContext *pb = s->pb;
    int rate, channels, ret;
    AVStream *st;

    avio_skip(pb, 4);
    channels = avio_rl16(pb);
    avio_skip(pb, 2);
    rate = avio_rl16(pb);
    if (rate <= 0 || channels <= 0 || channels >= INT_MAX/8)
        return AVERROR_INVALIDDATA;

    st = avformat_new_stream(s, NULL);
    if (!st)
        return AVERROR(ENOMEM);

    st->start_time = 0;
    st->codecpar->codec_type = AVMEDIA_TYPE_AUDIO;
    st->codecpar->codec_id = AV_CODEC_ID_ADPCM_NDSP_LE;
    st->codecpar->ch_layout.nb_channels = channels;
    st->codecpar->sample_rate = rate;
    st->codecpar->block_align = 8 * channels;
    st->codecpar->bit_rate = 8LL * channels * 8 * rate / 14;

    avpriv_set_pts_info(st, 64, 1, st->codecpar->sample_rate);

    avio_seek(pb, avio_size(pb) - (16 + 32 * channels), SEEK_SET);
    if ((ret = ff_get_extradata(s, st->codecpar, pb, 32 * st->codecpar->ch_layout.nb_channels)) < 0)
        return ret;
    avio_seek(pb, 0x34, SEEK_SET);

    return 0;
}

static int read_packet(AVFormatContext *s, AVPacket *pkt)
{
    AVIOContext *pb = s->pb;
    int64_t stream_end = avio_size(pb) - (16 + 32 * s->streams[0]->codecpar->ch_layout.nb_channels);
    int64_t pos = avio_tell(pb);
    int ret, size;

    size = FFMIN(ff_pcm_default_packet_size(s->streams[0]->codecpar), stream_end - pos);
    if (size <= 0)
        return AVERROR_EOF;

    ret = av_get_packet(s->pb, pkt, size);
    pkt->flags &= ~AV_PKT_FLAG_CORRUPT;
    pkt->stream_index = 0;

    return ret;
}

const FFInputFormat ff_esmp_demuxer = {
    .p.name         = "esmp",
    .p.long_name    = NULL_IF_CONFIG_SMALL("MusyX ESMP"),
    .p.flags        = AVFMT_GENERIC_INDEX,
    .p.extensions   = "esmp",
    .read_probe     = read_probe,
    .read_header    = read_header,
    .read_packet    = read_packet,
};
