/*
 * Tecmo GSND demuxer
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

#include "libavutil/channel_layout.h"
#include "libavutil/intreadwrite.h"
#include "libavutil/mem.h"
#include "libavcodec/mathops.h"
#include "avformat.h"
#include "demux.h"
#include "internal.h"

typedef struct GSNDContext {
    AVClass     *class;
    AVIOContext *pb;
    int skip;
} GSNDContext;

static int read_probe(const AVProbeData *p)
{
    if (AV_RB32(p->buf) != MKBETAG('G','S','N','D'))
        return 0;

    return AVPROBE_SCORE_MAX/2;
}

static int read_header(AVFormatContext *s)
{
    int align = 0, codec = 0, sample_rate = 0, channels = 0, ret;
    GSNDContext *gsnd = s->priv_data;
    int64_t duration = 0, offset;
    AVIOContext *pb = s->pb;
    AVStream *st;

    avio_skip(pb, 16);
    offset = avio_rb32(pb);
    avio_seek(pb, offset, SEEK_SET);
    offset = 0;

    while (!avio_feof(pb)) {
        uint32_t chunk_id, chunk_size;

        chunk_id = avio_rb32(pb);
        chunk_size = avio_rb32(pb);
        if (chunk_size < 8)
            break;

        switch (chunk_id) {
        case MKBETAG('D','A','T','A'):
            avio_skip(pb, 4);
            codec = avio_rb32(pb);
            sample_rate = avio_rb32(pb);
            avio_skip(pb, 2);
            channels = avio_rb16(pb);
            avio_skip(pb, 4);
            duration = avio_rb32(pb);
            avio_skip(pb, chunk_size - 32);
            break;
        case MKBETAG('G','C','E','X'):
            offset = avio_tell(pb);
            av_fallthrough;
        default:
            avio_skip(pb, chunk_size - 8);
            break;
        }
    }

    switch (codec) {
    case 4:
        codec = AV_CODEC_ID_ADPCM_NDSP;
        align = 0x20 + 0x8000 * channels;
        gsnd->skip = 0x20;
        break;
    case 8:
        codec = AV_CODEC_ID_ATRAC3;
        align = 0x98 * channels;
        gsnd->skip = 0;
        break;
    case 9:
        codec = AV_CODEC_ID_XMA2;
        align = 2048;
        gsnd->skip = 0;
        break;
    default:
        avpriv_request_sample(s, "codec %02x", codec);
        return AVERROR_PATCHWELCOME;
    }

    if (align <= 0 || sample_rate <= 0 || channels <= 0)
        return AVERROR_INVALIDDATA;

    st = avformat_new_stream(s, NULL);
    if (!st)
        return AVERROR(ENOMEM);

    st->start_time = 0;
    if (duration > 0)
        st->duration = duration;
    st->codecpar->codec_type = AVMEDIA_TYPE_AUDIO;
    st->codecpar->codec_id = codec;
    st->codecpar->sample_rate = sample_rate;
    st->codecpar->ch_layout.nb_channels = channels;
    st->codecpar->block_align = align;

    avpriv_set_pts_info(st, 64, 1, st->codecpar->sample_rate);

    if (codec == AV_CODEC_ID_XMA2) {
        ret = ff_alloc_extradata(st->codecpar, 34);
        if (ret < 0)
            return ret;

        memset(st->codecpar->extradata, 0, st->codecpar->extradata_size);
        AV_WL16(st->codecpar->extradata, (channels+1)/2);
        ffstream(st)->need_parsing = AVSTREAM_PARSE_FULL;
    } else if (codec == AV_CODEC_ID_ATRAC3) {
        ret = ff_alloc_extradata(st->codecpar, 14);
        if (ret < 0)
            return ret;

        AV_WL16(st->codecpar->extradata, 1);
        AV_WL16(st->codecpar->extradata+2, 2048 * channels);
        AV_WL16(st->codecpar->extradata+4, 0);
        AV_WL16(st->codecpar->extradata+6, (align == 0x60 * channels) ? 1 : 0);
        AV_WL16(st->codecpar->extradata+8, (align == 0x60 * channels) ? 1 : 0);
        AV_WL16(st->codecpar->extradata+10, 1);
        AV_WL16(st->codecpar->extradata+12, 0);
    } else if (codec == AV_CODEC_ID_ADPCM_NDSP) {
        st->codecpar->bit_rate = 16LL * channels * 8 * sample_rate / 28;

        if (offset == 0)
            return AVERROR_INVALIDDATA;
        avio_seek(pb, offset + 24, SEEK_SET);
        if ((ret = ff_alloc_extradata(st->codecpar, 32 * channels)) < 0)
            return ret;

        for (int ch = 0; ch < channels; ch++) {
            avio_read(pb, st->codecpar->extradata + ch * 32, 32);
            avio_skip(pb, 16);
        }
    }

    {
        char *gsb_file_name = av_strdup(s->url);
        AVDictionary *tmp = NULL;
        int len;

        if (!gsb_file_name)
            return AVERROR(ENOMEM);

        len = strlen(gsb_file_name);
        if (len > 3) {
            gsb_file_name[len-1] = 'b';
        } else {
            return AVERROR_INVALIDDATA;
        }

        ret = s->io_open(s, &gsnd->pb, gsb_file_name, AVIO_FLAG_READ, &tmp);
        av_freep(&gsb_file_name);
        if (ret < 0)
            return ret;
    }

    return 0;
}

static int read_packet(AVFormatContext *s, AVPacket *pkt)
{
    GSNDContext *gsnd = s->priv_data;
    AVStream *st = s->streams[0];
    AVCodecParameters *par = st->codecpar;
    AVIOContext *pb = gsnd->pb;
    int ret;

    if (avio_feof(pb))
        return AVERROR_EOF;

    avio_skip(pb, gsnd->skip);
    ret = av_get_packet(pb, pkt, par->block_align - gsnd->skip);

    pkt->flags &= ~AV_PKT_FLAG_CORRUPT;
    pkt->stream_index = 0;

    return ret;
}

static int read_seek(AVFormatContext *s, int stream_index,
                     int64_t ts, int flags)
{
    GSNDContext *gsnd = s->priv_data;
    AVIOContext *pb = gsnd->pb;
    const int sti = av_clip(stream_index, 0, s->nb_streams-1);
    AVStream *st = s->streams[sti];
    int64_t pos;

    if (ts < 0)
        ts = 0;

    AVIndexEntry *ie;
    int index;

    index = ff_index_search_timestamp(ffstream(st)->index_entries,
                                      ffstream(st)->nb_index_entries, ts, flags);
    if (index < 0) {
        return AVERROR(EINVAL);
    } else {
        ie = &ffstream(st)->index_entries[index];
    }
    ffstream(st)->cur_dts = ie->timestamp;
    pos = ie->pos;

    avio_seek(pb, pos, SEEK_SET);

    return 0;
}

static int read_close(AVFormatContext *s)
{
    GSNDContext *gsnd = s->priv_data;

    s->io_close2(s, gsnd->pb);

    return 0;
}

const FFInputFormat ff_gsnd_demuxer = {
    .p.name         = "gsnd",
    .p.long_name    = NULL_IF_CONFIG_SMALL("Tecmo GSND"),
    .priv_data_size = sizeof(GSNDContext),
    .p.extensions   = "gsp",
    .p.flags        = AVFMT_GENERIC_INDEX,
    .read_probe     = read_probe,
    .read_header    = read_header,
    .read_packet    = read_packet,
    .read_seek      = read_seek,
    .read_close     = read_close,
};
