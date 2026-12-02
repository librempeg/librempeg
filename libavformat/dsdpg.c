/*
 * Nintendo DS DPG demuxer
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

#include "avformat.h"
#include "demux.h"
#include "avio_internal.h"
#include "internal.h"

#define DPG_HEADER_SIZE_V0 0x24
#define DPG_HEADER_SIZE_V4 0x34

typedef struct DSDPGDemuxContext {
    int64_t audio_pos;
    int64_t audio_end;
    int64_t video_pos;
    int64_t video_end;
    int audio_index;
    int video_index;
} DSDPGDemuxContext;

static int read_probe(const AVProbeData *p)
{
    if (p->buf_size < DPG_HEADER_SIZE_V0)
        return 0;

    if (memcmp(p->buf, "DPG", 3) || p->buf[3] < '0' || p->buf[3] > '4')
        return 0;
    if (AV_RL32(p->buf + 20) < DPG_HEADER_SIZE_V0 ||
        AV_RL32(p->buf + 28) < DPG_HEADER_SIZE_V0)
        return 0;
    if (AV_RL32(p->buf + 32) == 0)
        return 0;

    return AVPROBE_SCORE_MAX;
}

static int read_header(AVFormatContext *s)
{
    int64_t frames, audio_off, audio_size, video_off, video_size;
    int fps_raw, rate, channels, version, ret;
    DSDPGDemuxContext *c = s->priv_data;
    uint8_t hdr[DPG_HEADER_SIZE_V4];
    AVStream *vst, *ast = NULL;
    AVIOContext *pb = s->pb;
    AVRational fps;

    if ((ret = ffio_read_size(pb, hdr, DPG_HEADER_SIZE_V0)) < 0)
        return ret;
    version = hdr[3] - '0';

    frames     = AV_RL32(hdr +  4);
    fps_raw    = AV_RL32(hdr +  8);
    rate       = AV_RL32(hdr + 12);
    channels   = AV_RL32(hdr + 16);
    audio_off  = AV_RL32(hdr + 20);
    audio_size = AV_RL32(hdr + 24);
    video_off  = AV_RL32(hdr + 28);
    video_size = AV_RL32(hdr + 32);

    if (!video_size || video_off < DPG_HEADER_SIZE_V0)
        return AVERROR_INVALIDDATA;

    if (fps_raw < 0 || rate < 0 || channels < 0)
        return AVERROR_INVALIDDATA;

    if (version >= 2) {
        fps = fps_raw ? (AVRational){ fps_raw, 256 } : (AVRational){ 15, 1 };
    } else {
        fps = fps_raw ? (AVRational){ fps_raw, 1 } : (AVRational){ 15, 1 };
    }

    vst = avformat_new_stream(s, NULL);
    if (!vst)
        return AVERROR(ENOMEM);

    vst->start_time = 0;
    vst->nb_frames = vst->duration = frames;
    vst->codecpar->codec_type = AVMEDIA_TYPE_VIDEO;
    vst->codecpar->codec_id = AV_CODEC_ID_MPEG1VIDEO;
    ffstream(vst)->need_parsing = AVSTREAM_PARSE_FULL_RAW;
    vst->avg_frame_rate = fps;

    avpriv_set_pts_info(vst, 64, fps.den, fps.num);

    c->video_index = vst->index;

    if (audio_size && rate) {
        ast = avformat_new_stream(s, NULL);
        if (!ast)
            return AVERROR(ENOMEM);

        ast->start_time = 0;
        ast->codecpar->codec_type = AVMEDIA_TYPE_AUDIO;
        ast->codecpar->codec_id = AV_CODEC_ID_MP2;
        ast->codecpar->sample_rate = rate;
        ast->codecpar->ch_layout.nb_channels = channels ? channels : 2;
        ffstream(ast)->need_parsing = AVSTREAM_PARSE_FULL_RAW;

        avpriv_set_pts_info(ast, 64, 1, rate);

        c->audio_index = ast->index;
    } else {
        c->audio_index = -1;
    }

    c->audio_pos = audio_off;
    c->audio_end = audio_off + audio_size;
    c->video_pos = video_off;
    c->video_end = video_off + video_size;

    avio_seek(pb, c->audio_index >= 0 ? FFMIN(c->audio_pos, c->video_pos) : c->video_pos, SEEK_SET);

    return 0;
}

static int read_packet(AVFormatContext *s, AVPacket *pkt)
{
    DSDPGDemuxContext *c = s->priv_data;
    AVIOContext *pb = s->pb;
    int ret, index, size;
    int64_t pos;

    if (avio_feof(pb))
        return AVERROR_EOF;

    pos = avio_tell(pb);
    if (c->audio_index >= 0 &&
        pos >= c->audio_pos && pos < c->audio_end) {
        index = c->audio_index;
        size = FFMIN(4096, c->audio_end - pos);
    } else if (pos >= c->video_pos && pos < c->video_end) {
        index = c->video_index;
        size = FFMIN(4096, c->video_end - pos);
    } else {
        return AVERROR_EOF;
    }

    if ((ret = av_get_packet(pb, pkt, size)) < 0)
        return ret;

    pkt->pos = pos;
    pkt->stream_index = index;
    if (index == c->video_index)
        pkt->duration = 1;

    return 0;
}

const FFInputFormat ff_dsdpg_demuxer = {
    .p.name         = "dsdpg",
    .p.long_name    = NULL_IF_CONFIG_SMALL("DPG (Nintendo DS DPG)"),
    .p.flags        = AVFMT_GENERIC_INDEX,
    .p.extensions   = "dpg",
    .priv_data_size = sizeof(DSDPGDemuxContext),
    .read_probe     = read_probe,
    .read_header    = read_header,
    .read_packet    = read_packet,
};
