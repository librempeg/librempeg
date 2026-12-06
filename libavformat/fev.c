/*
 * FEV demuxer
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

#include "libavutil/bswap.h"
#include "libavutil/intreadwrite.h"
#include "libavutil/mem.h"
#include "avformat.h"
#include "avio_internal.h"
#include "demux.h"
#include "internal.h"

typedef struct FEVDemuxContext {
    int nb_banks;
    int current_stream;
} FEVDemuxContext;

static int read_probe(const AVProbeData *p)
{
    if (AV_RB32(p->buf) != MKBETAG('R','I','F','F'))
        return 0;

    if (p->buf_size < 12)
        return 0;
    if (AV_RB32(p->buf+8) != MKBETAG('F','E','V',' '))
        return 0;

    return AVPROBE_SCORE_MAX;
}

typedef struct FEVStream {
    int64_t start_offset;
    int64_t stop_offset;
    int64_t data_offset;
    int is_primary;
    int index;

    AVFormatContext *xctx;
    AVFormatContext *parent;
    FFIOContext apb;
} FEVStream;

static int sort_streams(const void *a, const void *b)
{
    const AVStream *const *s1p = a;
    const AVStream *const *s2p = b;
    const AVStream *s1 = *s1p;
    const AVStream *s2 = *s2p;
    const FEVStream *fs1 = s1->priv_data;
    const FEVStream *fs2 = s2->priv_data;

    return FFDIFFSIGN(fs1->start_offset, fs2->start_offset);
}

static int read_data(void *opaque, uint8_t *buf, int buf_size)
{
    FEVStream *fst = opaque;
    AVFormatContext *s = fst->parent;
    AVIOContext *pb = s->pb;

    return avio_read(pb, buf, buf_size);
}

static int64_t seek_data(void *opaque, int64_t offset, int whence)
{
    FEVStream *fst = opaque;
    AVFormatContext *s = fst->parent;
    AVIOContext *pb = s->pb;

    return avio_seek(pb, offset + fst->start_offset, whence);
}

static int read_header(AVFormatContext *s)
{
    int64_t first_start_offset, sndh_offset = 0, sndh_size = 0;
    int ret, version, entry_size, nb_streams;
    FEVDemuxContext *fev = s->priv_data;
    uint32_t chunk, size;
    AVIOContext *pb = s->pb;

    avio_skip(pb, 20);
    version = avio_rl32(pb);
    avio_seek(pb, 12, SEEK_SET);

    while (!avio_feof(pb)) {
        chunk = avio_rb32(pb);
        size = avio_rl32(pb);
        if (chunk == MKBETAG('L','I','S','T'))
            break;
        avio_skip(pb, size);
    }

    chunk = avio_rb32(pb);
    if (chunk != MKBETAG('P','R','O','J'))
        return AVERROR_INVALIDDATA;
    chunk = avio_rb32(pb);
    if (chunk != MKBETAG('B','N','K','I'))
        return AVERROR_INVALIDDATA;
    size = avio_rl32(pb);
    avio_skip(pb, size);

    do {
        if (chunk == 0xFFFFFFFF || size == 0xFFFFFFFF)
            return AVERROR_INVALIDDATA;

        chunk = avio_rb32(pb);
        size = avio_rl32(pb);

        if (chunk == MKBETAG('L','I','S','T') && size > 12) {
            avio_skip(pb, 4);
            if (avio_rb32(pb) == MKBETAG('S','N','D','H')) {
                sndh_size = avio_rl32(pb);
                sndh_offset = avio_tell(pb);
                if (sndh_size == 0)
                    return AVERROR_INVALIDDATA;
            } else {
                avio_skip(pb, size - 8);
            }
        } else if (chunk == MKBETAG('S','N','D','H')) {
            sndh_offset = avio_tell(pb);
            sndh_size = size;
            if (sndh_size == 0)
                return AVERROR_INVALIDDATA;
        } else {
            avio_skip(pb, size);
        }
    } while (!avio_feof(pb) && sndh_offset == 0);

    if (sndh_offset == 0)
        return AVERROR_INVALIDDATA;

    entry_size = (version <= 0x28) ? 4 : 8;
    if (sndh_size < 4 + entry_size)
        return AVERROR_INVALIDDATA;
    fev->nb_banks = (sndh_size - 4) / entry_size;
    avio_skip(pb, 4);

    for (int n = 0; n < fev->nb_banks; n++) {
        FEVStream *fst;
        AVStream *st;

        if (avio_feof(pb))
            break;

        fst = av_mallocz(sizeof(*fst));
        if (!fst)
            return AVERROR(ENOMEM);

        if (entry_size == 8) {
            fst->start_offset = avio_rl32(pb);
            fst->stop_offset = avio_rl32(pb);
            fst->stop_offset += fst->start_offset;
            fst->is_primary = 1;
            fst->index = 0;
        } else {
            return AVERROR_PATCHWELCOME;
        }

        st = avformat_new_stream(s, NULL);
        if (!st)
            return AVERROR(ENOMEM);

        st->priv_data = fst;
        st->codecpar->codec_type = AVMEDIA_TYPE_AUDIO;
    }

    if (s->nb_streams == 0)
        return AVERROR_INVALIDDATA;

    qsort(s->streams, s->nb_streams, sizeof(AVStream *), sort_streams);
    for (int n = 0; n < s->nb_streams; n++) {
        AVStream *st = s->streams[n];

        st->index = n;
    }

    nb_streams = s->nb_streams;
    for (int i = 0; i < nb_streams; i++) {
        AVStream *st = s->streams[i];
        FEVStream *fst = st->priv_data;

        if (!(fst->xctx = avformat_alloc_context()))
            return AVERROR(ENOMEM);

        if ((ret = ff_copy_whiteblacklists(fst->xctx, s)) < 0) {
            avformat_free_context(fst->xctx);
            fst->xctx = NULL;

            return ret;
        }

        ffio_init_context(&fst->apb, NULL, 0, 0, fst,
                          read_data, NULL, seek_data);

        fst->xctx->flags = AVFMT_FLAG_CUSTOM_IO | AVFMT_FLAG_GENPTS;
        fst->xctx->probesize = 0;
        fst->xctx->max_analyze_duration = 0;
        fst->xctx->interrupt_callback = s->interrupt_callback;
        fst->xctx->pb = &fst->apb.pub;
        fst->xctx->io_open = NULL;
        fst->xctx->skip_initial_bytes = 0;
        fst->parent = s;

        avio_seek(pb, fst->start_offset, SEEK_SET);
        ret = avformat_open_input(&fst->xctx, "", NULL, NULL);
        if (ret < 0)
            continue;

        for (int sn = 0; sn < fst->xctx->nb_streams; sn++) {
            if (sn > 0) {
                FEVStream *nfst;

                nfst = av_mallocz(sizeof(*nfst));
                if (!fst)
                    return AVERROR(ENOMEM);

                st = avformat_new_stream(s, NULL);
                if (!st)
                    return AVERROR(ENOMEM);

                nfst->start_offset = fst->start_offset;
                nfst->stop_offset = fst->stop_offset;
                nfst->parent = fst->parent;
                nfst->xctx = fst->xctx;
                nfst->index = sn;

                st->priv_data = nfst;
            } else {
                st->priv_data = fst;
            }

            st->codecpar->codec_type = AVMEDIA_TYPE_AUDIO;
            st->id = fst->xctx->streams[sn]->id;
            st->duration = fst->xctx->streams[sn]->duration;
            st->time_base = fst->xctx->streams[sn]->time_base;
            st->start_time = fst->xctx->streams[sn]->start_time;
            st->pts_wrap_bits = fst->xctx->streams[sn]->pts_wrap_bits;

            ret = avcodec_parameters_copy(st->codecpar, fst->xctx->streams[sn]->codecpar);
            if (ret < 0)
                return ret;

            ret = av_dict_copy(&st->metadata, fst->xctx->streams[sn]->metadata, 0);
            if (ret < 0)
                return ret;

            ffstream(st)->request_probe = 0;
            ffstream(st)->need_parsing = AVSTREAM_PARSE_HEADERS;

            if (sn > 0) {
                FEVStream *nfst = st->priv_data;

                nfst->data_offset = avio_tell(pb);
            } else {
                fst->data_offset = avio_tell(pb);
            }
        }
    }

    {
        AVStream *st = s->streams[0];
        FEVStream *fst = st->priv_data;

        first_start_offset = fst->data_offset;
    }

    avio_seek(pb, first_start_offset, SEEK_SET);

    return 0;
}

static int read_packet(AVFormatContext *s, AVPacket *pkt)
{
    FEVDemuxContext *fev = s->priv_data;
    AVIOContext *pb = s->pb;
    int ret = AVERROR_EOF;
    int do_seek = 0;
    FEVStream *fst;
    AVStream *st;

redo:
    if (avio_feof(pb))
        return AVERROR_EOF;

    if (fev->current_stream >= s->nb_streams)
        return AVERROR_EOF;

    st = s->streams[fev->current_stream];
    fst = st->priv_data;
    if (do_seek)
        avio_seek(pb, fst->data_offset, SEEK_SET);

    if (avio_tell(pb) >= fst->stop_offset) {
        do_seek = 1;
        fev->current_stream++;
        goto redo;
    }

    if (fst->xctx) {
        ret = av_read_frame(fst->xctx, pkt);

        for (int n = 0; n < s->nb_streams; n++) {
            AVStream *nst = s->streams[n];
            FEVStream *nfst = nst->priv_data;

            if (nfst->xctx != fst->xctx)
                continue;

            if (pkt->stream_index == nst->index) {
                pkt->stream_index = nst->index;
                break;
            }
        }
    } else {
        fev->current_stream++;
        goto redo;
    }
    if (ret == AVERROR_EOF) {
        fev->current_stream++;
        goto redo;
    }

    return ret;
}

static int read_seek(AVFormatContext *s, int stream_index,
                     int64_t ts, int flags)
{
    FEVDemuxContext *fev = s->priv_data;
    FEVStream *fst;
    AVStream *st;

    fev->current_stream = av_clip(stream_index, 0, s->nb_streams-1);
    st = s->streams[fev->current_stream];
    fst = st->priv_data;

    return av_seek_frame(fst->xctx, fst->index, ts, flags);
}

static int read_close(AVFormatContext *s)
{
    for (int i = 0; i < s->nb_streams; i++) {
        AVStream *st = s->streams[i];
        FEVStream *fst = st->priv_data;

        if (fst->is_primary)
            avformat_close_input(&fst->xctx);
    }

    return 0;
}

const FFInputFormat ff_fev_demuxer = {
    .p.name         = "fev",
    .p.long_name    = NULL_IF_CONFIG_SMALL("RIFF FEV Bank"),
    .flags_internal = FF_INFMT_FLAG_INIT_CLEANUP,
    .p.flags        = AVFMT_GENERIC_INDEX,
    .p.extensions   = "bank",
    .priv_data_size = sizeof(FEVDemuxContext),
    .read_probe     = read_probe,
    .read_header    = read_header,
    .read_packet    = read_packet,
    .read_seek      = read_seek,
    .read_close     = read_close,
};
