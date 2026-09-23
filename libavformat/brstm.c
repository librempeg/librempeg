/*
 * BRSTM demuxer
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

#include "libavutil/intreadwrite.h"
#include "libavutil/mem.h"
#include "libavcodec/bytestream.h"
#include "avformat.h"
#include "avio_internal.h"
#include "demux.h"
#include "internal.h"

typedef struct BRSTMCoeffOffset {
    uint8_t  channel;
    uint32_t offset;
} BRSTMCoeffOffset;

typedef struct BRSTMDemuxContext {
    uint32_t    block_size;
    uint32_t    block_count;
    uint32_t    current_block;
    uint32_t    samples_per_block;
    uint32_t    last_block_used_bytes;
    uint32_t    last_block_size;
    uint32_t    last_block_samples;
    int64_t     data_start;
    uint8_t     table[256 * 32];
    uint8_t     *adpc;
    BRSTMCoeffOffset offsets[256];
    int         little_endian;
} BRSTMDemuxContext;

static int probe(const AVProbeData *p)
{
    if (AV_RL32(p->buf) == MKTAG('R','S','T','M') &&
        (AV_RL16(p->buf + 4) == 0xFFFE ||
         AV_RL16(p->buf + 4) == 0xFEFF))
        return AVPROBE_SCORE_MAX / 3 * 2;
    return 0;
}

static int probe_bfstm(const AVProbeData *p)
{
    if ((AV_RL32(p->buf) == MKTAG('F','S','T','M') ||
         AV_RL32(p->buf) == MKTAG('C','S','T','M')) &&
        (AV_RL16(p->buf + 4) == 0xFFFE ||
         AV_RL16(p->buf + 4) == 0xFEFF))
        return AVPROBE_SCORE_MAX / 3 * 2;
    return 0;
}

static int read_close(AVFormatContext *s)
{
    BRSTMDemuxContext *b = s->priv_data;

    av_freep(&b->adpc);

    return 0;
}

static int sort_offsets(const void *a, const void *b)
{
    const BRSTMCoeffOffset *s1 = a;
    const BRSTMCoeffOffset *s2 = b;
    return FFDIFFSIGN(s1->offset, s2->offset);
}

static av_always_inline unsigned int read16(AVFormatContext *s)
{
    BRSTMDemuxContext *b = s->priv_data;
    if (b->little_endian)
        return avio_rl16(s->pb);
    else
        return avio_rb16(s->pb);
}

static av_always_inline unsigned int read32(AVFormatContext *s)
{
    BRSTMDemuxContext *b = s->priv_data;
    if (b->little_endian)
        return avio_rl32(s->pb);
    else
        return avio_rb32(s->pb);
}

static int read_header(AVFormatContext *s)
{
    int bom, major = -1, minor = -1, codec, orig_codec, chunk, nb_channels, rate;
    const int bfstm = !strcmp("bfstm", s->iformat->name);
    int64_t duration, h1offset, pos, toffset;
    BRSTMDemuxContext *b = s->priv_data;
    uint32_t size, asize, start = 0;
    AVIOContext *pb = s->pb;
    AVStream *st;
    int loop = 0;

    avio_skip(pb, 4);
    bom = avio_rb16(pb);
    if (bom != 0xFEFF && bom != 0xFFFE) {
        av_log(s, AV_LOG_ERROR, "invalid byte order: %X\n", bom);
        return AVERROR_INVALIDDATA;
    }

    if (bom == 0xFFFE)
        b->little_endian = 1;

    if (!bfstm) {
        major = avio_r8(pb);
        minor = avio_r8(pb);
        avio_skip(pb, 4); // size of file
        size = read16(s);
        if (size < 14)
            return AVERROR_INVALIDDATA;

        avio_skip(pb, size - 14);
        pos = avio_tell(pb);
        if (avio_rl32(pb) != MKTAG('H','E','A','D'))
            return AVERROR_INVALIDDATA;
    } else {
        uint32_t info_offset = 0;
        uint16_t section_count, header_size, i;

        header_size = read16(s); // 6

        avio_skip(pb, 4); // Unknown constant 0x00030000
        avio_skip(pb, 4); // size of file
        section_count = read16(s);
        avio_skip(pb, 2); // padding
        for (i = 0; avio_tell(pb) < header_size
                    && !(start && info_offset)
                    && i < section_count; i++) {
            uint16_t flag = read16(s);
            avio_skip(pb, 2);
            switch (flag) {
            case 0x4000:
                info_offset = read32(s);
                /*info_size =*/ read32(s);
                break;
            case 0x4001:
                avio_skip(pb, 4); // seek offset
                avio_skip(pb, 4); // seek size
                break;
            case 0x4002:
                start = read32(s) + 8;
                avio_skip(pb, 4); //data_size = read32(s);
                break;
            case 0x4003:
                avio_skip(pb, 4); // REGN offset
                avio_skip(pb, 4); // REGN size
                break;
            }
        }

        if (!info_offset || !start)
            return AVERROR_INVALIDDATA;

        avio_skip(pb, info_offset - avio_tell(pb));
        pos = avio_tell(pb);
        if (avio_rl32(pb) != MKTAG('I','N','F','O'))
            return AVERROR_INVALIDDATA;
    }

    if (major == 0 && minor == 1) {
        avio_skip(pb, 4);
        orig_codec = codec = avio_r8(pb);

        switch (codec) {
        case 0: codec = AV_CODEC_ID_PCM_S8_PLANAR;    break;
        case 1: codec = b->little_endian ?
                        AV_CODEC_ID_PCM_S16LE_PLANAR :
                        AV_CODEC_ID_PCM_S16BE_PLANAR; break;
        case 2: codec = b->little_endian ?
                        AV_CODEC_ID_ADPCM_NDSP_LE :
                        AV_CODEC_ID_ADPCM_NDSP;       break;
        default:
            avpriv_request_sample(s, "codec %d", codec);
            return AVERROR_PATCHWELCOME;
        }
    } else {
        size = read32(s);
        if (size < 40)
            return AVERROR_INVALIDDATA;
        avio_skip(pb, 4); // unknown
        h1offset = read32(s);
        if (h1offset > size)
            return AVERROR_INVALIDDATA;
        avio_skip(pb, 12);
        toffset = read32(s) + 16LL;
        if (toffset > size)
            return AVERROR_INVALIDDATA;

        avio_skip(pb, pos + h1offset + 8 - avio_tell(pb));

        orig_codec = codec = avio_r8(pb);

        switch (codec) {
        case 0: codec = AV_CODEC_ID_PCM_S8_PLANAR;    break;
        case 1: codec = b->little_endian ?
                        AV_CODEC_ID_PCM_S16LE_PLANAR :
                        AV_CODEC_ID_PCM_S16BE_PLANAR; break;
        case 2: codec = b->little_endian ?
                        AV_CODEC_ID_ADPCM_THP_LE :
                        AV_CODEC_ID_ADPCM_THP;        break;
        default:
            avpriv_request_sample(s, "codec %d", codec);
            return AVERROR_PATCHWELCOME;
        }
    }

    loop = avio_r8(pb); // loop flag
    nb_channels = avio_r8(pb);
    if (nb_channels <= 0)
        return AVERROR_INVALIDDATA;

    avio_skip(pb, 1); // padding

    rate = bfstm ? read32(s) : read16(s);
    if (rate <= 0)
        return AVERROR_INVALIDDATA;

    if (!bfstm)
        avio_skip(pb, 2); // padding

    if (loop) {
        if (av_dict_set_int(&s->metadata, "loop_start",
                            av_rescale(read32(s), AV_TIME_BASE, rate), 0) < 0)
            return AVERROR(ENOMEM);
    } else {
        avio_skip(pb, 4);
    }

    duration = read32(s);

    if (!bfstm)
        start = read32(s);
    b->current_block = 0;
    b->block_count = read32(s);
    if (b->block_count > UINT16_MAX) {
        av_log(s, AV_LOG_WARNING, "too many blocks: %"PRIu32"\n", b->block_count);
        return AVERROR_INVALIDDATA;
    }

    b->block_size = read32(s);
    if (b->block_size > UINT32_MAX / nb_channels)
        return AVERROR_INVALIDDATA;

    b->samples_per_block = read32(s);
    if (!b->samples_per_block)
        return AVERROR_INVALIDDATA;
    b->last_block_used_bytes = read32(s);
    b->last_block_samples = read32(s);
    b->last_block_size = read32(s);
    if (b->last_block_size > UINT32_MAX / nb_channels)
        return AVERROR_INVALIDDATA;
    if (b->last_block_used_bytes > b->last_block_size)
        return AVERROR_INVALIDDATA;

    if (codec == AV_CODEC_ID_ADPCM_THP || codec == AV_CODEC_ID_ADPCM_THP_LE) {
        int ch;

        avio_skip(pb, pos + toffset - avio_tell(pb));
        if (!bfstm)
            toffset = read32(s) + 16LL;
        else
            toffset = toffset + read32(s) + nb_channels * 8 - 8;
        if (toffset > size)
            return AVERROR_INVALIDDATA;

        if (!bfstm) {
            avio_skip(pb, pos + toffset - avio_tell(pb) - 8LL * (nb_channels + 1));
            for (ch = 0; ch < nb_channels; ch++) {
                avio_skip(pb, 4);
                b->offsets[ch].channel = ch;
                b->offsets[ch].offset = read32(s);
            }

            qsort(b->offsets, nb_channels, sizeof(*b->offsets), sort_offsets);
        }

        avio_skip(pb, pos + toffset - avio_tell(pb));

        for (ch = 0; ch < nb_channels; ch++) {
            if (!bfstm)
                avio_skip(pb, pos + 16LL + b->offsets[ch].offset - avio_tell(pb));

            if (avio_read(pb, b->table + ch * 32, 32) != 32)
                return AVERROR_INVALIDDATA;

            if (bfstm)
                avio_skip(pb, 14);
        }
    }

    if (major == 0 && minor == 1) {
        b->data_start = start;
    } else {
        if (size < (avio_tell(pb) - pos))
            return AVERROR_INVALIDDATA;

        avio_skip(pb, size - (avio_tell(pb) - pos));

        while (!avio_feof(pb)) {
            chunk = avio_rl32(pb);
            size  = read32(s);
            if (size < 8)
                return AVERROR_INVALIDDATA;
            size -= 8;
            switch (chunk) {
            case MKTAG('S','E','E','K'):
            case MKTAG('A','D','P','C'):
                if (codec != AV_CODEC_ID_ADPCM_THP &&
                    codec != AV_CODEC_ID_ADPCM_THP_LE)
                    goto skip;

                asize = b->block_count * nb_channels * 4;
                if (size < asize)
                    return AVERROR_INVALIDDATA;
                if (b->adpc) {
                    av_log(s, AV_LOG_WARNING, "skipping additional ADPC chunk\n");
                    goto skip;
                } else {
                    b->adpc = av_mallocz(asize);
                    if (!b->adpc)
                        return AVERROR(ENOMEM);
                    avio_read(pb, b->adpc, asize);
                    if (bfstm && codec != AV_CODEC_ID_ADPCM_THP_LE) {
                        // Big-endian BFSTMs have little-endian SEEK tables
                        // for some strange reason.
                        int16_t *adpc = (int16_t *)b->adpc;

                        for (int i = 0; i < asize/2; i++) {
                            adpc[i] = av_bswap16(adpc[i]);
                        }
                    }
                    avio_skip(pb, size - asize);
                }
                if (b->data_start)
                    goto finish;
                break;
            case MKTAG('D','A','T','A'):
                if (start < avio_tell(pb))
                    return AVERROR_INVALIDDATA;
                avio_skip(pb, start - avio_tell(pb));

                if (bfstm)
                    avio_skip(pb, 24);

                b->data_start = avio_tell(pb);

                if (!bfstm && (major != 1 || minor))
                    avpriv_request_sample(s, "Version %d.%d", major, minor);

                if (b->adpc || (orig_codec != 2))
                    goto finish;

                avio_skip(pb, size);
                break;
            default:
                av_log(s, AV_LOG_WARNING, "skipping unknown chunk: %X\n", chunk);
skip:
                avio_skip(pb, size);
            }
        }

        return AVERROR_EOF;
    }

finish:

    st = avformat_new_stream(s, NULL);
    if (!st)
        return AVERROR(ENOMEM);

    st->start_time = 0;
    st->duration = duration;
    st->codecpar->codec_type = AVMEDIA_TYPE_AUDIO;
    st->codecpar->codec_id = codec;
    st->codecpar->sample_rate = rate;
    st->codecpar->ch_layout.nb_channels = nb_channels;

    avpriv_set_pts_info(st, 64, 1, st->codecpar->sample_rate);

    if (codec == AV_CODEC_ID_ADPCM_NDSP || codec == AV_CODEC_ID_ADPCM_NDSP_LE) {
        avio_skip(pb, 4);

        int ret = ff_alloc_extradata(st->codecpar, nb_channels * 32);
        if (ret < 0)
            return AVERROR(ENOMEM);

        for (int ch = 0; ch < nb_channels; ch++) {
            avio_read(pb, st->codecpar->extradata + ch*32, 32);
            avio_skip(pb, 16);
        }
    }

    return avio_seek(pb, b->data_start, SEEK_SET);
}

static int read_packet(AVFormatContext *s, AVPacket *pkt)
{
    AVIOContext *pb = s->pb;
    AVCodecParameters *par = s->streams[0]->codecpar;
    BRSTMDemuxContext *b = s->priv_data;
    uint32_t samples, size, skip = 0;
    int channels = par->ch_layout.nb_channels;
    int ret, i;

    if (avio_feof(pb))
        return AVERROR_EOF;
    b->current_block++;
    if (b->current_block == b->block_count) {
        size    = b->last_block_used_bytes;
        samples = b->last_block_samples;
        skip    = b->last_block_size - b->last_block_used_bytes;

        if (samples < size * 14 / 8) {
            uint32_t adjusted_size = samples / 14 * 8;
            if (samples % 14)
                adjusted_size += (samples % 14 + 1) / 2 + 1;

            skip += size - adjusted_size;
            size = adjusted_size;
        }
    } else if (b->current_block < b->block_count) {
        size    = b->block_size;
        samples = b->samples_per_block;
    } else {
        return AVERROR_EOF;
    }

    if (par->codec_id == AV_CODEC_ID_ADPCM_THP ||
        par->codec_id == AV_CODEC_ID_ADPCM_THP_LE) {
        uint8_t *dst;

        if (!b->adpc) {
            av_log(s, AV_LOG_ERROR, "adpcm_thp requires ADPC chunk, but none was found.\n");
            return AVERROR_INVALIDDATA;
        }

        if (size > (INT_MAX - 32 - 4) ||
            (32 + 4 + size) > (INT_MAX / channels) ||
            (32 + 4 + size) * channels > INT_MAX - 8)
            return AVERROR_INVALIDDATA;
        if ((ret = av_new_packet(pkt, 8 + (32 + 4 + size) * channels)) < 0)
            return ret;
        dst = pkt->data;
        if (par->codec_id == AV_CODEC_ID_ADPCM_THP_LE) {
            bytestream_put_le32(&dst, size);
            bytestream_put_le32(&dst, samples);
        } else {
            bytestream_put_be32(&dst, size);
            bytestream_put_be32(&dst, samples);
        }
        bytestream_put_buffer(&dst, b->table, 32 * channels);
        bytestream_put_buffer(&dst, b->adpc + 4 * channels *
                                    (b->current_block - 1), 4 * channels);

        for (i = 0; i < channels; i++) {
            ret = ffio_read_size(pb, dst, size);
            dst += size;
            avio_skip(pb, skip);
            if (ret < 0)
                return ret;
        }
        pkt->duration = samples;
    } else {
        size *= channels;
        ret = av_get_packet(pb, pkt, size);
    }

    pkt->stream_index = 0;

    if (ret != size)
        ret = AVERROR_INVALIDDATA;

    return ret;
}

static int read_seek(AVFormatContext *s, int stream_index,
                     int64_t timestamp, int flags)
{
    AVIOContext *pb = s->pb;
    AVStream *st = s->streams[stream_index];
    BRSTMDemuxContext *b = s->priv_data;
    int64_t ret = 0;

    if (timestamp < 0)
        timestamp = 0;
    timestamp /= b->samples_per_block;
    if (timestamp >= b->block_count)
        timestamp = b->block_count - 1;
    ret = avio_seek(pb, b->data_start + timestamp * b->block_size *
                           st->codecpar->ch_layout.nb_channels, SEEK_SET);
    if (ret < 0)
        return ret;

    b->current_block = timestamp;
    avpriv_update_cur_dts(s, st, timestamp * b->samples_per_block);
    return 0;
}

const FFInputFormat ff_brstm_demuxer = {
    .p.name         = "brstm",
    .p.long_name    = NULL_IF_CONFIG_SMALL("BRSTM (Binary Revolution Stream)"),
    .p.extensions   = "brstm",
    .priv_data_size = sizeof(BRSTMDemuxContext),
    .flags_internal = FF_INFMT_FLAG_INIT_CLEANUP,
    .read_probe     = probe,
    .read_header    = read_header,
    .read_packet    = read_packet,
    .read_close     = read_close,
    .read_seek      = read_seek,
};

const FFInputFormat ff_bfstm_demuxer = {
    .p.name         = "bfstm",
    .p.long_name    = NULL_IF_CONFIG_SMALL("BFSTM (Binary Cafe Stream)"),
    .p.extensions   = "bfstm,bcstm",
    .priv_data_size = sizeof(BRSTMDemuxContext),
    .flags_internal = FF_INFMT_FLAG_INIT_CLEANUP,
    .read_probe     = probe_bfstm,
    .read_header    = read_header,
    .read_packet    = read_packet,
    .read_close     = read_close,
    .read_seek      = read_seek,
};
