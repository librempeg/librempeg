/*
 * This file is part of FFmpeg.
 *
 * FFmpeg is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * FFmpeg is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with FFmpeg; if not, write to the Free Software
 * Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA
 */

#include <stdio.h>
#include <string.h>

#include "config_components.h"
#include "libavcodec/avcodec.h"

/* Regenerate the 25 Hz I/P/B VOPs (in decode order) with:
 * ffmpeg -f lavfi -i color=c=black:s=32x32:r=25 -vf setpts=PTS+24 \
 *        -frames:v 3 -bf 1 -g 10 -c:v mpeg4 -threads 1 -flags +bitexact \
 *        -f m4v first.m4v
 * The luma stride must be at least 24 for the decoder scratch buffers. */
static const uint8_t i_vop[] = { /* tick 24, with VOL */
    0x00, 0x00, 0x01, 0xb0, 0xf1, 0x00, 0x00, 0x01, 0xb5, 0xa9,
    0x13, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01, 0x20, 0x08,
    0xd4, 0x8d, 0x08, 0x00, 0xcd, 0x01, 0x04, 0x04, 0x14, 0x18,
    0x3f, 0x00, 0x00, 0x01, 0xb3, 0x00, 0x10, 0x07, 0x00, 0x00,
    0x01, 0xb6, 0x1c, 0x60, 0x51, 0x82, 0x3d, 0xb7, 0xf1, 0xb6,
    0xdf, 0xc6, 0xdb, 0x7f, 0x1b, 0x6d, 0xfb,
};
static const uint8_t p_vop[] = { /* tick 26 */
    0x00, 0x00, 0x01, 0xb6, 0x68, 0x78, 0x11, 0xf7,
};
static const uint8_t b_vop[] = { /* tick 25 */
    0x00, 0x00, 0x01, 0xb6, 0xa8, 0x30, 0x32, 0x5f,
};

/* A 40 Hz VOL truncated in the picture dimensions. */
static const uint8_t truncated_vol[] = {
    0x00, 0x00, 0x01, 0x20, 0x00, 0x84, 0x40, 0x0a, 0x20,
};

/* 40 Hz I-VOP at tick 39, generated like i_vop with r=40, PTS+39,
 * one frame and no B-frames. */
static const uint8_t next_vop[] = {
    0x00, 0x00, 0x01, 0xb0, 0x01, 0x00, 0x00, 0x01, 0xb5, 0x89,
    0x13, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01, 0x20, 0x00,
    0xc4, 0x8d, 0x88, 0x01, 0x45, 0x01, 0x04, 0x04, 0x14, 0x63,
    0x00, 0x00, 0x01, 0xb3, 0x00, 0x10, 0x07, 0x00, 0x00, 0x01,
    0xb6, 0x19, 0xf0, 0x28, 0xc1, 0x1e, 0xdb, 0xf8, 0xdb, 0x6f,
    0xe3, 0x6d, 0xbf, 0x8d, 0xb6, 0xfd,
};

enum { VOP_OFFSET = 37 }; /* Start of the I-VOP in next_vop. */

static int test_decoder_clock(int first_vol)
{
    static const struct TestPacket {
        const uint8_t *data;
        int size;
        int64_t pts;
    } pending_b[] = {
        { i_vop, sizeof(i_vop), 24 },
        { p_vop, sizeof(p_vop), 26 },
        { truncated_vol, sizeof(truncated_vol), AV_NOPTS_VALUE },
        { b_vop, sizeof(b_vop), 25 },
        { NULL },
    }, first_i[] = {
        { truncated_vol, sizeof(truncated_vol), AV_NOPTS_VALUE },
        { next_vop + VOP_OFFSET, sizeof(next_vop) - VOP_OFFSET, 39 },
        { NULL },
    };
    const struct TestPacket *in = first_vol ? first_i : pending_b;
    const int expected_frames = first_vol ? 1 : 3;
    const int expected_pts = first_vol ? 39 : 25;
    const enum AVPictureType expected_type = first_vol ? AV_PICTURE_TYPE_I : AV_PICTURE_TYPE_B;
    const AVCodec *decoder = avcodec_find_decoder(AV_CODEC_ID_MPEG4);
    AVCodecContext *ctx = avcodec_alloc_context3(decoder);
    AVPacket *pkt = av_packet_alloc();
    AVFrame *frame = av_frame_alloc();
    int frames = 0, saw_picture = 0, result = 1;

    if (!decoder || !ctx || !pkt || !frame)
        goto end;

    if (first_vol) {
        /* Dimensions supplied by the container before the first VOL. */
        ctx->width  = 32;
        ctx->height = 32;
    }
    ctx->thread_count = 1;
    if (avcodec_open2(ctx, decoder, NULL) < 0)
        goto end;

    for (;; in++) {
        int ret;

        if (in->data) {
            if (av_new_packet(pkt, in->size) < 0)
                goto end;
            memcpy(pkt->data, in->data, in->size);
            pkt->pts = in->pts;
        }
        ret = avcodec_send_packet(ctx, in->data ? pkt : NULL);
        av_packet_unref(pkt);
        if (in->data == truncated_vol) {
            if (!ret)
                ret = avcodec_receive_frame(ctx, frame);
            if (ret != AVERROR_INVALIDDATA || ctx->framerate.num != 40) {
                fprintf(stderr, "Expected a rejected VOL with a public clock of 40 Hz\n");
                goto end;
            }
            if (!first_vol) /* Simulate parser read-ahead. */
                ctx->framerate = (AVRational){ 50, 1 };
            continue;
        }
        if (ret < 0)
            goto end;

        while ((ret = avcodec_receive_frame(ctx, frame)) >= 0) {
            frames++;
            saw_picture |= frame->pict_type == expected_type && frame->pts == expected_pts;
            av_frame_unref(frame);
        }
        if (ret != (in->data ? AVERROR(EAGAIN) : AVERROR_EOF))
            goto end;
        if (!in->data)
            break;
        if (in->data == i_vop && ctx->framerate.num != 25) {
            fprintf(stderr, "Expected the accepted VOL to export 25 Hz\n");
            goto end;
        }
    }

    if (frames == expected_frames && saw_picture)
        result = 0;
    else
        fprintf(stderr, "Expected %d frames including the picture at tick %d (got %d)\n",
                expected_frames, expected_pts, frames);

end:
    av_frame_free(&frame);
    av_packet_free(&pkt);
    avcodec_free_context(&ctx);
    return result;
}

#if CONFIG_MPEG4VIDEO_PARSER
static int parse_packet(AVCodecParserContext *parser, AVCodecContext *ctx,
                        const uint8_t *data, int size)
{
    uint8_t buf[FFMAX(sizeof(i_vop), sizeof(next_vop)) + AV_INPUT_BUFFER_PADDING_SIZE] = { 0 };
    uint8_t *out;
    int out_size, ret;

    if (size > sizeof(buf) - AV_INPUT_BUFFER_PADDING_SIZE)
        return 1;
    memcpy(buf, data, size);
    ret = av_parser_parse2(parser, ctx, &out, &out_size, buf, size,
                           AV_NOPTS_VALUE, AV_NOPTS_VALUE, 0);
    return ret != size || out_size != size;
}

static int test_parser_clock(int complete_vol)
{
    const int offset = complete_vol ? 0 : VOP_OFFSET;
    AVCodecContext *ctx = avcodec_alloc_context3(NULL);
    AVCodecParserContext *parser = av_parser_init(AV_CODEC_ID_MPEG4);
    int result = 1;

    if (!ctx || !parser)
        goto end;
    ctx->codec_id = AV_CODEC_ID_MPEG4;
    parser->flags = PARSER_FLAG_COMPLETE_FRAMES | PARSER_FLAG_USE_CODEC_TS;
    if (parse_packet(parser, ctx, i_vop, sizeof(i_vop)) ||
        (!complete_vol && parse_packet(parser, ctx, truncated_vol, sizeof(truncated_vol))) ||
        parse_packet(parser, ctx, next_vop + offset, sizeof(next_vop) - offset))
        goto end;

    /* Tick 39 at 40 Hz in the parser's 1/1200000 time base. */
    if (parser->pts != 1170000) {
        fprintf(stderr, "Unexpected parser PTS after %s VOL: %lld\n",
                complete_vol ? "complete" : "rejected", (long long)parser->pts);
        goto end;
    }
    result = 0;
end:
    av_parser_close(parser);
    avcodec_free_context(&ctx);
    return result;
}
#endif

int main(void)
{
    int ret = test_decoder_clock(0);
    ret |= test_decoder_clock(1);
#if CONFIG_MPEG4VIDEO_PARSER
    ret |= test_parser_clock(0);
    ret |= test_parser_clock(1);
#endif
    return ret;
}
