/*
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

#include "libavutil/mem.h"
#include "libavutil/opt.h"
#include "audio.h"
#include "formats.h"
#include "avfilter.h"
#include "filters.h"

typedef struct AudioSINCSRCContext {
    const AVClass *class;

    int pass;
    int quality;
    float bandwidth;
    int half;
    int shape;
    int sample_rate;
    int channels;
    int L, M;

    void *coeff;
    void *state;

    int (*src_in)(AVFilterContext *ctx, void *arg, int jobnr, int nb_jobs);
    int (*src_out)(AVFilterContext *ctx, void *arg, int jobnr, int nb_jobs);
    int (*do_src)(AVFilterContext *ctx, void *arg, int jobnr, int nb_jobs);
    int (*nb_input_samples)(AVFilterContext *ctx);

    void (*src_uninit)(AVFilterContext *ctx);
} AudioSINCSRCContext;

#define OFFSET(x) offsetof(AudioSINCSRCContext, x)
#define FLAGS AV_OPT_FLAG_AUDIO_PARAM | AV_OPT_FLAG_FILTERING_PARAM

static const AVOption asincsrc_options[] = {
    { "sample_rate", "set the sample rate", OFFSET(sample_rate), AV_OPT_TYPE_INT, {.i64=0}, 0, INT_MAX, FLAGS },
    { "quality", "set the quality", OFFSET(quality), AV_OPT_TYPE_INT, {.i64=64}, 16, 2048, FLAGS },
    { "bandwidth", "set the bandwidth", OFFSET(bandwidth), AV_OPT_TYPE_FLOAT, {.dbl=0.90}, 0, 1, FLAGS },
    { "shape", "enable noise shaping", OFFSET(shape), AV_OPT_TYPE_BOOL, {.i64=0}, 0, 1, FLAGS },
    {NULL}
};

AVFILTER_DEFINE_CLASS(asincsrc);

static int query_formats(const AVFilterContext *ctx,
                         AVFilterFormatsConfig **cfg_in,
                         AVFilterFormatsConfig **cfg_out)
{
    const AudioSINCSRCContext *s = ctx->priv;
    static const enum AVSampleFormat formats[] = {
        AV_SAMPLE_FMT_U8P,
        AV_SAMPLE_FMT_S16P,
        AV_SAMPLE_FMT_S32P,
        AV_SAMPLE_FMT_FLTP,
        AV_SAMPLE_FMT_DBLP,
        AV_SAMPLE_FMT_LDBLP,
        AV_SAMPLE_FMT_NONE
    };
    int ret, sample_rates[] = { s->sample_rate, -1 };

    ret = ff_set_sample_formats_from_list2(ctx, cfg_in, cfg_out, formats);
    if (ret)
        return ret;

    if ((ret = ff_formats_ref(ff_all_samplerates(),
                              &cfg_in[0]->samplerates)) < 0)
        return ret;

    if (!s->sample_rate) {
        return ff_formats_ref(ff_all_samplerates(),
                              &cfg_out[0]->samplerates);
    }

    return ff_formats_ref(ff_make_format_list(sample_rates),
                          &cfg_out[0]->samplerates);
}

#define DEPTH 8
#include "asincsrc_template.c"

#undef DEPTH
#define DEPTH 16
#include "asincsrc_template.c"

#undef DEPTH
#define DEPTH 32
#include "asincsrc_template.c"

#undef DEPTH
#define DEPTH 33
#include "asincsrc_template.c"

#undef DEPTH
#define DEPTH 65
#include "asincsrc_template.c"

#undef DEPTH
#define DEPTH 128
#include "asincsrc_template.c"

static int config_input(AVFilterLink *inlink)
{
    AVFilterContext *ctx = inlink->dst;
    AVFilterLink *outlink = ctx->outputs[0];
    AudioSINCSRCContext *s = ctx->priv;
    int ret;

    s->channels = outlink->ch_layout.nb_channels;
    s->half = s->quality/2;

    if (inlink->sample_rate == outlink->sample_rate) {
        s->pass = 1;
        return 0;
    }

    outlink->time_base = (AVRational) {1, outlink->sample_rate};

    av_reduce(&s->M, &s->L, inlink->sample_rate, outlink->sample_rate, INT_MAX);

    switch (inlink->format) {
    case AV_SAMPLE_FMT_U8:
    case AV_SAMPLE_FMT_U8P:
        s->src_in = src_in_u8p;
        s->src_out = src_out_u8p;
        s->do_src = src_u8p;
        s->src_uninit = src_uninit_u8p;
        s->nb_input_samples = nb_input_samples_u8p;
        ret = src_init_u8p(ctx);
        break;
    case AV_SAMPLE_FMT_S16:
    case AV_SAMPLE_FMT_S16P:
        s->src_in = src_in_s16p;
        s->src_out = src_out_s16p;
        s->do_src = src_s16p;
        s->src_uninit = src_uninit_s16p;
        s->nb_input_samples = nb_input_samples_s16p;
        ret = src_init_s16p(ctx);
        break;
    case AV_SAMPLE_FMT_S32:
    case AV_SAMPLE_FMT_S32P:
        s->src_in = src_in_s32p;
        s->src_out = src_out_s32p;
        s->do_src = src_s32p;
        s->src_uninit = src_uninit_s32p;
        s->nb_input_samples = nb_input_samples_s32p;
        ret = src_init_s32p(ctx);
        break;
    case AV_SAMPLE_FMT_FLT:
    case AV_SAMPLE_FMT_FLTP:
        s->src_in = src_in_fltp;
        s->src_out = src_out_fltp;
        s->do_src = src_fltp;
        s->src_uninit = src_uninit_fltp;
        s->nb_input_samples = nb_input_samples_fltp;
        ret = src_init_fltp(ctx);
        break;
    case AV_SAMPLE_FMT_DBL:
    case AV_SAMPLE_FMT_DBLP:
        s->src_in = src_in_dblp;
        s->src_out = src_out_dblp;
        s->do_src = src_dblp;
        s->src_uninit = src_uninit_dblp;
        s->nb_input_samples = nb_input_samples_dblp;
        ret = src_init_dblp(ctx);
        break;
    case AV_SAMPLE_FMT_LDBL:
    case AV_SAMPLE_FMT_LDBLP:
        s->src_in = src_in_ldblp;
        s->src_out = src_out_ldblp;
        s->do_src = src_ldblp;
        s->src_uninit = src_uninit_ldblp;
        s->nb_input_samples = nb_input_samples_ldblp;
        ret = src_init_ldblp(ctx);
        break;
    default:
        return AVERROR_BUG;
    }

    return ret;
}

static int filter_frame(AVFilterLink *inlink, AVFrame *in)
{
    AVFilterContext *ctx = inlink->dst;
    AVFilterLink *outlink = ctx->outputs[0];
    AudioSINCSRCContext *s = ctx->priv;
    int nb_out_samples, nb_in_samples;
    AVFrame *out;

    ff_filter_execute(ctx, s->src_in, in, NULL,
                      FFMIN(s->channels, ff_filter_get_nb_threads(ctx)));

    nb_in_samples = s->nb_input_samples(ctx);
    nb_out_samples = s->L * nb_in_samples / s->M;

    out = ff_get_audio_buffer(outlink, nb_out_samples);
    if (!out) {
        ff_graph_frame_free(ctx, &in);
        return AVERROR(ENOMEM);
    }

    av_frame_copy_props(out, in);

    ff_filter_execute(ctx, s->do_src, out, NULL,
                      FFMIN(in->nb_samples, ff_filter_get_nb_threads(ctx)));

    ff_filter_execute(ctx, s->src_out, out, NULL,
                      FFMIN(s->channels, ff_filter_get_nb_threads(ctx)));

    out->sample_rate = outlink->sample_rate;
    out->pts = av_rescale_q(in->pts, inlink->time_base, outlink->time_base);
    out->duration = av_rescale_q(out->nb_samples,
                                 (AVRational){1, outlink->sample_rate},
                                 outlink->time_base);

    ff_graph_frame_free(ctx, &in);

    return ff_filter_frame(outlink, out);
}

static int activate(AVFilterContext *ctx)
{
    AVFilterLink *outlink = ctx->outputs[0];
    AVFilterLink *inlink = ctx->inputs[0];
    AudioSINCSRCContext *s = ctx->priv;
    int ret, status;
    AVFrame *in;
    int64_t pts;

    FF_FILTER_FORWARD_STATUS_BACK(outlink, inlink);

    ret = ff_inlink_consume_frame(inlink, &in);
    if (ret < 0)
        return ret;
    if (ret > 0) {
        if (s->pass)
            return ff_filter_frame(outlink, in);
        else
            return filter_frame(inlink, in);
    }

    if (ff_inlink_acknowledge_status(inlink, &status, &pts)) {
        pts = av_rescale_q(pts, inlink->time_base, outlink->time_base);
        ff_outlink_set_status(outlink, status, pts);
        return 0;
    }

    FF_FILTER_FORWARD_WANTED(outlink, inlink);

    return FFERROR_NOT_READY;
}

static av_cold void uninit(AVFilterContext *ctx)
{
    AudioSINCSRCContext *s = ctx->priv;

    if (s->src_uninit)
        s->src_uninit(ctx);
}

static AVFrame *get_in_audio_buffer(AVFilterLink *inlink, int nb_samples)
{
    AVFilterContext *ctx = inlink->dst;
    AudioSINCSRCContext *s = ctx->priv;

    return s->pass ?
        ff_null_get_audio_buffer   (inlink, nb_samples) :
        ff_default_get_audio_buffer(inlink, nb_samples);
}

static const AVFilterPad inputs[] = {
    {
        .name         = "default",
        .type         = AVMEDIA_TYPE_AUDIO,
        .config_props = config_input,
        .get_buffer.audio = get_in_audio_buffer,
    },
};

const FFFilter ff_af_asincsrc = {
    .p.name          = "asincsrc",
    .p.description   = NULL_IF_CONFIG_SMALL("Audio windowed SINC Sample Rate Conversion."),
    .p.priv_class    = &asincsrc_class,
    .priv_size       = sizeof(AudioSINCSRCContext),
    .activate        = activate,
    .uninit          = uninit,
    FILTER_INPUTS(inputs),
    FILTER_OUTPUTS(ff_audio_default_filterpad),
    FILTER_QUERY_FUNC2(query_formats),
    .p.flags         = AVFILTER_FLAG_SLICE_THREADS,
};
