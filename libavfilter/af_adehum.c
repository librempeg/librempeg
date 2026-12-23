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

#include <float.h> /* DBL_MAX */

#include "libavutil/avassert.h"
#include "libavutil/mem.h"
#include "libavutil/opt.h"
#include "audio.h"
#include "filters.h"
#include "avfilter.h"

#define MAX_NB_HARMONICS 16

typedef struct AudioDeHumContext {
    const AVClass *class;

    double f0, max_dev, bw_min, bw_max, notch_bw;
    int flags;
    int nb_harmonics;
    AVChannelLayout ch_layout;

    int nb_channels;
    AVFrame *in;

    void *st;

    int (*adehum_init)(AVFilterContext *ctx);
    void (*adehum_uninit)(AVFilterContext *ctx);
    int (*do_adehum)(AVFilterContext *ctx, AVFrame *in, AVFrame *out, const int ch);
} AudioDeHumContext;

#define OFFSET(x) offsetof(AudioDeHumContext, x)
#define AF AV_OPT_FLAG_FILTERING_PARAM|AV_OPT_FLAG_AUDIO_PARAM
#define AFR AV_OPT_FLAG_FILTERING_PARAM|AV_OPT_FLAG_AUDIO_PARAM|AV_OPT_FLAG_RUNTIME_PARAM

static const AVOption adehum_options[] = {
    { "frequency", "set the hum frequency", OFFSET(f0), AV_OPT_TYPE_DOUBLE, {.dbl=50}, 1, 1 << 20, AF },
    { "nb_harmonics", "set the number of harmonics", OFFSET(nb_harmonics), AV_OPT_TYPE_INT, {.i64=6}, 1, MAX_NB_HARMONICS, AF },
    { "flags", "select even/odd harmonics", OFFSET(flags), AV_OPT_TYPE_FLAGS, {.i64=1}, 1, 3, AF, "flags" },
    {   "odd",  "select odd harmonics",  0, AV_OPT_TYPE_CONST, {.i64=1}, .flags = AF, .unit = "flags" },
    {   "even", "select even harmonics", 0, AV_OPT_TYPE_CONST, {.i64=2}, .flags = AF, .unit = "flags" },
    { "bw_min", "set the locked loop bandwidth", OFFSET(bw_min), AV_OPT_TYPE_DOUBLE, {.dbl=0.1}, 0, 2, AF },
    { "bw_max", "set the acquisition loop bandwidth", OFFSET(bw_max), AV_OPT_TYPE_DOUBLE, {.dbl=1.0}, 0, 2, AF },
    { "notch_bw", "set the canceller bandwidth", OFFSET(notch_bw), AV_OPT_TYPE_DOUBLE, {.dbl=0.5}, 0, 2, AF },
    { "max_dev", "set the frequency max drift", OFFSET(max_dev), AV_OPT_TYPE_DOUBLE, {.dbl=0.5}, 0, 2, AF },
    { "channels", "set channels to filter", OFFSET(ch_layout), AV_OPT_TYPE_CHLAYOUT, {.str="24c"}, 0, 0, AFR },
    { NULL }
};

AVFILTER_DEFINE_CLASS(adehum);

#define DEPTH 32
#include "adehum_template.c"

#undef DEPTH
#define DEPTH 64
#include "adehum_template.c"

static int config_output(AVFilterLink *outlink)
{
    AVFilterContext *ctx = outlink->src;
    AudioDeHumContext *s = ctx->priv;

    switch (outlink->format) {
    case AV_SAMPLE_FMT_FLTP:
        s->do_adehum = do_adehum_fltp;
        s->adehum_uninit = adehum_uninit_fltp;
        s->adehum_init = adehum_init_fltp;
        break;
    case AV_SAMPLE_FMT_DBLP:
        s->do_adehum = do_adehum_dblp;
        s->adehum_uninit = adehum_uninit_dblp;
        s->adehum_init = adehum_init_dblp;
        break;
    default:
        return AVERROR_BUG;
    }

    return s->adehum_init(ctx);
}

static int adehum_channels(AVFilterContext *ctx, void *arg, int jobnr, int nb_jobs)
{
    AudioDeHumContext *s = ctx->priv;
    AVFrame *out = arg;
    const int start = ff_slice_pos(out->ch_layout.nb_channels, jobnr, nb_jobs);
    const int end = ff_slice_pos(out->ch_layout.nb_channels, jobnr+1, nb_jobs);

    for (int ch = start; ch < end; ch++)
        s->do_adehum(ctx, s->in, out, ch);

    return 0;
}

static int filter_frame(AVFilterLink *outlink, AVFrame *in)
{
    AVFilterContext *ctx = outlink->src;
    AudioDeHumContext *s = ctx->priv;
    AVFrame *out;

    out = ff_get_audio_buffer(outlink, in->nb_samples);
    if (!out) {
        av_frame_free(&in);
        return AVERROR(ENOMEM);
    }
    av_frame_copy_props(out, in);

    s->in = in;
    ff_filter_execute(ctx, adehum_channels, out, NULL,
                      FFMIN(outlink->ch_layout.nb_channels, ff_filter_get_nb_threads(ctx)));

    ff_graph_frame_free(ctx, &in);
    s->in = NULL;
    return ff_filter_frame(outlink, out);
}

static int activate(AVFilterContext *ctx)
{
    AVFilterLink *outlink = ctx->outputs[0];
    AVFilterLink *inlink = ctx->inputs[0];
    int ret, status;
    int64_t pts;
    AVFrame *in;

    FF_FILTER_FORWARD_STATUS_BACK(outlink, inlink);

    ret = ff_inlink_consume_frame(inlink, &in);
    if (ret < 0)
        return ret;
    if (ret > 0)
        return filter_frame(outlink, in);

    if (ff_inlink_acknowledge_status(inlink, &status, &pts)) {
        ff_outlink_set_status(outlink, status, pts);
        return ret;
    }

    FF_FILTER_FORWARD_WANTED(outlink, inlink);

    return FFERROR_NOT_READY;
}

static av_cold void uninit(AVFilterContext *ctx)
{
    AudioDeHumContext *s = ctx->priv;

    if (s->adehum_uninit)
        s->adehum_uninit(ctx);
}

static const AVFilterPad outputs[] = {
    {
        .name         = "default",
        .type         = AVMEDIA_TYPE_AUDIO,
        .config_props = config_output,
    },
};

const FFFilter ff_af_adehum = {
    .p.name        = "adehum",
    .p.description = NULL_IF_CONFIG_SMALL("Audio Hum removal filter."),
    .p.priv_class  = &adehum_class,
    .priv_size     = sizeof(AudioDeHumContext),
    .activate      = activate,
    .uninit        = uninit,
    FILTER_INPUTS(ff_audio_default_filterpad),
    FILTER_OUTPUTS(outputs),
    FILTER_SAMPLEFMTS(AV_SAMPLE_FMT_FLTP, AV_SAMPLE_FMT_DBLP),
    .process_command = ff_filter_process_command,
    .p.flags       = AVFILTER_FLAG_SUPPORT_TIMELINE_INTERNAL |
                     AVFILTER_FLAG_SLICE_THREADS,
};
