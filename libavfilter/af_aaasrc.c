/*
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

#include <math.h>

#include "libavutil/mem.h"
#include "libavutil/mem_internal.h"
#include "libavutil/opt.h"

#include "audio.h"
#include "avfilter.h"
#include "filters.h"
#include "formats.h"

/*
 * Hard-coded analog prototype H0(s) = K * prod(s - z_j) / prod(s - p_i)
 * (scipy.signal.ellip(7, 1, 50, 0.9*pi, analog=True, output='zpk'))
 * Only the upper-half-plane members are stored; conjugates are implied.
 */
#define NB_REAL 1       /* real poles           -> 1st-order branches */
#define NB_PAIR 7       /* conjugate pole pairs -> 2nd-order branches */
#define NB_ZPAIR 7      /* conjugate zero pairs                       */

typedef struct complex_double {
    double re, im;
} complex_double;

typedef struct complex_float {
    float re, im;
} complex_float;

static const double proto_gain = 1.2026076021178701e-06;

static const double proto_real_pole = -0.35883831448224374;

static const double proto_pole_pair[NB_PAIR][2] = { /* {re, im>0} */
    { -0.3358861869216678  , +0.7789491209155913},
    { -0.27754885675205265 , +1.4620216575943232},
    { -0.20615321829371802 , +1.9948438667193737},
    { -0.14006234070757595 , +2.372015575242497},
    { -0.08704443597046317 , +2.6172009994931713},
    { -0.04666024690934413 , +2.7606496830986895},
    { -0.014606159120444471, +2.826147943060528},
};

static const double proto_zero_pair[NB_ZPAIR][2] = { /* {re, im>0} */
    { 0., +12.370184266125088 },
    { 0., +6.576665545352952  },
    { 0., +4.8076060278987605 },
    { 0., +4.033756552331987  },
    { 0., +3.6495134997389913 },
    { 0., +3.4560695208953245 },
    { 0., +3.3742049036998742 },
};

static complex_double cx_sub(complex_double a, complex_double b)
{
    return (complex_double){ a.re - b.re, a.im - b.im };
}

static complex_double cx_mul(complex_double a, complex_double b)
{
    return (complex_double){ a.re * b.re - a.im * b.im, a.re * b.im + a.im * b.re };
}

static complex_double cx_div(complex_double a, complex_double b)
{
    double d = b.re * b.re + b.im * b.im;

    return (complex_double){ (a.re * b.re + a.im * b.im) / d,
                             (a.im * b.re - a.re * b.im) / d };
}

typedef struct AAASRCContext {
    const AVClass *class;
    int sample_rate;
    int max_reset;
    int pass;

    double T;
    double dp;
    int ceil_T;
    int floor_T;

    void *params;

    void (*do_aaasrc)(AVFilterContext *ctx, AVFrame *in, AVFrame *out, const int ch);
    int (*nb_output_samples)(AVFilterContext *ctx);

    void *state;
    int nb_channels;
} AAASRCContext;

#define OFFSET(x) offsetof(AAASRCContext, x)
#define FLAGS AV_OPT_FLAG_AUDIO_PARAM | AV_OPT_FLAG_FILTERING_PARAM

static const AVOption aaasrc_options[] = {
    { "sample_rate", "set the output sample rate", OFFSET(sample_rate), AV_OPT_TYPE_INT, { .i64 = 0 }, 0, INT_MAX, FLAGS },
    { "max_reset", "set the max_reset", OFFSET(max_reset), AV_OPT_TYPE_INT, {.i64=4096}, 1, UINT16_MAX, FLAGS },
    { NULL }
};

AVFILTER_DEFINE_CLASS(aaasrc);

static int query_formats(const AVFilterContext *ctx,
                         AVFilterFormatsConfig **cfg_in,
                         AVFilterFormatsConfig **cfg_out)
{
    static const enum AVSampleFormat formats[] = {
        AV_SAMPLE_FMT_U8P,
        AV_SAMPLE_FMT_S16P,
        AV_SAMPLE_FMT_S32P,
        AV_SAMPLE_FMT_FLTP,
        AV_SAMPLE_FMT_DBLP,
        AV_SAMPLE_FMT_LDBLP,
        AV_SAMPLE_FMT_NONE
    };
    const AAASRCContext *s = ctx->priv;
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
#include "aaasrc_template.c"

#undef DEPTH
#define DEPTH 16
#include "aaasrc_template.c"

#undef DEPTH
#define DEPTH 32
#include "aaasrc_template.c"

#undef DEPTH
#define DEPTH 33
#include "aaasrc_template.c"

#undef DEPTH
#define DEPTH 65
#include "aaasrc_template.c"

#undef DEPTH
#define DEPTH 128
#include "aaasrc_template.c"

static int config_input(AVFilterLink *inlink)
{
    AVFilterContext *ctx = inlink->dst;
    AVFilterLink *outlink = ctx->outputs[0];
    AAASRCContext *s = ctx->priv;
    double Tq;
    int ret;

    if (inlink->sample_rate == outlink->sample_rate)
        s->pass = 1;

    s->nb_channels = inlink->ch_layout.nb_channels;

    Tq = outlink->sample_rate / (double)inlink->sample_rate;
    s->T       = Tq;
    s->ceil_T  = ceil(Tq);
    s->floor_T = floor(Tq);
    s->dp      = s->ceil_T - Tq;

    outlink->time_base = (AVRational){ 1, outlink->sample_rate };

    switch (outlink->format) {
    case AV_SAMPLE_FMT_U8P:
        s->do_aaasrc = aaasrc_u8p;
        s->nb_output_samples = nb_output_samples_u8p;
        ret = design_u8p(s, s->T);
        break;
    case AV_SAMPLE_FMT_S16P:
        s->do_aaasrc = aaasrc_s16p;
        s->nb_output_samples = nb_output_samples_s16p;
        ret = design_s16p(s, s->T);
        break;
    case AV_SAMPLE_FMT_S32P:
        s->do_aaasrc = aaasrc_s32p;
        s->nb_output_samples = nb_output_samples_s32p;
        ret = design_s32p(s, s->T);
        break;
    case AV_SAMPLE_FMT_FLTP:
        s->do_aaasrc = aaasrc_fltp;
        s->nb_output_samples = nb_output_samples_fltp;
        ret = design_fltp(s, s->T);
        break;
    case AV_SAMPLE_FMT_DBLP:
        s->do_aaasrc = aaasrc_dblp;
        s->nb_output_samples = nb_output_samples_dblp;
        ret = design_dblp(s, s->T);
        break;
    case AV_SAMPLE_FMT_LDBLP:
        s->do_aaasrc = aaasrc_ldblp;
        s->nb_output_samples = nb_output_samples_ldblp;
        ret = design_ldblp(s, s->T);
        break;
    default:
        return AVERROR_BUG;
    }

    return ret;
}

typedef struct ThreadData {
    AVFrame *in, *out;
} ThreadData;

static int aaasrc_channels(AVFilterContext *ctx, void *arg, int jobnr, int nb_jobs)
{
    const AAASRCContext *const s = ctx->priv;
    ThreadData *td = arg;
    AVFrame *out = td->out;
    AVFrame *in = td->in;
    const int start = ff_slice_pos(s->nb_channels, jobnr, nb_jobs);
    const int end = ff_slice_pos(s->nb_channels, jobnr+1, nb_jobs);

    for (int ch = start; ch < end; ch++)
        s->do_aaasrc(ctx, in, out, ch);

    return 0;
}

static int filter_frame(AVFilterLink *inlink, AVFrame *in)
{
    AVFilterContext *ctx = inlink->dst;
    AVFilterLink *outlink = ctx->outputs[0];
    AAASRCContext *s = ctx->priv;
    int max_out, ret;
    ThreadData td;
    AVFrame *out;

    max_out = lrint(ceil(in->nb_samples * s->T)) + 2;
    out = ff_get_audio_buffer(outlink, max_out);
    if (!out) {
        av_frame_free(&in);
        return AVERROR(ENOMEM);
    }
    ret = av_frame_copy_props(out, in);
    if (ret < 0) {
        av_frame_free(&out);
        av_frame_free(&in);
        return ret;
    }

    td.in = in;
    td.out = out;
    ff_filter_execute(ctx, aaasrc_channels, &td, NULL,
                      FFMIN(s->nb_channels, ff_filter_get_nb_threads(ctx)));

    out->nb_samples = s->nb_output_samples(ctx);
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
    AAASRCContext *s = ctx->priv;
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
    AAASRCContext *s = ctx->priv;

    av_freep(&s->params);
    av_freep(&s->state);
}

static AVFrame *get_in_audio_buffer(AVFilterLink *inlink, int nb_samples)
{
    AVFilterContext *ctx = inlink->dst;
    const AAASRCContext *s = ctx->priv;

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

const FFFilter ff_af_aaasrc = {
    .p.name          = "aaasrc",
    .p.description   = NULL_IF_CONFIG_SMALL("Audio Asychronous Arbitrary Sample Rate Conversion."),
    .p.priv_class    = &aaasrc_class,
    .p.flags         = AVFILTER_FLAG_SLICE_THREADS,
    .priv_size       = sizeof(AAASRCContext),
    .activate        = activate,
    .uninit          = uninit,
    FILTER_INPUTS(inputs),
    FILTER_OUTPUTS(ff_audio_default_filterpad),
    FILTER_QUERY_FUNC2(query_formats),
};
