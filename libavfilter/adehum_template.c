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

#undef ftype
#undef ATAN2
#undef FABS
#undef FMAX
#undef FMIN
#undef FSIN
#undef FCOS
#undef FEXP
#undef CLIP
#undef SAMPLE_FORMAT
#if DEPTH == 32
#define SAMPLE_FORMAT fltp
#define ATAN2 atan2f
#define FABS fabsf
#define FMAX fmaxf
#define FMIN fminf
#define FSIN sinf
#define FCOS cosf
#define FEXP expf
#define CLIP av_clipf
#define ftype float
#define EPS FLT_EPSILON
#else
#define SAMPLE_FORMAT dblp
#define ATAN2 atan2
#define FABS fabs
#define FMAX fmax
#define FMIN fmin
#define FSIN sin
#define FCOS cos
#define FEXP exp
#define CLIP av_clipd
#define ftype double
#define EPS FLT_EPSILON
#endif

#define fn3(a,b)   a##_##b
#define fn2(a,b)   fn3(a,b)
#define fn(a)      fn2(a, SAMPLE_FORMAT)

#define F(x) ((ftype)(x))

typedef struct fn(StateContext) {
    ftype omega;
    ftype omega_lo;
    ftype omega_hi;
    ftype mu;
    ftype bw;
    ftype Ts;
    ftype a_pd, a_bias;
    ftype bias;
    ftype theta;
    ftype i1, q1;
    ftype i2, q2;
    ftype w_cos[MAX_NB_HARMONICS];
    ftype w_sin[MAX_NB_HARMONICS];
} fn(StateContext);

static void fn(adehum_uninit)(AVFilterContext *ctx)
{
    AudioDeHumContext *s = ctx->priv;

    av_freep(&s->st);
}

static int fn(adehum_init)(AVFilterContext *ctx)
{
    AVFilterLink *outlink = ctx->outputs[0];
    const int nb_channels = outlink->ch_layout.nb_channels;
    AudioDeHumContext *s = ctx->priv;
    fn(StateContext) *st;

    s->nb_channels = nb_channels;

    if (!s->st)
        s->st = av_calloc(nb_channels, sizeof(*st));
    if (!s->st)
        return AVERROR(ENOMEM);

    st = s->st;
    for (int ch = 0; ch < nb_channels; ch++) {
        fn(StateContext) *stc = &st[ch];

        stc->Ts = F(1.0) / outlink->sample_rate;
        stc->omega = F(2.0 * M_PI) * s->f0;
        stc->omega_lo = F(2.0 * M_PI) * (s->f0 - s->max_dev);
        stc->omega_hi = F(2.0 * M_PI) * (s->f0 + s->max_dev);
        stc->mu = FMIN(F(2.0 * M_PI) * s->notch_bw * stc->Ts, F(0.05));
        stc->a_pd = F(1.0) - FEXP(F(-2.0*M_PI) * FMAX(F(5.0), F(5.0) * s->bw_max) * stc->Ts);
        stc->a_bias = F(1.0) - FEXP(F(-2.0) * stc->Ts);
        stc->i1 = stc->q1 = stc->i2 = stc->q2 = F(0.0);
        stc->bias = F(0.0);
        stc->bw = s->bw_max;
        stc->theta = F(0.0);
    }

    return 0;
}

static int fn(do_adehum)(AVFilterContext *ctx, AVFrame *in, AVFrame *out, const int ch)
{
    AudioDeHumContext *s = ctx->priv;
    const ftype *src = (const ftype *)in->extended_data[ch];
    ftype *dst = (ftype *)out->extended_data[ch];
    enum AVChannel channel = av_channel_layout_channel_from_index(&ctx->inputs[0]->ch_layout, ch);
    const int bypass = av_channel_layout_index_from_channel(&s->ch_layout, channel) < 0;
    const int disabled = ff_filter_disabled(ctx) | bypass;
    const int nb_harmonics = s->nb_harmonics;
    const int nb_samples = in->nb_samples;
    const int even = !!(s->flags & 2);
    const int odd = !!(s->flags & 1);
    fn(StateContext) *st = s->st;
    fn(StateContext) *stc = &st[ch];
    const ftype a_bias = stc->a_bias;
    const ftype a_pd = stc->a_pd;
    const ftype mu = stc->mu;
    const ftype Ts = stc->Ts;
    ftype theta = stc->theta;

    for (int n = 0; n < nb_samples; n++) {
        ftype e, est, wn, target, err, x = src[n];
        ftype lock_k = F(1.0);
        ftype ph = theta * lock_k;

        stc->i1 += a_pd * ( x * FCOS(ph) - stc->i1);
        stc->q1 += a_pd * (-x * FSIN(ph) - stc->q1);
        stc->i2 += a_pd * (stc->i1 - stc->i2);
        stc->q2 += a_pd * (stc->q1 - stc->q2);

        err = ATAN2(stc->q2, stc->i2) / lock_k;

        stc->bias += a_bias * (err * lock_k - stc->bias);
        target = s->bw_min + (s->bw_max - s->bw_min) * FMIN(F(1.0), FABS(stc->bias) / F(0.5));
        stc->bw += a_bias * (target - stc->bw);

        wn = F(2.0 * M_PI) * stc->bw;
        stc->omega += wn * wn * err * Ts;
        stc->omega = CLIP(stc->omega, stc->omega_lo, stc->omega_hi);

        est = F(0.0);
        for (int h = 0; h < nb_harmonics; h++) {
            if (( ((h+1) & 1) && !odd) ||
                (!((h+1) & 1) && !even))
                continue;

            ftype a = (h+1) * theta;

            est += stc->w_cos[h] * FCOS(a) + stc->w_sin[h] * FSIN(a);
        }

        e = x - est;
        for (int h = 0; h < nb_harmonics; h++) {
            if (( ((h+1) & 1) && !odd) ||
                (!((h+1) & 1) && !even))
                continue;

            ftype a = (h+1) * theta;

            stc->w_cos[h] += mu * e * FCOS(a);
            stc->w_sin[h] += mu * e * FSIN(a);
        }

        dst[n] = disabled ? x : e;

        theta += (stc->omega + F(M_SQRT2) * wn * err) * Ts;
        if (theta > F(2.0 * M_PI)) {
            theta -= F(2.0 * M_PI);
        } else if (theta < F(-2.0 * M_PI)) {
            theta += F(2.0 * M_PI);
        }
    }

    stc->theta = theta;

    return 0;
}
