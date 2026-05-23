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

#include "libavutil/tx.h"
#include "avfilter.h"
#include "audio.h"

#undef itype
#undef ftype
#undef SAMPLE_FORMAT
#undef ISCALE
#undef IOFFSET
#undef OFFSET
#undef CLIP
#undef LRINT
#undef LANE_SIZE
#if DEPTH == 8
#define LANE_SIZE 8
#define ftype float
#define itype uint8_t
#define SAMPLE_FORMAT u8p
#define ISCALE (F(1.0)/F(1<<(DEPTH-1)))
#define CLIP av_clip_int8
#define LRINT lrintf
#define IOFFSET(x) ((x) - 0x80)
#define OFFSET 0x80
#elif DEPTH == 16
#define LANE_SIZE 8
#define ftype float
#define itype int16_t
#define SAMPLE_FORMAT s16p
#define ISCALE (F(1.0)/F(1<<(DEPTH-1)))
#define CLIP av_clip_int16
#define LRINT lrintf
#define IOFFSET(x) (x)
#define OFFSET 0
#elif DEPTH == 32
#define LANE_SIZE 4
#define ftype double
#define itype int32_t
#define SAMPLE_FORMAT s32p
#define ISCALE (F(1.0)/F(1LL<<(DEPTH-1)))
#define CLIP av_clipl_int32
#define LRINT llrint
#define IOFFSET(x) (x)
#define OFFSET 0
#elif DEPTH == 33
#define LANE_SIZE 8
#define ftype float
#define itype float
#define SAMPLE_FORMAT fltp
#elif DEPTH == 65
#define LANE_SIZE 4
#define ftype double
#define itype double
#define SAMPLE_FORMAT dblp
#elif DEPTH == 128
#define LANE_SIZE 1
#define ftype long double
#define itype long double
#define SAMPLE_FORMAT ldblp
#endif

#define F(x) ((ftype)(x))

#define fn3(a,b)   a##_##b
#define fn2(a,b)   fn3(a,b)
#define fn(a)      fn2(a, SAMPLE_FORMAT)

typedef struct fn(StateContext) {
    int queued_samples;
    int used_samples;
    int queue_size;

    int phase;

    ftype error;
    ftype *input;
} fn(StateContext);

static void fn(src_uninit)(AVFilterContext *ctx)
{
    AudioSINCSRCContext *s = ctx->priv;

    if (s->state) {
        fn(StateContext) *state = s->state;

        for (int ch = 0; ch < s->channels; ch++) {
            fn(StateContext) *stc = &state[ch];

            av_freep(&stc->input);
        }
    }

    av_freep(&s->state);
    av_freep(&s->coeff);
}

static int fn(src_init)(AVFilterContext *ctx)
{
    AudioSINCSRCContext *s = ctx->priv;
    const int channels = ctx->inputs[0]->ch_layout.nb_channels;
    fn(StateContext) *state;
    ftype *coeff;

    s->state = av_calloc(channels, sizeof(*state));
    if (!s->state)
        return AVERROR(ENOMEM);
    s->channels = channels;
    state = s->state;

    s->coeff = av_calloc(s->L, s->quality * sizeof(*coeff));
    if (!s->coeff)
        return AVERROR(ENOMEM);
    coeff = s->coeff;

    int half = s->half;
    int is_down = s->L < s->M;
    long double cutoff_scale = is_down ? (s->bandwidth * s->L / (long double)s->M) : s->bandwidth;
    for (int phase = 0; phase < s->L; phase++) {
        long double dn = phase / (long double)s->L;
        long double sum = 0.0L;

        for (int k = 0; k < s->quality; k++) {
            long double dist = fabsl((half - 1) + dn - k) * M_PIl;
            long double ratio = dist / half;
            long double h;

            if (dist != 0.0) {
                const long double a0 = 0.35875L;
                const long double a1 = 0.48829L;
                const long double a2 = 0.14128L;
                const long double a3 = 0.01168L;

                h = sinl(dist * cutoff_scale) / (dist * cutoff_scale);
                h *= a0 + a1 * cosl(ratio) + a2 * cosl(2L * ratio) + a3 * cosl(3L * ratio);
            } else {
                h = 1.0L;
            }

            sum += coeff[phase * s->quality + k] = h;
        }

        long double inv = 1.0L / sum;
        for (int k = 0; k < s->quality; k++)
            coeff[phase * s->quality + k] *= inv;
    }

    for (int ch = 0; ch < channels; ch++) {
        fn(StateContext) *stc = &state[ch];

        stc->queued_samples = s->half;
        stc->queue_size = 8192 + s->half;

        stc->input = av_realloc_f(stc->input, stc->queue_size, sizeof(*stc->input));
        if (!stc->input)
            return AVERROR(ENOMEM);

        memset(stc->input, 0, stc->queue_size * sizeof(*stc->input));
    }

    return 0;
}

static int fn(src_in)(AVFilterContext *ctx, void *arg, int jobnr, int nb_jobs)
{
    AudioSINCSRCContext *s = ctx->priv;
    fn(StateContext) *state = s->state;
    const int channels = s->channels;
    const AVFrame *in = arg;
    const int start = ff_slice_pos(channels, jobnr, nb_jobs);
    const int end = ff_slice_pos(channels, jobnr+1, nb_jobs);
    const int nb_samples = in->nb_samples;

    for (int ch = start; ch < end; ch++) {
        const itype *src = (const itype *)in->extended_data[ch];
        fn(StateContext) *stc = &state[ch];
        ftype *dst;

        if (stc->queue_size < stc->queued_samples + nb_samples) {
            stc->input = av_realloc_f(stc->input, stc->queued_samples + nb_samples, sizeof(*stc->input));
            if (!stc->input)
                return AVERROR(ENOMEM);

            stc->queue_size = stc->queued_samples + nb_samples;
        }

#if DEPTH == 8 || DEPTH == 16 || DEPTH == 32
        dst = stc->input + stc->queued_samples;
        for (int n = 0; n < nb_samples; n++)
            dst[n] = ISCALE * IOFFSET(src[n]);
#else
        dst = stc->input;
        memcpy(&dst[stc->queued_samples], src, nb_samples * sizeof(*dst));
#endif
        stc->queued_samples += nb_samples;
    }

    return 0;
}

static int fn(src_out)(AVFilterContext *ctx, void *arg, int jobnr, int nb_jobs)
{
    AudioSINCSRCContext *s = ctx->priv;
    fn(StateContext) *state = s->state;
    const AVFrame *out = arg;
    const int nb_out_samples = out->nb_samples;
    const int channels = s->channels;
    const int start = ff_slice_pos(channels, jobnr, nb_jobs);
    const int end = ff_slice_pos(channels, jobnr+1, nb_jobs);
    const int M = s->M;
    const int L = s->L;
    int carry;

    for (int ch = start; ch < end; ch++) {
        fn(StateContext) *stc = &state[ch];
        stc->phase += M * nb_out_samples;
        carry = stc->phase / L;
        stc->phase -= carry * L;
        stc->used_samples += carry;
        const int nb_samples = stc->used_samples;
        ftype *dst = stc->input;

        memmove(dst, &dst[nb_samples], (stc->queued_samples - nb_samples) * sizeof(*dst));

        stc->queued_samples -= nb_samples;
        stc->used_samples = 0;
    }

    return 0;
}

static int fn(src)(AVFilterContext *ctx, void *arg, int jobnr, int nb_jobs)
{
    AudioSINCSRCContext *s = ctx->priv;
    fn(StateContext) *state = s->state;
    const int channels = s->channels;
    const int quality = s->quality;
    AVFrame *out = arg;
    const int out_nb_samples = out->nb_samples;
    const int start = ff_slice_pos(out_nb_samples, jobnr, nb_jobs);
    const int end = ff_slice_pos(out_nb_samples, jobnr+1, nb_jobs);
    const ftype *coeff = s->coeff;
    const int lanes = quality / LANE_SIZE;
    const int tail = quality - lanes * LANE_SIZE;
    const int M = s->M;
    const int L = s->L;

    for (int ch = 0; ch < channels; ch++) {
        itype *dst = (itype *)out->extended_data[ch];
        fn(StateContext) *stc = &state[ch];
        int used_samples = stc->used_samples;
        int carry, phase = stc->phase;
        ftype *input = stc->input;

        phase += start * M;
        carry = phase / L;
        phase -= carry * L;
        used_samples += carry;

        for (int n = start; n < end; n++) {
            int coeff_base, base = used_samples;
            ftype sum;

            coeff_base = phase * quality;
            sum = F(0.0);

            const ftype *restrict cf = coeff + coeff_base;
            const ftype *restrict xf = input + base;
            ftype acc[LANE_SIZE] = { F(0.0) };
            for (int l = 0; l < lanes; l++) {
                for (int k = 0; k < LANE_SIZE; k++)
                    acc[k] += xf[k] * cf[k];

                xf += LANE_SIZE;
                cf += LANE_SIZE;
            }

            for (int k = 0; k < LANE_SIZE; k++)
                sum += acc[k];

            for (int k = 0; k < tail; k++)
                sum += xf[k] * cf[k];

#if DEPTH == 8 || DEPTH == 16 || DEPTH == 32
            dst[n] = CLIP(LRINT(sum * (1LL << (DEPTH-1)))) + OFFSET;
#else
            dst[n] = sum;
#endif

            phase += M;
            carry = phase / L;
            phase -= carry * L;
            used_samples += carry;
        }
    }

    return 0;
}

static int fn(nb_input_samples)(AVFilterContext *ctx)
{
    AudioSINCSRCContext *s = ctx->priv;
    fn(StateContext) *state = s->state;
    fn(StateContext) *stc = &state[0];

    return stc->queued_samples - s->quality;
}
