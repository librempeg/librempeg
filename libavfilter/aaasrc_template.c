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

#undef ctype
#undef ftype
#undef itype
#undef CLIP
#undef LRINT
#undef SAMPLE_FORMAT
#if DEPTH == 8
#define ctype complex_double
#define ftype float
#define itype int8_t
#define CLIP av_clip_uint8
#define LRINT lrintf
#define SAMPLE_FORMAT u8p
#elif DEPTH == 16
#define ctype complex_double
#define ftype float
#define itype int16_t
#define LRINT lrintf
#define CLIP av_clip_int16
#define SAMPLE_FORMAT s16p
#elif DEPTH == 32
#define ctype complex_double
#define ftype double
#define itype int32_t
#define LRINT llrint
#define CLIP av_clipl_int32
#define SAMPLE_FORMAT s32p
#elif DEPTH == 33
#define ctype complex_double
#define ftype float
#define itype float
#define SAMPLE_FORMAT fltp
#elif DEPTH == 65
#define ctype complex_double
#define ftype double
#define itype double
#define SAMPLE_FORMAT dblp
#else
#define ctype complex_double
#define ftype long double
#define itype long double
#define SAMPLE_FORMAT ldblp
#endif

#define F(x) ((ftype)(x))

#define fn3(a,b)   a##_##b
#define fn2(a,b)   fn3(a,b)
#define fn(a)      fn2(a, SAMPLE_FORMAT)

typedef struct fn(FilterState) {
    ftype c;
    ftype d;
    ftype p_w0;
    ftype p_w1;
    ftype p_y1;
    ftype p_y2;
} fn(FilterState);

typedef struct fn(StateContext) {
    int out_idx;
    int plus;     /* Delta+ used for the last m-1 -> m step  */
    int r;        /* resync counter */
    double phase; /* tau[m]                                  */
    double e;

    ftype r_w, r_y;
    DECLARE_ALIGNED(32, fn(FilterState), fs)[NB_PAIR];
} fn(StateContext);

typedef struct fn(FilterParam) {
    ftype p_zeta;
    ftype p_gamma;
    ftype p_theta;
    ftype p_phi;
    ftype p_M[2][4];
    ftype p_a1;
    ftype p_a2;
} fn(FilterParam);

typedef struct fn(FilterParams) {
    double r_beta;
    double r_alpha;
    double r_E[2];
    DECLARE_ALIGNED(32, fn(FilterParam), fp)[NB_PAIR];
} fn(FilterParams);

/* Partial fractions of the (scaled) prototype and per-branch constants. */
static int fn(design)(AAASRCContext *s, const double T)
{
    /* Frequency scaling: h(t) = T * sc * h0(sc*t)  ->  poles*sc, residues*T*sc */
    const double sc = FFMIN(1.0, 1.0 / T);
    const double gain = T * sc;
    complex_double poles[2 * NB_PAIR + NB_REAL], zeros[2 * NB_ZPAIR];
    fn(FilterParams) *params;
    fn(StateContext) *state;
    int np = 0, nz = 0;
    double dd[2];

    if (!s->params)
        s->params = av_calloc(1, sizeof(*params));
    if (!s->params)
        return AVERROR(ENOMEM);
    params = s->params;

    if (!s->state)
        s->state = av_calloc(s->nb_channels, sizeof(*state));
    if (!s->state)
        return AVERROR(ENOMEM);
    state = s->state;

    poles[np++] = (complex_double){ proto_real_pole, 0.0 };
    for (int i = 0; i < NB_PAIR; i++) {
        poles[np++] = (complex_double){ proto_pole_pair[i][0],  proto_pole_pair[i][1] };
        poles[np++] = (complex_double){ proto_pole_pair[i][0], -proto_pole_pair[i][1] };
    }

    for (int i = 0; i < NB_ZPAIR; i++) {
        zeros[nz++] = (complex_double){ proto_zero_pair[i][0],  proto_zero_pair[i][1] };
        zeros[nz++] = (complex_double){ proto_zero_pair[i][0], -proto_zero_pair[i][1] };
    }

    /* Delta+ = ceil(T) - T,  Delta- = floor(T) - T */
    dd[0] = s->ceil_T  - T;
    dd[1] = s->floor_T - T;

    for (int i = 0; i < np; i++) {
        /* residue of H0 at pole i:  K prod_j (p_i - z_j) / prod_{l!=i} (p_i - p_l) */
        complex_double r = { proto_gain, 0.0 };

        for (int j = 0; j < nz; j++)
            r = cx_mul(r, cx_sub(poles[i], zeros[j]));
        for (int l = 0; l < np; l++)
            if (l != i)
                r = cx_div(r, cx_sub(poles[i], poles[l]));

        if (i == 0) {
            params->r_beta  = r.re * gain;
            params->r_alpha = exp(poles[0].re * sc);
            for (int q = 0; q < 2; q++)
                params->r_E[q] = pow(params->r_alpha, dd[q]);
        } else if (poles[i].im > 0.0) {
            int b = (i - 1) / 2;
            double zeta  = 2.0 * hypot(r.re, r.im) * gain;
            double gamma = exp(poles[i].re * sc);
            double theta = poles[i].im * sc;
            double phi   = atan2(r.im, r.re) + M_PI / 2;  /* 2|r|e^{σt}sin(ωt+arg r+π/2) */
            double cot   = cos(theta) / sin(theta);

            params->fp[b].p_zeta = zeta;
            params->fp[b].p_gamma = gamma;
            params->fp[b].p_theta = theta;
            params->fp[b].p_phi = phi;
            params->fp[b].p_a1 = 2.0 * gamma * cos(theta);
            params->fp[b].p_a2 = -gamma * gamma;

            for (int q = 0; q < 2; q++) {
                double D = dd[q];
                double sD = sin(D * theta);
                double cD = cos(D * theta);

                params->fp[b].p_M[q][0] =  pow(gamma, D)     * (cD + sD * cot);
                params->fp[b].p_M[q][1] =  pow(gamma, D - 1) *  sD / sin(theta);
                params->fp[b].p_M[q][2] = -pow(gamma, D + 1) *  sD / sin(theta);
                params->fp[b].p_M[q][3] =  pow(gamma, D)     * (cD - sD * cot);
            }
        }
    }

    for (int ch = 0; ch < s->nb_channels; ch++) {
        fn(StateContext) *stc = &state[ch];

        stc->phase = 0;
        stc->plus = 1;
        stc->r = s->max_reset;
    }

    return 0;
}

static void fn(init_coeffs)(const AAASRCContext *const s, fn(StateContext) *stc, const ftype tau)
{
    fn(FilterParams) *params = s->params;

    stc->e = params->r_beta * pow(params->r_alpha, tau);

    for (int b = 0; b < NB_PAIR; b++) {
        ftype g  = params->fp[b].p_gamma;
        ftype th = params->fp[b].p_theta;
        ftype ph = params->fp[b].p_phi;
        ftype z  = params->fp[b].p_zeta;

        stc->fs[b].c =  z * pow(g, tau)     * sin(th * tau + ph);
        stc->fs[b].d = -z * pow(g, tau + 1) * sin(th * (tau - 1) + ph);
    }
}

static void fn(aaasrc)(AVFilterContext *ctx, AVFrame *in, AVFrame *out, const int ch)
{
    const AAASRCContext *const s = ctx->priv;
    const itype *src = (const itype *)in->extended_data[ch];
    itype *dst = (itype *)out->extended_data[ch];
    fn(StateContext) *const state = s->state;
    fn(StateContext) *const stc = &state[ch];
    fn(FilterParams) *params = s->params;
    const ftype r_alpha = params->r_alpha;
    const int max_reset = s->max_reset;
    int n_in_samples = in->nb_samples;
    const int floor_T = s->floor_T;
    const int ceil_T = s->ceil_T;
    const ftype dp = s->dp;
    ftype e = stc->e;
    int o = 0;

    for (int i = 0; i < n_in_samples; i++) {
        int next_k, next_plus, n;
        ftype next_phase;

        if (stc->r >= max_reset) {
            fn(init_coeffs)(s, stc, stc->phase);
            stc->r = 0;
            e = stc->e;
        } else {
            const int q = !stc->plus;

            stc->e *= params->r_E[q];

            for (int b = 0; b < NB_PAIR; b++) {
                fn(FilterState) *fs = &stc->fs[b];
                const ftype *M = params->fp[b].p_M[q];
                const ftype ic = fs->c;
                const ftype id = fs->d;

                fs->c = M[0] * ic + M[1] * id;
                fs->d = M[2] * ic + M[3] * id;
            }

            e = stc->e;
        }

        {
            const itype ix = src[i];
            ftype x = ix;
#if DEPTH == 8
            x -= 0x80;
#endif
#if DEPTH == 8 || DEPTH == 16 || DEPTH == 32
            x /= F(1U<<(DEPTH-1));
#endif
            stc->r_w += x * e;

            for (int b = 0; b < NB_PAIR; b++) {
                fn(FilterState) *fs = &stc->fs[b];

                fs->p_w0 += x * fs->c;
                fs->p_w1 += x * fs->d;
            }
        }

        next_phase = stc->phase + dp;
        if (next_phase < F(1.0)) {
            next_plus = 1;
            next_k = ceil_T;
        } else {
            next_plus = 0;
            next_phase -= F(1.0);
            next_k = floor_T;
        }

        stc->phase = next_phase;
        stc->plus = next_plus;
        stc->r++;

        n = 0;
        while (n < next_k) {
            ftype acc;

            stc->r_y = stc->r_w + r_alpha * stc->r_y;
            stc->r_w = F(0.0);
            acc = stc->r_y;

            for (int b = 0; b < NB_PAIR; b++) {
                const fn(FilterParam) *const fp = &params->fp[b];
                fn(FilterState) *fs = &stc->fs[b];
                const ftype p_y1 = fs->p_y1;
                ftype y = fs->p_w0 + fp->p_a1 * p_y1 + fp->p_a2 * fs->p_y2;

                fs->p_y2 = p_y1;
                fs->p_y1 = y;
                fs->p_w0 = fs->p_w1;
                fs->p_w1 = F(0.0);
                acc += y;
            }

#if DEPTH == 16 || DEPTH == 32
            dst[o] = CLIP(LRINT(acc * F(1U<<(DEPTH-1))));
#elif DEPTH == 8
            dst[o] = CLIP(LRINT(acc * F(1U<<(DEPTH-1)))) + 0x80;
#else
            dst[o] = acc;
#endif

            o++;
            n++;
        }
    }

    stc->out_idx = o;
}

static int fn(nb_output_samples)(AVFilterContext *ctx)
{
    AAASRCContext *s = ctx->priv;
    fn(StateContext) *state = s->state;
    fn(StateContext) *stc = &state[0];

    return stc->out_idx;
}
