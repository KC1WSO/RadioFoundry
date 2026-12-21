/* RX89 lean 8 kHz Codec 2 3200 decoder (LGPL-2.1 external temp prototype).
 *
 * Clean derivative of Codec 2 1.3.0 decode_3200:
 *  - 3200-only, 8 kHz state: MAX_AMP 80 model arrays, no encoder/W[] fields
 *  - internal forward-only tables (codebookd, Pn, forward twiddles, forward
 *    super twiddles, factors); inverse twiddles are exact conjugates
 *  - caller-supplied segmented arena; no heap allocation at run time
 *  - all decode scratch (Aw/a, x/Ww/Rw, FFT tmpbuf, H, Ex, A_, Sw, sw) is
 *    relocated from the stack into one 5,128 B workspace:
 *      ws_pw 256 floats (1,024 B)
 *      ws_xw 514 floats (2,056 B)  [a/Aw, x/Ww/Rw, Sw/sw]
 *      ws_tmp 256 COMP  (2,048 B)  [FFT tmpbuf, H+Ex+A_ (243 COMP)]
 *    In-place real FFT/IFFT scratch aliasing is valid because kiss_fftr reads
 *    all input into tmpbuf before writing freqdata and kiss_fftri reads all
 *    freqdata into tmpbuf before writing timedata.
 *  - phase synthesis runs immediately after the LPC spectrum FFT (before the
 *    post filter), keeping the same per-frame arithmetic order as the
 *    reference decode path while freeing Aw early.
 */
#include "codec2.h"
#include "codec2_fft.h"
#include "comp.h"
#include "defines.h"
#include "interp.h"
#include "lpc.h"
#include "lsp.h"
#include "postfilter.h"
#include "quantise.h"
#include "rx89_lean.h"
#include "sine.h"

#include <stddef.h>
#include <string.h>

/* Minimal decode-only state (target 4-byte pointers; host larger). */
struct CODEC2 {
  int mode;
  C2CONST c2const;
  int Fs;
  int n_samp;
  int m_pitch;
  codec2_fftr_cfg fftr_fwd_cfg;
  codec2_fftr_cfg fftr_inv_cfg;
  float *Sn_;
  float ex_phase;
  float bg_est;
  /* Only Wo/voiced of the previous decoded model feed interp_Wo in 3200. */
  float prev_wo;
  int prev_voiced;
  float prev_lsps_dec[LPC_ORD];
  float prev_e_dec;
  int lpc_pf;
  int bass_boost;
  float beta;
  float gamma;
  MODEL *dec_model; /* 2 MODELs */
  float *ws_pw;     /* FFT_ENC/2 floats */
  COMP *ws_xw;      /* 257 COMP / 512 floats */
  COMP *ws_tmp;     /* FFT_ENC/2 COMP */
};

#define RX89_MAX_SEGS 4u
struct rx89_alloc {
  void *const *ptrs;
  const size_t *lens;
  unsigned nseg;
  size_t used[RX89_MAX_SEGS];
};

/* First-fit across all supplied segments (each 8-byte aligned).  Callers
 * allocate the largest blocks first so the 4096+2616+2000 pool layout packs
 * without fragmentation. */
static void *rx89_alloc_block(struct rx89_alloc *a, size_t bytes) {
  size_t need = (bytes + 7u) & ~(size_t)7u;
  for (unsigned i = 0; i < a->nseg && i < RX89_MAX_SEGS; i++) {
    size_t off = (a->used[i] + 7u) & ~(size_t)7u;
    if (off <= a->lens[i] && need <= a->lens[i] - off) {
      void *p = (unsigned char *)a->ptrs[i] + off;
      a->used[i] = off + need;
      return p;
    }
  }
  return NULL;
}

static size_t rx89_align8(size_t n) { return (n + 7u) & ~(size_t)7u; }

size_t codec2_lean_arena_bytes(void) {
  size_t n = 0;
  n += rx89_align8(sizeof(struct CODEC2));
  n += 2u * rx89_align8(rx89_fftr_mem_bytes());
  n += rx89_align8(2u * 80u * sizeof(float)); /* Sn_ */
  n += rx89_align8(2u * sizeof(MODEL));
  n += rx89_align8((FFT_ENC / 2) * sizeof(float)); /* ws_pw */
  n += rx89_align8((FFT_ENC / 2 + 1) * sizeof(COMP)); /* ws_xw */
  n += rx89_align8((FFT_ENC / 2) * sizeof(COMP)); /* ws_tmp */
  return n;
}

struct CODEC2 *codec2_lean_create(void *const seg_ptrs[],
                                  const size_t seg_lens[], unsigned nseg) {
  struct rx89_alloc a;
  struct CODEC2 *c2;
  int i;

  if (seg_ptrs == NULL || seg_lens == NULL || nseg == 0u || nseg > RX89_MAX_SEGS) return NULL;
  for (unsigned i = 0; i < nseg; i++) {
    if (seg_ptrs[i] == NULL || ((uintptr_t)seg_ptrs[i] & 7u) != 0u) return NULL;
  }
  a.ptrs = seg_ptrs;
  a.lens = seg_lens;
  a.nseg = nseg;
  for (unsigned i = 0; i < RX89_MAX_SEGS; i++) a.used[i] = 0;

  /* Large workspace blocks first so 4096/2616/2000 pools pack cleanly. */
  void *ws_tmp = rx89_alloc_block(&a, (FFT_ENC / 2) * sizeof(COMP));
  void *ws_xw = rx89_alloc_block(&a, (FFT_ENC / 2 + 1) * sizeof(COMP));
  void *ws_pw = rx89_alloc_block(&a, (FFT_ENC / 2) * sizeof(float));
  void *dec_model = rx89_alloc_block(&a, 2u * sizeof(MODEL));
  void *sn = rx89_alloc_block(&a, 2u * 80u * sizeof(float));
  void *cfg_fwd = rx89_alloc_block(&a, rx89_fftr_mem_bytes());
  void *cfg_inv = rx89_alloc_block(&a, rx89_fftr_mem_bytes());
  c2 = (struct CODEC2 *)rx89_alloc_block(&a, sizeof(struct CODEC2));
  if (c2 == NULL || cfg_fwd == NULL || cfg_inv == NULL || sn == NULL ||
      dec_model == NULL || ws_pw == NULL || ws_xw == NULL || ws_tmp == NULL) {
    return NULL;
  }
  memset(c2, 0, sizeof(*c2));
  c2->mode = CODEC2_MODE_3200;
  c2->c2const = c2const_create(8000, N_S);
  c2->Fs = c2->c2const.Fs;
  c2->n_samp = c2->c2const.n_samp;
  c2->m_pitch = c2->c2const.m_pitch;
  c2->Sn_ = (float *)sn;
  c2->dec_model = (MODEL *)dec_model;
  c2->ws_pw = (float *)ws_pw;
  c2->ws_xw = (COMP *)ws_xw;
  c2->ws_tmp = (COMP *)ws_tmp;
  memset(c2->Sn_, 0, 2u * (size_t)c2->n_samp * sizeof(float));
  memset(c2->dec_model, 0, 2u * sizeof(MODEL));
  memset(c2->ws_pw, 0, (FFT_ENC / 2) * sizeof(float));
  memset(c2->ws_xw, 0, (FFT_ENC / 2 + 1) * sizeof(COMP));
  memset(c2->ws_tmp, 0, (FFT_ENC / 2) * sizeof(COMP));

  c2->fftr_fwd_cfg = rx89_fftr_init_mem(cfg_fwd, FFT_ENC, 0, (kiss_fft_cpx *)c2->ws_tmp);
  c2->fftr_inv_cfg = rx89_fftr_init_mem(cfg_inv, FFT_DEC, 1, (kiss_fft_cpx *)c2->ws_tmp);
  if (c2->fftr_fwd_cfg == NULL || c2->fftr_inv_cfg == NULL) return NULL;

  c2->bg_est = 0.0f;
  c2->ex_phase = 0.0f;
  c2->prev_wo = TWO_PI / c2->c2const.p_max;
  c2->prev_voiced = 0;
  for (i = 0; i < LPC_ORD; i++) {
    c2->prev_lsps_dec[i] = i * PI / (LPC_ORD + 1);
  }
  c2->prev_e_dec = 1.0f;
  c2->lpc_pf = 1;
  c2->bass_boost = 1;
  c2->beta = LPCPF_BETA;
  c2->gamma = LPCPF_GAMMA;
  (void)a;
  return c2;
}

void codec2_lean_destroy(struct CODEC2 *c2) { (void)c2; }

int codec2_bits_per_frame(struct CODEC2 *c2) {
  return (c2 != NULL && c2->mode == CODEC2_MODE_3200) ? 64 : 0;
}

int codec2_samples_per_frame(struct CODEC2 *c2) {
  return (c2 != NULL && c2->mode == CODEC2_MODE_3200) ? 160 : 0;
}

int codec2_bytes_per_frame(struct CODEC2 *c2) {
  int bits = codec2_bits_per_frame(c2);
  return (bits + 7) / 8;
}

void codec2_set_natural_or_gray(struct CODEC2 *c2, int gray) { (void)c2; (void)gray; }

static void rx89_interp_Wo(MODEL *interp, float prev_wo, int prev_voiced,
                           MODEL *next, float Wo_min) {
  float weight = 0.5f;
  if (interp->voiced && !prev_voiced && !next->voiced) interp->voiced = 0;
  if (interp->voiced) {
    if (prev_voiced && next->voiced)
      interp->Wo = (1.0 - weight) * prev_wo + weight * next->Wo;
    if (!prev_voiced && next->voiced) interp->Wo = next->Wo;
    if (prev_voiced && !next->voiced) interp->Wo = prev_wo;
  } else {
    interp->Wo = Wo_min;
  }
  interp->L = PI / interp->Wo;
}

#define RX89_WS_TMP_COMPS (FFT_ENC / 2)

static void rx89_lpc_post_filter(codec2_fftr_cfg fftr_fwd_cfg, float Pw[],
                                 float ak[], int order, float beta,
                                 float gamma, int bass_boost, float E,
                                 float *x, COMP *Ww) {
  int i;
  float e_before, e_after, gain, Pfw, coeff;

  for (i = 0; i < FFT_ENC; i++) x[i] = 0.0;
  x[0] = ak[0];
  coeff = gamma;
  for (i = 1; i <= order; i++) {
    x[i] = ak[i] * coeff;
    coeff *= gamma;
  }
  /* In-place real FFT: x (512 floats) and Ww (257 COMP) share ws_xw. */
  codec2_fftr(fftr_fwd_cfg, x, Ww);

  for (i = 0; i < FFT_ENC / 2; i++) {
    Ww[i].real = Ww[i].real * Ww[i].real + Ww[i].imag * Ww[i].imag;
  }
  for (i = 0; i < FFT_ENC / 2; i++) {
    Ww[i].real = sqrtf(Ww[i].real * Pw[i]);
  }
  e_before = 1E-4;
  for (i = 0; i < FFT_ENC / 2; i++) e_before += Pw[i];
  e_after = 1E-4;
  for (i = 0; i < FFT_ENC / 2; i++) {
    Pfw = powf(Ww[i].real, beta);
    Pw[i] *= Pfw * Pfw;
    e_after += Pw[i];
  }
  gain = e_before / e_after;
  gain *= E;
  for (i = 0; i < FFT_ENC / 2; i++) Pw[i] *= gain;
  if (bass_boost) {
    for (i = 0; i < FFT_ENC / 8; i++) Pw[i] *= 1.4 * 1.4;
  }
}

static void rx89_aks_to_M2_phase(struct CODEC2 *c2, float ak[], int order,
                                 MODEL *model, float E) {
  int i, m, am, bm;
  float r, Em, Am;
  COMP *xw = c2->ws_xw;
  COMP *tmp = c2->ws_tmp;
  COMP *H = tmp;
  COMP *Ex = tmp + (MAX_AMP + 1);
  COMP *A_ = tmp + 2 * (MAX_AMP + 1);
  float *a = (float *)xw;
  float *Pw = c2->ws_pw;

  /* DFT of A(exp(jw)) into Aw in-place in ws_xw. */
  for (i = 0; i < FFT_ENC; i++) a[i] = 0.0;
  for (i = 0; i <= order; i++) a[i] = ak[i];
  codec2_fftr(c2->fftr_fwd_cfg, a, xw);

  for (i = 0; i < FFT_ENC / 2; i++) {
    Pw[i] = 1.0 / (xw[i].real * xw[i].real + xw[i].imag * xw[i].imag + 1E-6);
  }

  /* sample_phase + phase_synth_zero_order before Aw is reused; H/Ex/A_ fit
   * in ws_tmp (3 * 81 COMP = 1,944 B <= 2,048 B). */
  r = TWO_PI / (FFT_ENC);
  for (m = 1; m <= model->L; m++) {
    int b = (int)(m * model->Wo / r + 0.5);
    H[m].real = xw[b].real;
    H[m].imag = -xw[b].imag;
  }
  c2->ex_phase += (model->Wo) * c2->n_samp;
  c2->ex_phase -= TWO_PI * floorf(c2->ex_phase / TWO_PI + 0.5);
  for (m = 1; m <= model->L; m++) {
    if (model->voiced) {
      Ex[m].real = cosf(c2->ex_phase * m);
      Ex[m].imag = sinf(c2->ex_phase * m);
    } else {
      float phi = TWO_PI * (float)codec2_rand() / CODEC2_RAND_MAX;
      Ex[m].real = cosf(phi);
      Ex[m].imag = sinf(phi);
    }
    A_[m].real = H[m].real * Ex[m].real - H[m].imag * Ex[m].imag;
    A_[m].imag = H[m].imag * Ex[m].real + H[m].real * Ex[m].imag;
    model->phi[m] = atan2f(A_[m].imag, A_[m].real + 1E-12);
  }

  if (c2->lpc_pf) {
    rx89_lpc_post_filter(c2->fftr_fwd_cfg, Pw, ak, order, c2->beta, c2->gamma,
                         c2->bass_boost, E, (float *)xw, xw);
  } else {
    for (i = 0; i < FFT_ENC / 2; i++) Pw[i] *= E;
  }

  for (m = 1; m <= model->L; m++) {
    am = (int)((m - 0.5) * model->Wo / r + 0.5);
    bm = (int)((m + 0.5) * model->Wo / r + 0.5);
    if (bm > FFT_ENC / 2) bm = FFT_ENC / 2;
    Em = 0.0;
    for (i = am; i < bm; i++) Em += Pw[i];
    Am = sqrtf(Em);
    model->A[m] = Am;
  }
}

static void ear_protection_lean(float in_out[], int n) {
  float max_sample, over, gain;
  int i;
  max_sample = 0.0;
  for (i = 0; i < n; i++)
    if (in_out[i] > max_sample) max_sample = in_out[i];
  over = max_sample / 30000.0;
  if (over > 1.0) {
    gain = 1.0 / (over * over);
    for (i = 0; i < n; i++) in_out[i] *= gain;
  }
}

static void rx89_synthesise_frame(struct CODEC2 *c2, short speech[],
                                  MODEL *model) {
  int i;
  COMP *Sw = c2->ws_xw;
  float *sw = (float *)c2->ws_xw;

  postfilter(model, &c2->bg_est);
  synthesise(c2->n_samp, c2->fftr_inv_cfg, c2->Sn_, model, NULL, 1, Sw, sw);
  for (i = 0; i < c2->n_samp; i++) c2->Sn_[i] *= 1.0f;
  ear_protection_lean(c2->Sn_, c2->n_samp);
  for (i = 0; i < c2->n_samp; i++) {
    if (c2->Sn_[i] > 32767.0)
      speech[i] = 32767;
    else if (c2->Sn_[i] < -32767.0)
      speech[i] = -32767;
    else
      speech[i] = c2->Sn_[i];
  }
}

static void codec2_decode_3200_lean(struct CODEC2 *c2, short speech[],
                                    const unsigned char *bits) {
  MODEL *restrict model = c2->dec_model;
  int lspd_indexes[LPC_ORD];
  float lsps[2][LPC_ORD];
  int Wo_index, e_index;
  float e[2];
  float ak[2][LPC_ORD + 1];
  int i, j;
  unsigned int nbit = 0;

  for (i = 0; i < 2; i++)
    for (j = 1; j <= MAX_AMP; j++) model[i].A[j] = 0.0;

  model[0].voiced = unpack(bits, &nbit, 1);
  model[1].voiced = unpack(bits, &nbit, 1);
  Wo_index = unpack(bits, &nbit, WO_BITS);
  model[1].Wo = decode_Wo(&c2->c2const, Wo_index, WO_BITS);
  model[1].L = PI / model[1].Wo;
  e_index = unpack(bits, &nbit, E_BITS);
  e[1] = decode_energy(e_index, E_BITS);
  for (i = 0; i < LSPD_SCALAR_INDEXES; i++) {
    lspd_indexes[i] = unpack(bits, &nbit, lspd_bits(i));
  }
  decode_lspds_scalar(&lsps[1][0], lspd_indexes, LPC_ORD);

  rx89_interp_Wo(&model[0], c2->prev_wo, c2->prev_voiced, &model[1],
                 c2->c2const.Wo_min);
  e[0] = interp_energy(c2->prev_e_dec, e[1]);
  interpolate_lsp_ver2(&lsps[0][0], c2->prev_lsps_dec, &lsps[1][0], 0.5,
                       LPC_ORD);

  for (i = 0; i < 2; i++) {
    lsp_to_lpc(&lsps[i][0], &ak[i][0], LPC_ORD);
    rx89_aks_to_M2_phase(c2, &ak[i][0], LPC_ORD, &model[i], e[i]);
    apply_lpc_correction(&model[i]);
    rx89_synthesise_frame(c2, &speech[c2->n_samp * i], &model[i]);
  }

  c2->prev_wo = model[1].Wo;
  c2->prev_voiced = model[1].voiced;
  c2->prev_e_dec = e[1];
  for (i = 0; i < LPC_ORD; i++) c2->prev_lsps_dec[i] = lsps[1][i];
}

void codec2_decode(struct CODEC2 *c2, short speech[],
                   const unsigned char *bits) {
  if (c2 == NULL || speech == NULL || bits == NULL) return;
  codec2_decode_3200_lean(c2, speech, bits);
}

void codec2_decode_ber(struct CODEC2 *c2, short speech[],
                       const unsigned char *bits, float ber_est) {
  (void)ber_est;
  codec2_decode(c2, speech, bits);
}

void codec2_destroy(struct CODEC2 *c2) { (void)c2; }
struct CODEC2 *codec2_create(int mode) { (void)mode; return NULL; }
void codec2_set_lpc_post_filter(struct CODEC2 *c2, int enable, int bass_boost,
                                float beta, float gamma) {
  if (c2 == NULL) return;
  c2->lpc_pf = enable;
  c2->bass_boost = bass_boost;
  c2->beta = beta;
  c2->gamma = gamma;
}
