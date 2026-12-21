// SPDX-License-Identifier: MIT
#include "dstar_d107.h"
#include <string.h>

#if DSTAR_LEGACY_PFCS
#error "D1 07 replay requires complemented D-STAR P_FCS"
#endif

enum { N = DSTAR_D107_TAPS, HISTORY = DSTAR_D107_HISTORY, OPENING = 1847,
       PREFIX = 79, BITS = PREFIX + DSTAR_HEADER_CODED_BITS, FRAME = 240 };

_Static_assert(sizeof(dstar_d107_scratch) <= MBE_BUF_WORDS*sizeof(int32_t),
               "synthesis scratch exceeded");
_Static_assert(sizeof(((dstar_d107 *)0)->samples) + sizeof(((dstar_d107_scratch *)0)->history)
               >= (HISTORY+1)/2, "packed sample capacity");

static uint8_t *packed(const dstar_d107 *r, unsigned i)
{
    // Only the scanner writes samples without a bound codec. Its ring
    // is the first member of dstar_d107_probe.
    uint8_t *tail = r->scratch ? r->scratch->history : ((dstar_d107_probe *)r)->tail;
    return tail + (i/2 - sizeof(r->samples));
}

static void put(dstar_d107 *r, unsigned i, unsigned nibble)
{
    uint8_t *p = i/2 < sizeof(r->samples) ? &r->samples[i/2] : packed(r, i);
    if (i & 1) *p = (uint8_t)((*p & 0xf0) | nibble);
    else *p = (uint8_t)((*p & 15) | (nibble << 4));
}

static int sample(const dstar_d107 *r, unsigned i)
{
    // Immediately after a reset or interruption, earlier samples are
    // unavailable. Never interpret old codec scratch as a prefix.
    if (i + r->available < HISTORY) return 0;
    i += r->head;
    if (i >= HISTORY) i -= HISTORY;
    uint8_t pair = i/2 < sizeof(r->samples) ? r->samples[i/2] : *packed(r, i);
    unsigned nibble = (i & 1) ? pair & 15 : pair >> 4;
    return (int)(nibble ^ 8) - 8;
}

// The first 79 known bits sampled 5 times per bit, averaged in pairs,
// smoothed by [1,4,6,4,1], then differenced at lag 3. The preamble's
// interior repeats every five samples. See dstar_header_replay.py.
static int reference(unsigned i)
{
    static const int8_t cycle[] = {-13,-13,5,16,5};
    static const int8_t tail[] = {
        6,22,21,10,2,-1,-6,-16,-23,-15,6,22,21,8,-8,-22,-28,-22,-8,
        8,21,22,6,-13,-13,5,16,5,-15,-23,-16,-6,-1,0,0,0,0
    };
    if (i < 2) return i ? -15 : -23;
    return i < 194 - sizeof(tail) ? cycle[i % 5] : tail[i - (194 - sizeof(tail))];
}

// Fast unpacking is valid only within a single contiguous part of the
// ring. Return a byte pointer and the first nibble's offset in that byte.
static const uint8_t *span(const dstar_d107 *r, unsigned pos, unsigned n,
                           unsigned *offset)
{
    if (pos+n > HISTORY || pos+r->available < HISTORY) return NULL;
    unsigned slot = r->head+pos;
    if (slot >= HISTORY) slot -= HISTORY;
    unsigned split = 2*sizeof(r->samples);
    *offset = slot & 1;
    if (slot+n <= split) return r->samples+slot/2;
    if (slot >= split && slot+n <= HISTORY) return packed(r, slot);
    return NULL;
}

static inline int value_at(const uint8_t *bytes, unsigned k)
{
    unsigned pair = bytes[k/2];
    return (int)(((k & 1) ? pair & 15 : pair >> 4) ^ 8) - 8;
}

static int correlate(const dstar_d107 *r, unsigned start)
{
    int total = 0, energy = 0, dot = 0;
    int n = 194 - (int)start;
    // Most tests use just the final 34 differences. Unpack directly
    // when this whole short window is contiguous in one allocation.
    unsigned offset;
    const uint8_t *p = start == 160 ? span(r, 172, 37, &offset) : NULL;
    if (p) {
        for (unsigned i = 0; i < 34; ++i) {
            unsigned k = offset+i;
            unsigned a = p[k/2], b = p[(k+3)/2];
            int low = (int)(((k&1) ? a&15 : a>>4) ^ 8);
            int high = (int)(((k&1) ? b>>4 : b&15) ^ 8);
            int x = high-low;
            total += x;
            energy += x*x;
            dot += x*reference(160+i);
        }
    } else {
        for (unsigned i = start; i < 194; ++i) {
            int x = sample(r, 15+i) - sample(r, 12+i);
            total += x;
            energy += x*x;
            dot += x*reference(i);
        }
    }
    // Integer sums of w and n*sum(w*w)-sum(w)^2 for the full and
    // frame-sync-only windows. Thresholds are .60 and .45 respectively.
    int power = n*energy - total*total;
    if (4*power < n*n) return 0;
    dot = n*dot + total*(start ? 84 : 73);
    float threshold = start ? .45f*.45f*223192.f : .60f*.60f*5514165.f;
    if ((float)dot*dot <= threshold*power) return 0;
    return dot < 0 ? -1 : 1;
}

// Twice the 2.5 sample symbol period is five samples. Each parity
// therefore needs only five fresh taps per bit after the first two.
// Keep quarter-sample interpolation in exact signed quarter units.
static void features(const dstar_d107 *r, unsigned base, unsigned bit, bool reuse,
                     int8_t row[N])
{
    unsigned from = reuse ? N-5 : 0;
    if (reuse) memmove(row, row+5, N-5);
    unsigned pos = base + (bit*10+3)/4 + from;
    unsigned offset;
    const uint8_t *p = span(r, pos, N-from+1, &offset);
    if (p) {
        int a = value_at(p, offset);
        for (unsigned i = from; i < N; ++i) {
            int b = value_at(p, ++offset);
            row[i] = (int8_t)(r->polarity*((bit & 1) ? 3*a+b : a+3*b));
            a = b;
        }
        return;
    }
    int a = pos < HISTORY ? sample(r, pos) : 0;
    for (unsigned i = from; i < N; ++i, ++pos) {
        if (pos+1 >= HISTORY) {
            row[i] = 0;
            continue;
        }
        int b = sample(r, pos+1);
        row[i] = (int8_t)(r->polarity*((bit & 1) ? 3*a+b : a+3*b));
        a = b;
    }
}

static unsigned upper(unsigned i)
{
    return i*(2*N+1-i)/2;
}

// Solve the regularized normal equations using in-place symmetric
// elimination. Positive unit ridge keeps pivots positive on flat inputs.
enum fit_stage { IDLE, INITIAL, DECISION, REFINEMENT, SLICE, PARSE, VALIDATED };
enum { ROWS = 64 }; // multiple of four for independently packed slices

static bool fit(dstar_d107 *r, enum fit_stage stage)
{
    unsigned count = stage == INITIAL ? PREFIX : BITS;
    // The second decision pass has the same design matrix. Its upper
    // triangle already stores the elimination coefficients. Only the
    // right-hand side changes. Validated labels later reuse that memory.
    bool reuse = stage == REFINEMENT;
    int8_t rows[2][N], first[2][N];
    float *gram = r->scratch->work.gram;
    // The earlier fit needs the old taps for decisions. The validated
    // pass instead keeps the coded labels and accumulates in taps.
    float *rhs = stage == VALIDATED ? r->taps : r->scratch->rhs;
    unsigned begin = r->chunk*ROWS;
    unsigned end = begin+ROWS < count ? begin+ROWS : count;
    if (!begin) {
        if (!reuse) memset(gram, 0, sizeof(r->scratch->work.gram));
        memset(rhs, 0, sizeof(r->taps));
    }
    for (unsigned b = begin; b < end; ++b) {
        int8_t *row = rows[b%2];
        features(r, 0, b, b>=begin+2, row);
        unsigned bit;
        if (b < 64) bit = 1-(b&1);
        else if (b < PREFIX) bit = (DSTAR_FRAMESYNC_WORD >> (78-b)) & 1;
        else if (stage != VALIDATED) {
            // Use previous decisions directly, without a separate slice pass.
            float z = 0;
            for (unsigned j = 0; j < N; ++j) z += r->taps[j]*row[j];
            bit = z > 0;
        } else bit = 1-((r->scratch->dibits[b/4] >> (7-2*(b%4))) & 1);
        for (unsigned i = 0; i < N; ++i) rhs[i] += bit ? row[i] : -row[i];
        if (!reuse) {
            unsigned k = 0;
            for (unsigned i = 0; i < 5; ++i) {
                float value = row[i];
                for (unsigned j = i; j < N; ++j) gram[k++] += value*row[j];
            }
        }
    }
    if (end < count) {
        ++r->chunk;
        return true;
    }
    r->chunk = 0;
    // A five-column shift advances both factors by two symbols.
    // Subtract the old first pair and add the last pair, in either
    // order. Products sum to at most 739*32*32, exact in binary32.
    if (!reuse) {
        features(r, 0, 0, false, first[0]);
        features(r, 0, 1, false, first[1]);
        for (unsigned i = 5; i < N; ++i) {
            for (unsigned j = i; j < N; ++j) {
                gram[upper(i)+j-i] = gram[upper(i-5)+j-i]
                    - first[0][i-5]*first[0][j-5] - first[1][i-5]*first[1][j-5]
                    + rows[0][i]*rows[0][j] + rows[1][i]*rows[1][j];
            }
        }
        for (unsigned k = 0; k < N*(N+1)/2; ++k) gram[k] *= .0625f;
        for (unsigned i = 0; i < N; ++i) gram[upper(i)] += 1;
    }
    for (unsigned i = 0; i < N; ++i) r->taps[i] = rhs[i]*.25f;
    for (unsigned i = 0; i < N; ++i) {
        float *a = r->scratch->work.gram + upper(i);
        if (!(a[0] > 0.f)) return false;
        for (unsigned j = i+1; j < N; ++j) {
            float factor = a[j-i]/a[0];
            float *dst = r->scratch->work.gram + upper(j);
            if (!reuse) for (unsigned k = j; k < N; ++k) dst[k-j] -= factor*a[k-i];
            r->taps[j] -= factor*r->taps[i];
        }
    }
    for (unsigned i = N; i-- > 0;) {
        const float *a = r->scratch->work.gram + upper(i);
        for (unsigned j = i+1; j < N; ++j) r->taps[i] -= a[j-i]*r->taps[j];
        r->taps[i] /= a[0];
    }
    return true;
}

static void slice(dstar_d107 *r, unsigned base, unsigned first, unsigned count, uint8_t *out)
{
    int8_t rows[2][N];
    memset(out, 0, (count+3)/4);
    for (unsigned i = 0; i < count; ++i) {
        float z = 0;
        int8_t *row = rows[i%2];
        features(r, base, first+i, i>=2, row);
        for (unsigned j = 0; j < N; ++j) z += r->taps[j]*row[j];
        if (z <= 0) out[i/4] |= (uint8_t)(0x80u >> (2*(i%4)));
    }
}

static void acquire(dstar_d107 *r)
{
    int sign = correlate(r, 160);
    if (!sign || correlate(r, 0) != sign) return;
    if (!r->credits) {
        ++r->throttled;
        return;
    }
    --r->credits;
    ++r->attempts;
    r->polarity = (int8_t)sign;
    r->stage = INITIAL;
}

static void parse(dstar_d107 *r, dstar_rx_voice_t *v)
{
    r->stage = IDLE;
    dstar_rx_voice_reset(v);
    dstar_rx_voice_push_dibits(v, r->scratch->dibits, BITS);
    if (v->stream.in_call && v->call_active && v->header_valid) {
        if (dstar_header_is_data(&v->header)) {
            dstar_rx_voice_reset(v);
            return;
        }
        // Reconstruct labels from the validated raw header, preserving
        // all 41 octets. This never modifies any received marker or voice
        // bit. Reuse the idle normal-equation workspace to avoid putting
        // two additional 660-byte arrays on the stack.
        dstar_scrambler sc;
        uint8_t *bits = r->scratch->work.labels.bits;
        uint8_t *coded = r->scratch->work.labels.coded;
        dstar_bytes_to_bits_lsb(v->header.raw, DSTAR_HEADER_INFO_BYTES, bits);
        bits[DSTAR_HEADER_INFO_BITS] = bits[DSTAR_HEADER_INFO_BITS+1] = 0;
        dstar_conv_encode(bits, DSTAR_HEADER_ENCODER_IN_BITS, coded);
        dstar_interleave(coded, coded);
        dstar_scrambler_init(&sc);
        dstar_scrambler_apply(&sc, coded, coded, DSTAR_HEADER_CODED_BITS);
        memset(r->scratch->dibits, 0, sizeof(r->scratch->dibits));
        for (unsigned i = PREFIX; i < BITS; ++i)
            if (!coded[i-PREFIX]) r->scratch->dibits[i/4] |= (uint8_t)(0x80u >> (2*(i%4)));
        r->stage = VALIDATED;
    }
}

// The acquisition ring stays frozen until this candidate is resolved.
static void resume(dstar_d107 *r, dstar_rx_voice_t *v)
{
    if (r->stage == SLICE) {
        unsigned first = r->chunk*ROWS;
        unsigned count = BITS-first < ROWS ? BITS-first : ROWS;
        slice(r, 0, first, count, r->scratch->dibits+first/4);
        if (first+count < BITS) ++r->chunk;
        else {
            r->chunk = 0;
            r->stage = PARSE;
        }
        return;
    }
    if (r->stage == PARSE) {
        parse(r, v);
        return;
    }
    if (!fit(r, r->stage)) {
        if (r->stage == VALIDATED) dstar_rx_voice_reset(v);
        r->stage = IDLE;
        r->chunk = 0;
        return;
    }
    if (r->chunk) return;
    if (r->stage == VALIDATED) {
        r->stage = IDLE;
        // The first frame needs only the preceding 14 samples. Retire
        // the acquisition extension before any audio synthesis can run.
        int8_t tail[14];
        for (unsigned i = 0; i < sizeof(tail); ++i)
            tail[i] = (int8_t)sample(r, HISTORY-sizeof(tail)+i);
        for (unsigned i = 0; i < sizeof(tail); ++i) put(r, i, (unsigned)tail[i] & 15);
        r->head = r->available = sizeof(tail);
        r->until_frame = FRAME+12;
        r->phase = 0;
    } else {
        ++r->stage;
    }
}

static unsigned distance(const dstar_d107 *r, unsigned start, unsigned n, uint32_t word)
{
    unsigned errors = 0;
    for (unsigned k = 0; k < n; ++k) {
        unsigned i = start + k;
        unsigned b = 1-((r->scratch->dibits[i/4] >> (7-2*(i%4))) & 1);
        errors += b ^ ((word >> (n-1-k)) & 1);
    }
    return errors;
}

static void frame(dstar_d107 *r, dstar_rx_voice_t *v)
{
    // Do not continue synthesizing frames from a flat discriminator.
    unsigned i = HISTORY-FRAME;
    int first = sample(r, i);
    while (++i < HISTORY && sample(r, i) == first) {}
    if (i == HISTORY) {
        ++r->loss;
        dstar_rx_voice_reset(v);
        return;
    }
    // The 739-bit opener is odd. Start the filter on the odd sample
    // phase and retain the 12 subsequent samples needed by the last bit.
    slice(r, HISTORY-FRAME-N-1, 1, DSTAR_FRAME_BITS, r->scratch->dibits);
    unsigned alt = distance(r, 0, 32, 0xaaaaaaaau);
    unsigned term = (alt > 16 ? 32-alt : alt) +
                    distance(r, 32, 16, DSTAR_TERMINATION_SYNC_WORD << 1);
    if (term == 0) {
        dstar_rx_voice_push_dibits(v, r->scratch->dibits, DSTAR_TERMINATION_BITS);
        return;
    }
    if (term <= 3) {
        // Conservative interruption. Never synthesize a termination event.
        ++r->interrupted;
        dstar_rx_voice_reset(v);
        return;
    }
    if (!r->phase) {
        unsigned errors = distance(r, DSTAR_VOICE_BITS, DSTAR_RESYNC_BITS, DSTAR_RESYNC_WORD);
        if (errors > 3) {
            ++r->loss;
            dstar_rx_voice_reset(v);
            return;
        }
        if (errors) ++r->near_sync;
    }
    dstar_rx_voice_push_dibits(v, r->scratch->dibits, DSTAR_FRAME_BITS);
    r->phase = (r->phase + 1) % DSTAR_RESYNC_INTERVAL_FRAMES;
    if (v->call_active) r->until_frame = FRAME;
}

static void append_sample(dstar_d107 *r, unsigned nibble)
{
    put(r, r->head, nibble);
    if (++r->head == HISTORY) r->head = 0;
    if (++r->refill == FRAME) {
        r->refill = 0;
        if (r->credits < 4) ++r->credits;
    }
    if (r->available < HISTORY) ++r->available;
}

size_t dstar_d107_scan(dstar_d107_probe *probe, const uint8_t *bytes, size_t first, size_t count)
{
    dstar_d107 *r = &probe->ring;
    for (size_t i = first; i < 2*count; ++i) {
        append_sample(r, value_at(bytes, i) & 15);
        if (r->available < OPENING) continue;
        acquire(r);
        if (r->stage != IDLE) {
            r->stage = IDLE;
            r->saved_low = (i & 1) ? 0 : 16 | (bytes[i/2] & 15);
            return i+1;
        }
    }
    return 0;
}

void dstar_d107_resume(const dstar_d107_probe *probe, dstar_d107 *r, dstar_rx_voice_t *v)
{
    *r = probe->ring;
    r->scratch = &v->mem->acquisition;
    memcpy(r->scratch->history, probe->tail, sizeof(probe->tail));
    r->stage = INITIAL;
}

static void push(dstar_d107 *r, dstar_rx_voice_t *v, unsigned nibble)
{
    // After an exact end the old queue can still be draining. Retain
    // a rolling prefix until synthesis is idle before extending history.
    if (r->head == 2*sizeof(r->samples) && v->q_count) {
        memmove(r->samples, r->samples+FRAME/2, sizeof(r->samples)-FRAME/2);
        r->head -= FRAME;
        r->available = r->head;
    }
    append_sample(r, nibble);
    if (r->until_frame) {
        if (!--r->until_frame) {
            frame(r, v);
            if (r->until_frame) {
                // Keep the 26 samples needed at the next frame boundary.
                memmove(r->samples, r->samples+FRAME/2, (N+1)/2);
                r->head = r->available = N+1;
            }
        }
    } else if (r->available >= OPENING && !v->q_count) {
        acquire(r);
    }
}

void dstar_d107_reset(dstar_d107 *r, dstar_rx_voice_t *v)
{
    if (r) {
        memset(r, 0, sizeof(*r));
        r->credits = 4;
        if (v && v->mem) r->scratch = &v->mem->acquisition;
    }
    if (v && v->mem) dstar_rx_voice_reset(v);
}

bool dstar_d107_pending(const dstar_d107 *r)
{
    return r && (r->stage != IDLE || r->saved_low);
}

bool dstar_d107_step(dstar_d107 *r, dstar_rx_voice_t *v,
                     const uint8_t *bytes, size_t count, size_t *consumed)
{
    if (!consumed) return false;
    *consumed = 0;
    if (!r || !v || !v->mem || r->scratch != &v->mem->acquisition ||
        (!bytes && count) || v->stream.cfg.polarity != DSTAR_POLARITY_NORMAL) return false;
    if (r->stage != IDLE) {
        resume(r, v);
        return true;
    }
    if (r->saved_low) {
        unsigned nibble = r->saved_low & 15;
        r->saved_low = 0;
        push(r, v, nibble);
        return true;
    }
    while (*consumed < count && *consumed < DSTAR_D107_STEP_BYTES) {
        uint8_t pair = bytes[(*consumed)++];
        push(r, v, pair >> 4);
        if (r->stage != IDLE) {
            r->saved_low = 16 | (pair & 15);
            break;
        }
        push(r, v, pair & 15);
        if (r->stage != IDLE) break;
    }
    return true;
}

size_t dstar_d107_push(dstar_d107 *r, dstar_rx_voice_t *v,
                       const uint8_t *bytes, size_t count)
{
    size_t done = 0;
    while (done < count || dstar_d107_pending(r)) {
        size_t n;
        if (!dstar_d107_step(r, v, bytes ? bytes+done : NULL, count-done, &n)) break;
        done += n;
    }
    return done;
}
