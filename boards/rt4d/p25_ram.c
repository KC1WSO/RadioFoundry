// SPDX-License-Identifier: MIT
// K1-only on-controller clear fixture. No air session, board audio or modem.
#if defined(RT4D_P25_RAM) && defined(RT4D_K1_UPDATE)
#include "p25_ram.h"
#include "audio_service.h"
#include "hal_time.h"
#include "sim_vectors.h"
#include "private_p25.inc"

// Compile the native queue, priming and IMBE playback with private globals.
// Never bind or mutate the normal P25 singleton, its mixer or its audio HAL.
#define p25VoiceRxClockAllowed ramVoiceRxClockAllowed
#define p25VoiceRxFull ramVoiceRxFull
#define p25VoiceInit ramVoiceInit
#define p25VoiceBegin ramVoiceBegin
#define p25VoicePoll ramVoicePoll
#define p25VoiceTx ramVoiceTx
#define p25VoiceSetMicGainQ8 ramVoiceSetMicGainQ8
#define p25VoiceEnd ramVoiceEnd
#define p25VoiceStreaming ramVoiceStreaming
#define p25VoiceSetMixer ramVoiceSetMixer
#define p25VoiceSetMicGate ramVoiceSetMicGate
#define p25VoiceSetSpkGainQ8 ramVoiceSetSpkGainQ8
#define p25VoiceHooks ramVoiceHooks
#define p25VoiceGetStats ramVoiceGetStats
#define p25VoiceResetStats ramVoiceResetStats
#define p25VoiceAudioBlock ramVoiceAudioBlock
#include "p25/p25Voice.c"

_Static_assert(sizeof(p25_voice_mem_t) <= 4096, "voice scratch");
_Static_assert(sizeof(sim_p25_dibits) == 557, "recheck synthetic fixture");
enum { RUNNING = 1, DONE, CANCELLED, REFUSED, OVERRUN };
static struct {
	air_framer_t fr;
	p25_call_rx_t call;
	uint8_t hard[P25_UNIT_BYTES_MAX];
	rt4d_audio_service_t sink;
	uint32_t hash, start, last, max_service, max_block;
	uint16_t gap, elapsed;
	uint8_t state, kind, generation, records, pending, nonzero, late;
} r;

static bool pop(uint8_t *frame, void *ctx)
{
	(void)ctx;
	if (!r.pending) return false;
	r.pending--;
	memset(frame, 0xff, RT4D_AUDIO_CAPTURE_LEN);
    if (r.kind==7) {
        static const uint8_t tone[16]={255,185,171,164,160,164,171,185,255,57,43,36,32,36,43,57};
        for(unsigned i=0;i<RT4D_AUDIO_CAPTURE_LEN;i++)frame[i]=tone[i%16];
    }
	return true;
}

static bool play(const uint8_t *p, uint8_t n, uint8_t *room, void *ctx)
{
	(void)ctx;
	if (!n || !p || !r.sink.stream.speaker) return false;
	for (unsigned i = 0; i < n; ++i) r.hash = (r.hash ^ p[i]) * 16777619u;
	*room = 127;
	return true;
}

static void block(const int16_t *mic, int16_t *pcm, void *ctx)
{
	uint32_t t = hal_micros();
	ramVoiceAudioBlock(mic, pcm, ctx);
	if (r.kind==7) {
        uint8_t coded[P25_IMBE_BYTES];
        if (tx_voice(coded,NULL)) {
            ++r.records;
            if(memcmp(coded,imbe_silence,sizeof coded))++r.nonzero;
            for(unsigned i=0;i<sizeof coded;i++)r.hash=(r.hash^coded[i])*16777619u;
        }
    }
    uint32_t cost = hal_micros() - t;
	if (cost > r.max_block) r.max_block = cost;
	for (unsigned i = 0; i < AUDIO_BLOCK_SAMPLES; ++i) {
		if (pcm[i]) {
			r.nonzero++;
			break;
		}
	}
}

static bool start_ram(audio_block_cb_t cb, void *ctx)
{
	return cb == ramVoiceAudioBlock && rt4d_audio_service_start(&r.sink, block, ctx);
}
static void stop_ram(void) { rt4d_audio_service_stop(&r.sink); }
static void route_ram(bool on) { rt4d_audio_service_speaker(&r.sink, on); }
static const hal_audio_t audio = {
	.start = start_ram, .stop = stop_ram, .speaker_pcm = route_ram, .slow_start = true
};
static const p25_call_sink_t calls = {
	.start = rx_start, .update = rx_update, .voice = rx_voice, .end = rx_end
};

bool p25_ram_busy(void) { return r.state == RUNNING; }

bool p25_ram_begin(uint8_t kind, void *scratch, uint32_t now)
{
	if (p25_ram_busy()) return false;
	uint8_t gen = r.generation + 1u;
	memset(&r, 0, sizeof r);
	ramVoiceResetStats();
	r.generation = gen;
	r.kind = kind;
	r.state = REFUSED;
	if (!scratch || (uintptr_t)scratch % _Alignof(p25_voice_mem_t) ||
	    (kind < 1u || kind > 7u)) return false;
	const rt4d_audio_service_ops_t ops = { .pop_capture = pop, .play = play };
	if (!rt4d_audio_service_init(&r.sink, &ops, NULL)) return false;
	p25_call_rx_init(&r.call, kind>=3 ? 0xf7e : 0x293, &calls, NULL);
	air_framer_init(&r.fr, &p25_air_mode, &r.call.rx, r.hard, NULL, P25_UNIT_SYMS_MAX);
	ramVoiceInit(&audio);
	ramVoiceBegin(scratch);
    if (kind == 7u) ramVoiceTx(true); // private codec only, no radio provider
	ramVoicePoll();
	if (!ramVoiceStreaming()) {
		ramVoiceEnd();
		return false;
	}
	r.hash = 2166136261u;
	r.start = r.last = now;
	r.state = RUNNING;
	return true;
}

static void finish(uint8_t state)
{
	ramVoiceEnd();
	r.state = state;
}

void p25_ram_abort(void)
{
	if (p25_ram_busy()) finish(CANCELLED);
}

// D1 08 arrivals at 8,16,23 ms and D1 06 at 27 ms per 30 ms group,
// rounded up from the host wire model. Retain its four-capture bound.
// No UART traffic is generated or consumed here.
void p25_ram_poll(uint32_t now)
{
	if (!p25_ram_busy()) return;
	uint32_t t = hal_micros(), dt = now - r.start, gap = now - r.last;
	r.last = now;
	if (gap > r.gap) r.gap = gap > 65535u ? 65535u : gap;
	r.elapsed = dt > 65535u ? 65535u : dt;
	unsigned group = dt / 30u, offset = dt % 30u;
	unsigned due = group >= 24 ? 72 : 3*group + (offset >= 8) + (offset >= 16) + (offset >= 23);
	if (dt > 800u || due - r.sink.stats.frames_in > 4u) {
		finish(OVERRUN);
		return;
	}
	r.pending = due - r.sink.stats.frames_in;
	for (unsigned k = 0; r.kind != 7 && k < 2 && r.records < 16 && dt >= 27u + 30u*r.records; ++k) {
		uint8_t data[36];
		unsigned pos = 36u*r.records;
		unsigned left = sizeof(sim_p25_dibits) - pos;
		memset(data, 0x5f, sizeof data);
		if (r.kind == 1u) memcpy(data, sim_p25_dibits + pos, left < 36 ? left : 36);
		if (r.kind >= 3u && r.kind <= 6u) memcpy(data, saved[r.kind-3u]+pos, sizeof data);
		air_chunk_t c = { .hard = data, .nsyms = 144, .sync_at = -1 };
		air_framer_rx(&r.fr, &c);
		r.records++;
	}
	rt4d_audio_service_poll(&r.sink);
	uint32_t cost = hal_micros() - t;
	if (cost > r.max_service) r.max_service = cost;
	if (cost > 25000u) r.late++;
	if (r.sink.stats.frames_in == 72u) finish(DONE);
}

static void put32(uint8_t *p, uint32_t n)
{
	for (unsigned i = 0; i < 4u; ++i) p[i] = n >> (8*i);
}

void p25_ram_report(uint8_t out[31])
{
	const rt4d_audio_stream_stats_t *s = &r.sink.stream.stats;
	out[0] = 6;
	out[1] = r.state;
	out[2] = r.kind;
	out[3] = r.generation;
	out[4] = r.records;
	out[5] = r.sink.stats.frames_in;
	out[6] = r.sink.stats.blocks;
	out[7] = r.kind==7 ? stats.tx_encoded : stats.rx_in;
	out[8] = stats.rx_frames;
	out[9] = r.nonzero;
	out[10] = r.call.stats.calls;
	out[11] = (stats.rx_bad != 0) | ((stats.rx_concealed != 0) << 1) |
		  ((stats.rx_underruns != 0) << 2) | ((stats.rx_overflows != 0) << 3) |
		  ((s->out_overflows || s->out_discarded || r.sink.stats.play_fail) << 4);
	out[12] = s->play_bytes;
	out[13] = s->play_bytes >> 8;
	put32(out+14, r.hash);
	put32(out+18, r.max_service);
	put32(out+22, r.max_block);
	out[26] = r.gap;
	out[27] = r.gap >> 8;
	out[28] = r.elapsed;
	out[29] = r.elapsed >> 8;
	out[30] = r.late;
}
#endif
