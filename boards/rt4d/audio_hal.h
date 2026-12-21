// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// RT-4D PCM audio HAL (Task 08/09): a hal_audio_t whose 20 ms blocks are the HF6853 audio bridge.
//
// The patched HF6853 streams 10 ms D1 08 mu-law microphone frames while a calibration/air stream runs, and plays
// B5 opt 7 mu-law chunks through its DAC. rt4d_audio_service turns two capture frames into one 20 ms block
// (mic samples in, speaker samples out) and paces the output as <=80-byte B5 opt 7 chunks. This file binds that
// data plane to hal_audio_t so the P25/IMBE voice path (and beeps while it runs) can use it. The same bridge
// transport is injectable for host tests via rt4d_audio_hal_bind().
#ifndef RFOUNDRY_RT4D_AUDIO_HAL_H
#define RFOUNDRY_RT4D_AUDIO_HAL_H

#include <stdbool.h>
#include <stdint.h>

#include "audio_service.h"
#include "hal_audio.h"

// Board transport used by the audio HAL; all calls run in the radio task (never an ISR).
typedef struct {
	// Pop one 80-byte/10 ms D1 08 mu-law capture record (rt4d_baseband_audio_pop).
	bool (*pop_capture)(uint8_t ulaw[RT4D_AUDIO_CAPTURE_LEN]);
	// Send <=127 mu-law playback bytes as B5 opt 7 and return the FIFO free bytes from the ACK.
	bool (*send)(const uint8_t *ulaw, uint8_t len, uint8_t *free_out);
	// Ask the baseband for the FIFO free count without queueing audio (B5 opt 5/6 refresh).
	bool (*query_free)(bool mode2400, uint8_t *free_out);
	// Optional: PCM speaker route (hal_audio_t.speaker_pcm) changed. The board opens/closes the HF6853 DAC
	// route and speaker amplifier (PA2) here; NULL in pure host tests.
	void (*speaker_route)(bool on);
	// Preserve accepted D-STAR sample audio during a normal call-end close.
	bool (*drain_speaker)(void);
} rt4d_audio_hal_ops_t;

#if RT4D_P25_D106_RX
void rt4d_audio_hal_p25_record(void);
#endif
#if CONFIG_MODE_PACK
// Pass the return value of mode_control_feed for live D106 only. The
// owner check separates bridge clients. YSF and D-STAR share one address
// and the mode controller checks which one can accept the record.
void rt4d_audio_hal_r2_record(const void *owner, unsigned accepted);
#endif

// Bind the board transport (or a host test fake). Resets the audio HAL state.
void rt4d_audio_hal_bind(const rt4d_audio_hal_ops_t *ops);
// Tell the HAL which symbol rate mode the HF6853 is in (B5 opt 5 free-count query; false = 4800 sym/s).
void rt4d_audio_hal_set_mode(bool mode2400);
// Radio task poll: drain D1 08 capture frames, run 20 ms block callbacks and pace playback. Returns blocks produced.
uint8_t rt4d_audio_hal_poll(void);
// True while the HAL stream is started.
bool rt4d_audio_hal_streaming(void);
// Last nonempty playback write failed. FIFO backpressure alone is not a failure.
bool rt4d_audio_hal_play_failed(void);
// Statistics (host tests / diagnostics).
void rt4d_audio_hal_get_stats(rt4d_audio_service_stats_t *svc, rt4d_audio_stream_stats_t *stream);

// The board's hal_audio_t table (board.audio).
extern const hal_audio_t rt4d_audio;
extern const hal_audio_t rt4d_modem_clock;

#endif
