// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// Target-only bench prototype: bind radio2_ysf's clean-room 9-byte frame sink to the RT-4D
// voice_play/rt4d_voice_modem/hf_voice 0x53/0x54 path. Compile-time gate off by default; the
// HF6853 0x52/0x53/0x54 contract is model-derived and not silicon/emulator validated.
#ifndef RFOUNDRY_RT4D_YSF_HF6853_SINK_H
#define RFOUNDRY_RT4D_YSF_HF6853_SINK_H

#if defined(RT4D_YSF_HF6853_BENCH) && RT4D_YSF_HF6853_BENCH
#include "mode/radio2_ysf.h"

extern const radio2_ysf_frame_sink_t rt4d_ysf_hf6853_sink;
#endif

#endif /* RFOUNDRY_RT4D_YSF_HF6853_SINK_H */
