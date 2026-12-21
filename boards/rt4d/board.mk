# SPDX-License-Identifier: MIT
# Draft RT-4D build facts. The platform is the existing AT32F43x platform for now; a dedicated
# at32f423 platform may replace it if the HAL diverges.
PLATFORM   := at32f423
MCU        := at32f423
# The factory loader keeps the first 10 KB (0x08000000-0x080027FF, five 2 KB sectors); the application starts at
# 0x08002800 and its vector table is copied there (SCB->VTOR). See docs/reverse-engineering/rt4d-evidence.md for how
# the base was established.
APP_BASE   := 0x08002800
BOARD_T_NAME := RT-4D

# TODO: confirm the BK4819/BK1080 driver directories.
BOARD_DIRS := boards/rt4d \
	drivers/display/st7567 \
	drivers/rf/rfbus \
	drivers/rf/bk4819 \
	drivers/rf/subaudio \
	drivers/flash/spi_nor \
	drivers/input/keymatrix \
	drivers/input/sharedptt \
	drivers/bus/i2c_gpio \
	drivers/bus/spi_bitbang

# 128x64 monochrome panel. TODO: confirm indexed/1bpp and the exact frame-buffer size.
# The FreeRTOS heap is 24 KB by default (platform/at32f423/FreeRTOSConfig.h). 11 KB is what lets DMR with
# talker alias, texting and GPS sit beside P25 and NXDN in 48 KB of SRAM: measured 48,536 B, and make
# stack-check passes (the least free is the idle task's 24 B). 11 KiB also leaves room for the finished
# protocol build (DMR AES + P25 trunk listen + P25/NXDN voice).
# K1 diagnostic builds use 32 extra words each on K1 and idle. Grow the
# 12 KiB heap by both increments so startup and UI keep their allocation budget.
# The lean M17 decoder runs on the radio task and needs a larger task stack.
ifeq ($(RT4D_M17_LEAN),y)
RT4D_K1_HEAP_BYTES := 13248
RT4D_NORMAL_HEAP_BYTES := 11968
MCU_DEFS += -DRADIO_TASK_STACK=952
else
RT4D_K1_HEAP_BYTES := 12544
RT4D_NORMAL_HEAP_BYTES := 11264
endif
ifeq ($(K1_UPDATE),y)
MCU_DEFS += -DconfigTOTAL_HEAP_SIZE=$(RT4D_K1_HEAP_BYTES) -DconfigMINIMAL_STACK_SIZE=176 -DRT4D_HOST_STACK_WORDS=192
else
MCU_DEFS += -DconfigTOTAL_HEAP_SIZE=$(RT4D_NORMAL_HEAP_BYTES)
ifneq ($(filter y,$(RT4D_R2_SHARED_RX) $(RT4D_MIXED_CHANNEL_RX)),)
# Ordinary Radio 2: move 64 words from start (640 B modeled spare)
# to idle and host, matching their diagnostic stacks at fixed heap size.
MCU_DEFS += -DSTART_TASK_STACK=576 -DconfigMINIMAL_STACK_SIZE=176 -DRT4D_HOST_STACK_WORDS=192
else
MCU_DEFS += -DRT4D_HOST_STACK_WORDS=160
endif
endif
# Read-only K1 receiver diagnostics. Independent of the updater/bench drive.
ifeq ($(RT4D_K1_PULL),y)
MCU_DEFS += -DRT4D_K1_PULL=1
ifeq ($(RT4D_K1_AUDIO),y)
MCU_DEFS += -DRT4D_K1_AUDIO=1
endif
endif
# Bring-up only: print each key's matrix bit on USART6 (PA11, 115200) to lock the physical key map
ifeq ($(KEY_PROBE),y)
MCU_DEFS += -DRT4D_KEY_PROBE
endif
# Keep section garbage collection effective during LTO code generation.
# A single partition also allows cross-file constants to fold together.
BOARD_LTO_FLAGS := -ffunction-sections -fdata-sections -flto-partition=one
MCU_DEFS += -DGFX_INDEXED=0 -DGFX_MAX_ROWS=64u -DGFX_FB_BYTES=1024u -DGFX_MONO_WIDTH=128 -DGFX_MONO_HEIGHT=64
# 128x64 panel: the layout never selects the 12x24 font class; leave its table out
MCU_DEFS += -DUI_FONT_12X24=0
# The RT-4D's receiver is hot: level 3 is the usable default here, not the core's 5
MCU_DEFS += -DRADIO_SQUELCH_DEFAULT=3

# Diagnostic build with K1 diagnostics + no-button updater (retains the resident updater at top of app flash).
ifeq ($(K1_UPDATE),y)
MCU_DEFS += -DRT4D_K1_UPDATE
ifneq ($(RT4D_FIELD_NO_VECTORS),y)
MCU_DEFS += -DRT4D_DIAG
endif
EXTRA_BIN_SECTIONS := .updater
endif

# Diagnostic: mirror HF6853 USART3 frames to the K1 port (USART6). Build with BB_TRACE=y.
ifeq ($(BB_TRACE),y)
MCU_DEFS += -DRT4D_BB_TRACE
endif

# Diagnostic: probe the HF6853 at boot and mirror the exchange to K1. Build with BB_PROBE=y.
ifeq ($(BB_PROBE),y)
MCU_DEFS += -DRT4D_BB_PROBE
endif

# Diagnostic: raw USART6 (PA11/PA12) echo on K1. Phase 1 polls STS/DT with no interrupt at all, phase 2 uses
# USART6_IRQn. Every byte prints its raw STS, so PA12/MUX8/pull/baud and the NVIC path are separated in one boot.
# Build with K1_ECHO=y.
ifeq ($(K1_ECHO),y)
MCU_DEFS += -DRT4D_K1_ECHO
endif

# BOARD-23 test-only synthetic TX encoder/framer capture into a RAM ring: no RF/PA/tx()/PTT/0x06/call-start
# path. Off by default; enable only for an offline/board test build (RT4D_TX_SINK_TEST=y). The module is an
# empty translation unit without the define, and the extra core engines are only added when explicitly enabled.
ifeq ($(RT4D_TX_SINK_TEST),y)
MCU_DEFS += -DRT4D_TX_SINK_TEST=1
BOARD_CORE_DIRS += core/m17 core/ysf core/dstar
endif

# Parallel Radio 1 discriminator acquisition, independent of programmed RX.
ifeq ($(RT4D_VFO_DUAL12),y)
ifneq ($(CONFIG_VFO_DMR),y)
$(error RT4D_VFO_DUAL12 needs CONFIG_VFO_DMR=y for manual DMR watch)
endif
ifneq ($(RT4D_IDLE_WATCH)$(CONFIG_NXDN)$(CONFIG_P25),yyy)
$(error RT4D_VFO_DUAL12 requires RT4D_IDLE_WATCH, CONFIG_NXDN and CONFIG_P25)
endif
ifeq ($(RT4D_MIXED_CHANNEL_RX),y)
ifneq ($(CONFIG_DSTAR_D107)$(RT4D_M17_LEAN)$(RT4D_YSF_D107_RX),yyy)
$(error Mixed channel RX requires all Radio 2 decoders)
endif
# Group equally aligned sections to reduce padding in this combined image.
BOARD_LTO_FLAGS += -Wl,--sort-section=alignment
MCU_DEFS += -DRT4D_MIXED_CHANNEL_RX=1 -DCONFIG_M17_VFO_RX=1
else ifeq ($(CONFIG_DSTAR_D107),y)
$(error Shared static D107 requires RT4D_MIXED_CHANNEL_RX)
endif
ifneq ($(filter y,$(CONFIG_P25_PHASE2) $(RT4D_R2_SHARED_RX)),)
$(error RT4D_VFO_DUAL12 requires exclusive discriminator ownership)
endif
MCU_DEFS += -DRT4D_P25_D106_RX=CONFIG_IMBE -DCONFIG_RT4D_VFO_DUAL12=1 -DCONFIG_VFO_DMR_WATCH=1
MCU_DEFS += -DCONFIG_P25_VFO_DISCOVERY=1
endif

ifeq ($(RT4D_FAST),y)
MCU_DEFS += -DRT4D_FAST=1 -DINPUT_LONG_MS=300 -DINPUT_FIND_EARLY=1
endif
ifeq ($(RT4D_IDLE_WATCH),y)
MCU_DEFS += -DRT4D_IDLE_WATCH=1
endif

ifeq ($(RT4D_SHARED_FEC),y)
MCU_DEFS += -DFEC_SHARE_K5_VITERBI=1 -DYSF_SHARE_GOLAY=1 -DM17_SHARE_GOLAY=1 -DAMBE_SHARE_GOLAY=1
endif

# Keep NXDN acquisition records through the asynchronous mode request.
ifeq ($(RT4D_NXDN_VFO_HISTORY),y)
MCU_DEFS += -DRT4D_NXDN_VFO_HISTORY=1
endif

# Optional YSF receive via the shared mode controller and modem playback sink.
ifeq ($(RT4D_YSF_HF6853_BENCH),y)
ifeq ($(RT4D_NXDN_VFO_HISTORY),y)
# Keep the combined scan bench within application flash. GCC can resolve
# additional pointer targets at LTO without changing the hot DSP flags.
BOARD_LTO_FLAGS += -fipa-pta
endif
MCU_DEFS += -DRT4D_YSF_HF6853_BENCH=1 -DYSF_MODEM_SINK=1 -DR2_YSF_TARGET_SINK_ONLY=1
BOARD_CORE_FILES += core/mode/radio2_ysf.c core/ysf/ysf.c core/ysf/ysf_rx_stream.c
endif

ifeq ($(RT4D_YSF_D107_PLAYOUT),y)
ifneq ($(RT4D_YSF_HF6853_BENCH),y)
$(error RT4D_YSF_D107_PLAYOUT requires RT4D_YSF_HF6853_BENCH=y)
endif
MCU_DEFS += -DYSF_D107_PLAYOUT=1
BOARD_CORE_FILES += core/mode/radio2_ysf_slots.c
endif

ifeq ($(RT4D_YSF_D107_RX),y)
ifneq ($(RT4D_YSF_D107_PLAYOUT)$(CONFIG_DSTAR_D107)$(CONFIG_MODE_PACK),yyy)
$(error RT4D_YSF_D107_RX requires RT4D_YSF_D107_PLAYOUT=y CONFIG_DSTAR_D107=y CONFIG_MODE_PACK=y)
endif
MCU_DEFS += -DYSF_D107_RX=1 -DRADIO_MEDIA_MS=5
BOARD_CORE_FILES += core/ysf/ysf_fich_soft.c core/ysf/ysf_vd1_voice.c core/dmr/ambe/ambeFec.c
endif

# Joint Radio 2 sizing option. Phase 2 needs unclaimed D107 records.
ifeq ($(RT4D_R2_SHARED_RX),y)
ifneq ($(RT4D_M17_LEAN)$(CONFIG_DSTAR_D107)$(CONFIG_MODE_PACK),yyy)
$(error RT4D_R2_SHARED_RX requires RT4D_M17_LEAN=y CONFIG_DSTAR_D107=y CONFIG_MODE_PACK=y)
endif
MCU_DEFS += -DRT4D_R2_SHARED_RX=1 -DCONFIG_M17_VFO_RX=1
endif

# RX104 isolated reduced-profile M17 receive integration: real radio-mode/audio
# binding using the clean-room MIT M17 core + external lean Codec 2 decoder ABI.
# Off by default; requires CONFIG_MODE_PACK=y and caller-supplied out-of-tree
# LGPL decoder objects in RT4D_M17_LEAN_EXTRA_OBJS (never vendored here).
ifeq ($(RT4D_M17_LEAN),y)
MCU_DEFS += -DRT4D_M17_LEAN=1
BOARD_CORE_FILES += core/mode/radio2_m17.c core/m17/m17.c core/m17/m17_rx_stream.c \
	core/m17/m17_rx_voice.c core/m17/m17_rx_voice_lean_backend.c core/m17/m17_rx_voice_mem.c
# Keep the radio-task M17 call chain visible as explicit frames in stack-check
# instead of LTO inlining the protocol decoder into vfo_auto_service.
LTO_EXCLUDE += core/mode/radio2_m17.c core/m17/m17.c core/m17/m17_rx_stream.c \
	core/m17/m17_rx_voice.c core/m17/m17_rx_voice_lean_backend.c core/m17/m17_rx_voice_mem.c
EXTRA_OBJS += $(RT4D_M17_LEAN_EXTRA_OBJS)
endif

# Isolated development option: integrate the canonical MIT donor DMR RX-01/RX-02
# single-step controller parser at the real USART3 byte ingress with an explicit
# upload/reply split and bounded pending-item queue. Off by default; never a
# production/default switch. Retains the donor LICENSE/HANDOFF and source files.
ifeq ($(RT4D_REFW_DMR_RX01),y)
MCU_DEFS += -DRT4D_REFW_DMR_RX01=1
BOARD_INC += boards/rt4d/refw/include
BOARD_CORE_FILES += boards/rt4d/refw/src/dmr_rx.c
endif

# Isolated FM + filtered DMR receive diagnostic.
ifeq ($(RT4D_RX3),y)
ifeq ($(CONFIG_P25),y)
MCU_DEFS += -DCONFIG_STOCK_DMR_RECOVERY=1 -DRT4D_P25_RAM=1 -DRT4D_FIELD_P25_RX=1 -DRT4D_FIELD_P25_TX=1 -DRT4D_KEY_TRACE=1 -DRT4D_P25_D106_RX=CONFIG_IMBE
endif
ifneq ($(K1_UPDATE)$(CONFIG_DMR)$(CONFIG_FM)$(CONFIG_VFO_DMR)$(CONFIG_NXDN),yyyyn)
$(error RX3 requires the FM/DMR K1 diagnostic profile)
endif
MCU_DEFS += -DRT4D_PCM_RX_ONLY=1 -DCONFIG_VFO_DMR_WATCH=1
ifeq ($(RT4D_STANDALONE),y)
MCU_DEFS += -DRT4D_LOCAL_PTT=1 -DCONFIG_VFO_DMR_DIRECT=1 -DCONFIG_VFO_DMR_LOCAL_PTT=1 -DCONFIG_VFO_DMR_DISCOVERY=1 -DRT4D_FIELD_AUDIO=1
endif
endif

# Field build retains K1 update, omits canned simulator waveforms.
ifeq ($(RT4D_P25_PAIRED_DIAG),y)
ifneq ($(RT4D_K1_MAINTENANCE_ONLY)$(CONFIG_P25),yy)
$(error Paired P25 diagnostic requires maintenance-only K1 and P25)
endif
MCU_DEFS += -DRT4D_P25_PAIRED_DIAG=1
endif

ifeq ($(RT4D_FIELD_NO_VECTORS),y)
MCU_DEFS += -DRT4D_FIELD_NO_VECTORS=1 -DCONFIG_STOCK_DMR_RECOVERY=1
endif

ifeq ($(RT4D_K1_MAINTENANCE_ONLY),y)
ifneq ($(K1_UPDATE)$(RT4D_FIELD_NO_VECTORS),yy)
$(error Maintenance-only K1 requires field profile and resident updater)
endif
MCU_DEFS += -DRT4D_K1_MAINTENANCE_ONLY=1 -DCONFIG_VFO_DMR_LOCAL_PTT=1
endif

ifeq ($(RT4D_CRASH_COMPACT_STORE),y)
MCU_DEFS += -DCRASH_CM_COMPACT_STORE=1
endif

# The field route has no trusted NOR/qualified modem binding by default.
ifeq ($(RT4D_FIELD_YSF_TX),y)
ifneq ($(CONFIG_RADIO2_TX)$(RT4D_K1_MAINTENANCE_ONLY)$(RT4D_YSF_D107_RX),yyy)
$(error RT4D_FIELD_YSF_TX needs Radio 2 TX, maintenance-only K1 and YSF media service)
endif
MCU_DEFS += -DRT4D_FIELD_YSF_TX=1
BOARD_CORE_FILES += core/mode/ysf_tx_reservation.c
endif
