# SPDX-License-Identifier: MIT
# RT-4D feature defaults. The part has 48 KB of SRAM and 246 KB of flash, so the core's maximal set
# does not fit. Stock DMR runs on the HF6853 baseband; P25/NXDN symbol transport goes through the
# patched HF6853 image and boards/rt4d/air_rt4d.c (docs/spec/rt4d-hf6853-patch.md).
#
# The HF6853 owns stock DMR framing and voice. For P25 (and the other air modes) the patched HF6853 streams
# 8 kHz mu-law microphone capture (D1 08) and plays B5 opt 7 playback over USART3; boards/rt4d/audio_hal.c turns
# that into the core's PCM audio (hal_audio_t) so the P25/IMBE voice path can run on the AT32. There is no local
# software AMBE+2 codec: P25 Phase 2/NXDN 9-byte voice frames use the HF6853 built-in vocoder through the V5.2
# 0x52/0x53/0x54 voice tap (boards/rt4d/hf_voice.c, board.voice_modem; hardware validation still required).
# APRS receive audio tap still cannot run here.
# P25 voice (IMBE, 3960 B state) borrows the 4 KB storage sector buffer while a P25 channel runs, because the
# AT32's 48 KB SRAM has no room for a second static copy. Storage jobs defer while it is held.
BOARD_P25_VOICE_LEND := y

# Test-image profile (RT4D_P25P2_TEST=y): P25 trunking + Phase 2 + the HF6853 0x52/0x53/0x54 voice tap with no
# software codec. Cuts optional features so the combined build fits the AT32's 48 KiB SRAM / 238 KiB flash;
# release/default builds are unchanged. Command-line CONFIG_* still wins. See docs/dev/rt4d-p25p2-test-image.md.
ifeq ($(RT4D_P25P2_TEST),y)
CONFIG_P25_TRUNK ?= y
CONFIG_P25_PHASE2 ?= y
CONFIG_AM_RX ?= n
CONFIG_BCAST_FM ?= n
CONFIG_SCAN ?= n
CONFIG_UI_SETTINGS ?= n
CONFIG_VOLUME_BAR ?= n
CONFIG_DTMF ?= n
CONFIG_RX_EXT ?= n
CONFIG_VOX ?= n
CONFIG_REF_TRIM ?= n
CONFIG_SPEAKER_SELECT ?= n
CONFIG_BATTERY_SAVE ?= n
endif
# Default build: the generic config/features.mk defaults enable these, but the RT-4D has no board hook/glue for them:
# board.c sets no CAP_AM_RX/CAP_BCAST_FM and has no rx_ext bands; rt4d_radio has no ref_trim/speaker_select; and
# rx_am()/tx_dtmf()/rx_sleep()/mic_level() are stubs (false/empty/0). Keep them off to reclaim flash;
# command-line CONFIG_*=y still builds them.
CONFIG_AM_RX ?= n
CONFIG_BCAST_FM ?= n
CONFIG_DTMF ?= n
CONFIG_RX_EXT ?= n
CONFIG_VOX ?= n
CONFIG_REF_TRIM ?= n
CONFIG_SPEAKER_SELECT ?= n
CONFIG_BATTERY_SAVE ?= n
# CONFIG_IMBE follows CONFIG_P25 now that board.audio (audio_hal.c) provides the PCM path.
CONFIG_DMR ?= y
# Finished RT-4D build: stock-HF6853 per-channel AES-256 voice policy is on by default (clear on channels
# without a selected key; LMR only, never encrypted amateur bands).
CONFIG_DMR_PRIVACY ?= y
CONFIG_DMR_AES ?= y
# The optional DMR services do not fit beside P25 and NXDN in 246 KB: measured, they cost 57,848 B of
# flash and 12,096 B of RAM (hardware-rt4d.md, sizes)
CONFIG_DMR_SMS ?= n	# texting: about 6.6 KB of RAM, which the codeplug layer now needs
CONFIG_DMR_TMS ?= n
CONFIG_DMR_ARS ?= n
CONFIG_DMR_LRRP ?= n
CONFIG_DMR_SIGNALING ?= n
CONFIG_DMR_EMERGENCY ?= n
CONFIG_DMR_ROAMING ?= n
CONFIG_DMR_TRUNK ?= n
CONFIG_DMR_TALKER_ALIAS ?= n
CONFIG_DMR_GPS ?= n
CONFIG_DMR_UDP_COMPRESS ?= n
CONFIG_FM ?= y
CONFIG_BEEP ?= y
CONFIG_SIG_TONES ?= n	# voice & data focus: no custom signaling-tone chains
CONFIG_FM_TX_TONES ?= n	# voice & data focus: no roger beep / 1750 Hz burst
CONFIG_VFO ?= y
CONFIG_VFO_DMR ?= $(if $(filter y,$(RT4D_VFO_DUAL12)),y,n)
CONFIG_SCAN ?= y
# DUAL_WATCH is derived from SCAN in config/features.mk; pinning it here made "CONFIG_SCAN=n" an
# invalid combination in the CI matrix.
CONFIG_CHANNEL_LIST ?= n	# voice & data focus: no channel list / channel-zone editors
# CHANNEL_EDIT and ZONE_EDIT are derived from CHANNEL_LIST in config/features.mk. Setting them here as
# well made "CONFIG_CHANNEL_LIST=n" (a CI matrix entry) fail the dependency check.
CONFIG_CONTACT_EDIT ?= n
CONFIG_KEY_ASSIGN ?= n	# voice & data focus: no Settings > Keys remapping
CONFIG_UI_SETTINGS ?= y
CONFIG_VOLUME_BAR ?= y
CONFIG_CRASH_LOG ?= n
CONFIG_CRASH_REPORT ?= n	# its screen and report cost about 40 KB of flash
CONFIG_CRASH_SCREEN ?= n
CONFIG_LANG_ES ?= n	# one UI language: the budget is 246 KB
CONFIG_WATCHDOG ?= y
CONFIG_SUPPORT_INFO ?= n
CONFIG_CPS_OPENFW ?= n	# the CPS runs over the USB host link, which the UART pins rule out
CONFIG_CPS_FAST ?= n
CONFIG_STUB_ENTRY ?= n
CONFIG_DEBUGLINK ?= n
CONFIG_TASK_STACKS ?= n
CONFIG_UI_COLOR ?= n	# 1 bpp monochrome panel
CONFIG_FONT_XL ?= n
CONFIG_FONT_AA ?= n
CONFIG_FONT_BIG ?= n

# No USB: PA11/PA12 carry USART6, the K1 host link
CONFIG_USB ?= n
CONFIG_HOSTLINK ?= n
CONFIG_USB_NETWORK ?= n
CONFIG_NET_PPP ?= n

# Nothing that needs the USB network adapter or a bigger RAM
CONFIG_NET_TCP ?= n
CONFIG_NET_KISS ?= n
CONFIG_NET_HTTP ?= n
CONFIG_NET_HTTP_GZIP ?= n
CONFIG_NET_WEBCTL ?= n
CONFIG_NET_RIGCTL ?= n
CONFIG_NET_APRSIS ?= n
CONFIG_NET_USRP ?= n
CONFIG_MDNS ?= n
CONFIG_TFTP ?= n
CONFIG_SNMP ?= n
CONFIG_SFR ?= n
CONFIG_HOTSPOT ?= n
CONFIG_ZONE_SHARE ?= n
CONFIG_DMR_IP_GATEWAY ?= n
CONFIG_DMR_CONTROL_STATION ?= n

# P25/NXDN use the HF6853 symbol air provider; APRS receive has no audio tap on this board
CONFIG_P25 ?= y
# P25 trunk listen-only (P25T channels) is part of the finished protocol set; Phase 2 stays off on the
# 48 KB AT32 (trunk+Phase 2 without the cut test profile overflows RAM).
CONFIG_P25_TRUNK ?= y
CONFIG_P25_PHASE2 ?= n
CONFIG_NXDN ?= y
CONFIG_NXDN_SCRAMBLER ?= n
CONFIG_APRS ?= n
CONFIG_APRS_RX ?= n
CONFIG_APRS_IGATE ?= n

# No GPS receiver and no satellite tracking on this radio
CONFIG_GPS ?= n
CONFIG_GPS_SKY ?= n
CONFIG_SATELLITE_TLE ?= n
CONFIG_POSITION ?= n

# No Bluetooth module and no vibration motor
CONFIG_BT_PTT ?= n
CONFIG_VIBRATE ?= n

BOARD_UNSUPPORTED += BT_PTT	# no Bluetooth module on this radio
BOARD_UNSUPPORTED += VIBRATE	# no vibration motor
BOARD_UNSUPPORTED += NAND_STORAGE	# the data flash is SPI NOR, not SPI NAND
BOARD_UNSUPPORTED += APRS_RX	# no receive-audio path to the MCU: the baseband owns the audio
BOARD_UNSUPPORTED += GPS	# no GPS receiver on this radio
BOARD_UNSUPPORTED += GPS_SKY	# no GPS receiver on this radio
BOARD_UNSUPPORTED += UI_COLOR	# the panel is 1 bpp monochrome
BOARD_UNSUPPORTED += USB	# no USB data port: PA11/PA12 are USART6, the K1 host link
BOARD_UNSUPPORTED += USB_NETWORK	# the network adapter needs that USB port
BOARD_UNSUPPORTED += NET_PPP	# PPP runs over that USB port

# FM remains the guaranteed bring-up/recovery mode; DMR/P25/NXDN build on the HF6853 path.
BOARD_REQUIRED := FM

# Left out of tools/ci.sh's maximal configuration because the port does not carry them yet.
# Hardware could, the glue does not: the voice frames never reach the MCU (the HF6853 owns them).
BOARD_NOT_WRITTEN += HOTSPOT	# needs voice frames on the MCU: the baseband owns them
BOARD_NOT_WRITTEN += HOTSPOT_SPLIT	# needs the hotspot (above)
BOARD_NOT_WRITTEN += SFR	# needs the voice frames on the MCU (above)
BOARD_NOT_WRITTEN += SFR_DUALPATH_RX	# needs SFR (above)
BOARD_NOT_WRITTEN += SFR_CWID	# needs SFR (above)
BOARD_NOT_WRITTEN += VOICE_CAPTURE	# needs an audio tap: the voice stays in the baseband
# Not implemented for this port at all (no network/hostlink stack on the K1 serial radio).
BOARD_NOT_WRITTEN += NET_TCP NET_KISS NET_HTTP NET_HTTP_GZIP NET_WEBCTL NET_RIGCTL NET_APRSIS MDNS
BOARD_NOT_WRITTEN += TFTP TFTP_IDDB IDDB_COMPACT SNMP DMR_CONTROL_STATION ZONE_SHARE
BOARD_NOT_WRITTEN += APRS APRS_AFSK APRS_DMR APRS_IGATE SATELLITE_TLE
BOARD_NOT_WRITTEN += DMR_TRUNK DMR_TRUNK_TX DMR_TRUNK_SUPL DMR_TRUNK_GW DMR_IP_GATEWAY DMR_UDP_COMPRESS
# P25/NXDN are enabled through the HF6853 air provider (air_rt4d.c); P25 trunk listen-only is enabled above,
# while P25 Phase 2 and NXDN scrambler stay out.

# Left out of the maximal configuration for flash budget only (246 KB): these build, but not all at once.
MAXIMAL_SKIP := LANG_ZH CJK_GLYPHS LANG_DEFAULT_ZH LANG_ES LANG_IT LANG_FR LANG_DEFAULT_ES \
	LANG_DEFAULT_IT LANG_DEFAULT_FR FONT_XL FONT_AA DEBUGLINK DEBUG_MEM CPS_OPENFW CPS_FAST \
	TASK_STACKS CRASH_SCREEN FAULT_TRACE SUPPORT_INFO BACKLIGHT_TEST
