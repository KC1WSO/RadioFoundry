#!/bin/sh
# SPDX-License-Identifier: MIT
set -eu
cd "$(dirname "$0")"

cross=${CROSS:-arm-none-eabi-}
ARM_CC="${cross}gcc" ARM_OBJCOPY="${cross}objcopy" sh ./codec2/build.sh "$PWD/build/voice"

voice_objects=
for object in codebookd.o codec2_lean.o interp.o kiss_fft.o kiss_fftr.o lpc.o lsp.o pack.o phase.o postfilter.o quantise.o rx89_tables.o sine.o wave.o; do
    file="build/voice/$object"
    if [ ! -f "$file" ]; then
        printf 'Missing %s. Build the companion Codec 2 source first.\n' "$file" >&2
        exit 1
    fi
    voice_objects="${voice_objects:+$voice_objects }$file"
done

make -B "-j${JOBS:-4}" stack-check build/crash-only/rfoundry_rt4d.bin \
    "CROSS=$cross" \
    "RT4D_M17_LEAN_EXTRA_OBJS=$voice_objects" \
    RELEASE= RFOUNDRY_GIT_TIME= RFOUNDRY_GIT_SOURCE=unknown RFOUNDRY_GIT_REPO= \
    BOARD=rt4d \
    RT4D_FAST=y \
    RT4D_K1_MAINTENANCE_ONLY=y \
    RT4D_FIELD_NO_VECTORS=y \
    BUILD=build/crash-only \
    K1_UPDATE=y \
    CONFIG_MODE_PACK=y \
    CONFIG_P25=y \
    CONFIG_P25_TRUNK=n \
    CONFIG_NXDN=y \
    CONFIG_NXDN_VFO_RATES=y \
    RT4D_IDLE_WATCH=y \
    RT4D_REFW_DMR_RX01=n \
    RT4D_NXDN_VFO_HISTORY=y \
    RT4D_VFO_DUAL12=y \
    CONFIG_DMR_PRIVACY=n \
    CONFIG_DMR_AES=n \
    CONFIG_SCAN=n \
    CONFIG_DSTAR_D107=y \
    RT4D_M17_LEAN=y \
    RT4D_R2_SHARED_RX=n \
    RT4D_YSF_HF6853_BENCH=y \
    RT4D_YSF_D107_PLAYOUT=y \
    RT4D_YSF_D107_RX=y \
    LTO=1 \
    'OPT=-Oz -DRT4D_AIR_TX_STAGE_DIAG=1 -DRT4D_RX_WITNESS=1 -DRT4D_RX_ADMISSION_WITNESS=1 -DRT4D_CHANNEL_STEP_WITNESS=0 -DCONFIG_P25_VFO_DISCOVERY=1' \
    CONFIG_VOLUME_BAR=n \
    OPT_HOT=-Oz \
    LTO_3P=1 \
    LTO_EXCLUDE= \
    CONFIG_VFO_DMR=y \
    RT4D_MIXED_CHANNEL_RX=y \
    CONFIG_BEEP=n \
    CONFIG_DIAG=n \
    CONFIG_CRASH_LOG=y \
    CONFIG_CRASH_SCREEN=n \
    CONFIG_UI_SETTINGS=n \
    RT4D_CRASH_COMPACT_STORE=y \
    RFOUNDRY_VERSION=a81f689e \
    CONFIG_RADIO2_TX=y \
    RT4D_FIELD_YSF_TX=y \
    RT4D_SHARED_FEC=y
python3 tools/verify_alpha_build.py
