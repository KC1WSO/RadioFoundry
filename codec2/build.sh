#!/bin/sh
# SPDX-License-Identifier: MIT
set -eu
cd "$(dirname "$0")"
output=${1:-objects}
compiler=${ARM_CC:-arm-none-eabi-gcc}
objcopy=${ARM_OBJCOPY:-arm-none-eabi-objcopy}
mkdir -p "$output"
flags='-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -ffunction-sections -fdata-sections'
defines='-DNDEBUG -DCODEC2_MODE_EN_DEFAULT=0 -DCODEC2_MODE_3200_EN=1 -DRX38_EXTFLASH=1 -DRX89_LEAN_DECODE=1'
for name in codebookd codec2_lean interp kiss_fft kiss_fftr lpc lsp pack phase postfilter quantise rx89_tables sine; do
    source="src/$name.c"
    if [ "$name" = codebookd ]; then
        source=generated/codebookd.c
    fi
    "$compiler" $flags $defines -Os -std=gnu11 -fno-common -Isrc -Igenerated -c "$source" -o "$output/$name.o"
    "$objcopy" --redefine-sym sinf=voice_sin --redefine-sym cosf=voice_cos "$output/$name.o"
done
"$compiler" $flags -Oz -c src/codec-math.c -o "$output/wave.o"
