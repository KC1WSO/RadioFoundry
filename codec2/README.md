# RT-4D lean Codec 2 source bundle

This bundle recreates the 14 ARM objects supplied to the RadioFoundry RT-4D controller link for alpha build `8e66b8e2`. It provides the Codec 2 1.3.0 derivative used for M17 3200 receive audio, its included tables and headers, and the RadioFoundry trigonometric helper. The contents are associated with the AT32 controller only.

## Build and compare

Install a complete Arm GNU bare-metal toolchain with newlib on the build host. The reference is Arm GNU Toolchain 16.2.Rel1, GCC 16.2.1 dated 2026-12-01. The build script requires a POSIX shell and GNU Arm GCC and objcopy on PATH. Set `ARM_CC` or `ARM_OBJCOPY` to specify another installation. A different compiler release can produce different code or section sizes.

```sh
./build.sh
python3 verify.py /path/to/reference-objects objects
```

Use the generated objects in RadioFoundry's `RT4D_M17_LEAN_EXTRA_OBJS` Make variable and enable `RT4D_M17_LEAN=y` alongside the other flags for the particular controller recipe. The release used the objects in filename order. The objects target Cortex-M4 Thumb with single-precision hardware floating-point and the hard-float ABI. The build keeps section-level garbage collection available and redirects Codec 2's sine and cosine calls to the separate RadioFoundry helper.

The verifier compares allocatable section names, lengths, alignment, flags and bytes, their relocations, and the external symbols. The release reference passed all 14 comparisons. Debug, compiler record, and container metadata may differ because the bundled build omits debug information. See `verification.txt` for the results. The object comparison verifies the Codec 2 inputs and leaves whole-controller image reproducibility to its corresponding board recipe.

## Source and notices

The lean Codec 2 implementation uses caller-owned scratch memory and lookup tables, and compiles only the Codec 2 3200 receive mode. `src/rx89_tables.c` contains the checked-in float and integer table initializers used by the build. `generated/codebookd.c` retains the lean codebook descriptors; its descriptor pointers are zero because the float codebook values live in `src/rx89_tables.c`. The archive includes the upstream codebook input vectors and generator for provenance. The checked-in generated C files and version header are direct inputs to `build.sh` and can be edited directly. The upstream codebook generator alone produces the full codebook without the lean descriptor split.

Codec 2 portions retain their GNU LGPL 2.1 license. See `LICENSES/LGPL-2.1.txt` and the source-file headers. KISS FFT portions retain Mark Borgerding's notice and terms in `LICENSES/KISS-FFT.txt`. RadioFoundry's `src/codec-math.c`, `build.sh` and `verify.py` are MIT-licensed. See `LICENSES/MIT.txt` and `AUTHORS`. Keep this bundle with the corresponding RadioFoundry controller source and full build recipe or applicable relinking materials when distributing the combined controller.
