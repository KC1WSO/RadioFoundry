# RadioFoundry RT-4D v0.01 (alpha)

This is the standalone build source for the experimental KC1WSO RT-4D application. It contains the RT-4D build dependencies only. See [installation and limitations](INSTALL.md), [HF6853 modem patch kit](HF6853/README.md) and [release assets](https://github.com/KC1WSO/RadioFoundry/releases/tag/rt4d-v0.01-alpha).

## Rebuild or relink

Use a clean extraction in a directory without spaces, a POSIX shell, GNU Make, Python 3 and the complete Arm GNU Toolchain 16.2.Rel1 with newlib. Put its bin directory first on PATH. From this directory run

```sh
sh build.sh
```

The script compiles Codec 2, links the controller, then validates an unchanged build and extracts the 243,712-byte AT32 controller application. The resulting SHA-256 is `8e66b8e23d81c2b8dec4d87cfc4d8217f1322b218ce08effa4dc49a26c129325`. The complete link also contains the updater suffix. Do not use the complete link as an application-only update.

For a modified Codec 2 library, edit the [included sources](codec2/README.md) and run the same script. A modified binary is expected to have a different hash. The controller application is the first 243,712 bytes of build/crash-only/rfoundry_rt4d.bin. Only use a custom build after checking the linked memory layout, including updater compatibility.

## Notices

Copyright 2026 The RadioFoundry Authors. RT-4D changes by KC1WSO, 2026. RadioFoundry is MIT licensed. See LICENSE, AUTHORS, CONTRIBUTORS, component notices and LICENSES. Codec 2 includes a modified 3200 receive implementation with shared scratch space and reduced tables under LGPL 2.1. The source and rebuild scripts are provided to allow modification and relinking. KISS FFT and other components retain their respective notices. The modem patch kit contains no OEM firmware.

## Acknowledgements

Thank you to the **RadioFoundry** developers for the firmware, tools and documentation that made this port possible, and to **Radtel** for responding to our questions and sharing the HF6853 documentation.

Thanks to the **open-source and GitHub community** for publishing protocol research, codecs, test vectors and tools, and to everyone willing to try an early build and report what actually happens on their radio. **DeepSeek** and **ChatGPT** assisted with development, debugging and analysis. I’m responsible for this release and its limitations.

73, KC1WSO
