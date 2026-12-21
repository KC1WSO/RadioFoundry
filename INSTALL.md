# RadioFoundry RT-4D v0.01 (alpha)

Community developer build by KC1WSO for the Radtel RT-4D. This is an experimental fork and an app-only update for an **existing compatible K1 installation**. It is unsuitable as a first install from stock. It does not install the resident updater. The version is a release label. Use the hash below to identify the controller.

| Component | Identity |
| --- | --- |
| Controller | RT4D-v0.01-alpha-8e66b8e2-app.bin |
| Application | 243,712 bytes, 0x08002800 through 0x0803DFFF |
| Application SHA-256 | 8e66b8e23d81c2b8dec4d87cfc4d8217f1322b218ce08effa4dc49a26c129325 |
| Tested resident updater SHA-256 | 1ad7faec20b2674f5aaa64e7269534e264716a74070c4874ee81e04670ab88d2 |

## What to expect

FM and clear DMR worked in both directions on the development radio using programmed channels 1 and 2. Those numbers describe the tester's channel plan. No codeplug is included. The field build has physical PTT and speaker playback enabled. Use a recoverable bench unit. Preserve your original firmware, calibration, settings and channel data. This build is unsuitable for emergency or operational use.

Manual VFO, Auto VFO, P25, both NXDN rates, M17, D-STAR and YSF remain experimental. Expect slow mode changes, missing audio and TX refusals. A TX indicator or a signal on an analog receiver cannot confirm digital interoperability.

## Controller installation

1. Confirm the radio and resident updater above. If still running stock, or if you cannot confirm an app-only update and recovery method, stop here. Do not feed this controller file to the DMR Upgrade Tool.
2. Use a charged battery and stable power. Keep PTT released and the K1 programming cable connected. Close other serial clients. Back up the existing application and verify that the file is 243,712 bytes. Keep backups private.
3. Use the existing RadioFoundry K1 application updater to write only the application range above. Preserve the factory loader, top 8 KiB updater, modem, external flash and codeplug. The bundled Python helper requires Python 3 and pyserial. Run `python3 -m pip install pyserial`, then `python3 update_rt4d.py` (Windows can use `py`). It prompts for the serial port and saves an application backup before writing. It only accepts the tested resident updater. Keep the connection stable through erase, programming, restart and readback.
4. Verify the full application SHA-256 after reboot. If verification fails, stop and preserve the backup and error message. Do not infer success from a progress bar. The included helper uses the K1 transport used on the bench with a new interactive wrapper. The wrapper has only been tested offline.

## HF6853 DMR chip

The development radio used a patched .24 modem with application JAMCRC 7BF87FB9. The separate v0.01 modem kit provides matched .24 and .32 source builds with a different set of modem features. Neither new pairing has passed a live voice check on this controller. No modem change is required to install the controller package. Read the kit notes before considering any separate modem update. Never install a .24 image on a .32 radio or vice versa.

## Feedback

[Open a bug report on the fork](https://github.com/KC1WSO/RadioFoundry/issues/new?template=bug_report.yml). Include v0.01 (alpha), controller hash prefix, modem version and checksum if known, peer radio, mode, channel or VFO, direction, steps, display text, LED and audio. One issue per failure. Please also report successful combinations. The compact crash recorder is enabled. Automatic extraction and upload are unverified. Do not publish keys, personal IDs, codeplugs, raw memory dumps or private audio.

## Source and licenses

Derived from RadioFoundry, copyright The RadioFoundry Authors. KC1WSO RT-4D port changes, 2026. See LICENSE, AUTHORS, CONTRIBUTORS, THIRD_PARTY and LICENSES. This application includes modified Codec 2 under LGPL 2.1. Its sources, notices and rebuild materials accompany the [v0.01 release](https://github.com/KC1WSO/RadioFoundry/releases/tag/rt4d-v0.01-alpha). You may modify the library and relink it, and reverse engineer for debugging those modifications.

## Acknowledgements

Thank you to the **RadioFoundry** developers for the firmware, tools and documentation that made this port possible, and to **Radtel** for responding to our questions and sharing the HF6853 documentation.

Thanks to the **open-source and GitHub community** for publishing protocol research, codecs, test vectors and tools, and to everyone willing to try an early build and report what actually happens on their radio. **DeepSeek** and **ChatGPT** assisted with development, debugging and analysis. I’m responsible for this release and its limitations.

73, KC1WSO
