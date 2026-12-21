#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Extract and verify the exact 8e66b8e2 controller application."""

from hashlib import sha256
from pathlib import Path


APP_SIZE = 243712
APP_SHA256 = "8e66b8e23d81c2b8dec4d87cfc4d8217f1322b218ce08effa4dc49a26c129325"
UPDATER_SHA256 = "e4e4bbfd75d640f02320e1a69888d1480e76e0276c8b4b3560237f6da79dad15"


def main():
    build = Path(__file__).resolve().parents[1] / "build/crash-only"
    linked = (build / "rfoundry_rt4d.bin").read_bytes()
    app, updater = linked[:APP_SIZE], linked[APP_SIZE:]
    app_hash, updater_hash = sha256(app).hexdigest(), sha256(updater).hexdigest()
    if app_hash != APP_SHA256 or updater_hash != UPDATER_SHA256:
        raise SystemExit(f"Build identity differs. Controller {app_hash}. Updater {updater_hash}.")
    result = build / "controller-at32-app.bin"
    result.write_bytes(app)
    print(f"{result.name}: {len(app)} bytes, SHA-256 {app_hash}")
    print(f"Linked updater suffix: SHA-256 {updater_hash}")


if __name__ == "__main__":
    main()
