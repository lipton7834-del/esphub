# EspHub

Firmware for Waveshare ESP32-S3-Touch-AMOLED-1.75 round screens.

Every push to `main` that touches `firmware/` is compiled by GitHub Actions and published
as a release. The boards check `releases/latest/download/version.txt` every 10 minutes and
update themselves (downloaded to microSD first when a card is present).

To ship a change: edit the code and bump `FW_VERSION` in `firmware/esp_hub/esp_hub.ino`.

Board web page: `http://<board-ip>/` — live screen, apps, messages, microSD, updates.
