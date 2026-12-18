# BTL Ear

Say a label and it prints. The ear is an ESP32-S3 board with a microphone: hold its key, say the label, let go.
It works out the words by itself (no internet, no phone) and sends them to a
[BTL Print Bridge](https://github.com/BTLtech1/esp32-label-printer-bridge), which prints them as big as they fit
on the label size set on its voice page.

**Install from your browser: [btltech1.github.io/btl-ear](https://btltech1.github.io/btl-ear/)** (Chrome or Edge).

Business use is fine, with credit: the speech model files come from Oído's 3 Nov 2026 release (CC-BY-SA-4.0 and
CC-BY-4.0). See [Licence](#licence).

**Test edition: [BabyTalk](https://btltech1.github.io/btl-ear/babytalk/)** ([bt/](bt/)). Same wiring and
features, but a different speech engine: [BabyTalk](https://github.com/tlack/babytalk) (MIT) with NVIDIA's
Citrinet-256 model (CC-BY-4.0), which allow commercial use with credit. Switching editions takes a USB install.

## What you need

| Part | Notes |
| --- | --- |
| ESP32-S3 board, N16R8 | 16 MB flash, 8 MB PSRAM. Smaller boards don't fit the speech model. |
| INMP441 microphone | VDD to 3V3, GND and L/R to GND, SCK to GPIO 9, WS to GPIO 10, SD to GPIO 11 |
| Record key | Any button or keyboard switch between GPIO 12 and GND. The board's BOOT button works too. |
| A BTL Print Bridge | Version 1.25.0 or newer, with a label printer. |

The ear only listens while the key is held. Coming later: an optional wiring where the key also switches the
microphone's power, so it physically can't hear while the key is up (`EAR_KEY_POWERS_MIC 1` in
[ear/patch.py](ear/patch.py): 3V3 to the key, the key's other side to the mic's VDD and to GPIO 12).

Use a good USB charger: a weak laptop port can brown the board out when its radio starts.

## Setting it up

1. Install it from the [install page](https://btltech1.github.io/btl-ear/) by USB.
2. On your bridge's page open **Voice page** and tap **Pair**, then switch the ear on within 5 minutes.
3. Hold the record key (or BOOT), say the label, let go.

## How it works

- Push-to-talk only: what the microphone hears is only used while the key is held.
- Speech recognition runs on the ear itself, with [Oído](https://github.com/lokutor-ai/oido)'s small English model.
  Text arrives about 0.2 s after you let go.
- The ear finds the bridge over the air (ESP-NOW, board to board: no router or password), so it also works away from
  home through the bridge's own hotspot. It can also send over a wire: ear GPIO 17 to bridge GPIO 18, GND to GND.
- After 5 minutes without a press it dozes (radio off) to save battery. The next press wakes it and starts listening.
- What it sends, as text lines: `BTLL` (listening), `BTLV <words>` (what it heard), `BTLE <status>`.
- Its USB console shows what it heard and how loud it was, which helps if words come out wrong.
- Updates over the air: the bridge's voice page shows the ear's version and, when a newer one is out, an
  **Update the ear** button. Your browser downloads the new program from this site, the bridge passes it to the
  ear (about a minute), and the ear checks it and restarts on it. The ear keeps two program slots, so if a new
  version doesn't start properly it goes back to the old one. Needs bridge 1.26.0 or newer.

## Building it yourself

GitHub Actions builds every push ([the workflow](.github/workflows/build.yml)): it fetches Oído at a fixed commit,
applies [ear/patch.py](ear/patch.py) and [ear/sdkconfig.ear](ear/sdkconfig.ear), builds with ESP-IDF 5.5.1 and
publishes the install page.

## Licence

- Code: GPL-3.0 ([LICENSE](LICENSE)), like Oído.
- Speech model: the copies of `oido_v2a.tnm` (CC-BY-SA-4.0) and `oido_v2.tlm` (CC-BY-4.0) that Lokutor released on
  3 Nov 2026, before it moved newer releases to a non-commercial licence. Lokutor's licence file says copies released
  before that change keep their licence. Both licences allow commercial use with credit; CC-BY-SA asks that changed
  versions of the model are shared under the same licence. Details and attributions: [NOTICE.md](NOTICE.md).
