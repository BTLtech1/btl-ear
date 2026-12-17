# Notices

BTL Ear is the [Oído](https://github.com/lokutor-ai/oido) speech recognizer by Lokutor (Hashing Works, S.L.L.),
with small changes (`ear/patch.py`, `ear/sdkconfig.ear`) that make it a push-to-talk board for the BTL Print Bridge.
The firmware is built from Oído at commit `c8d60325ba8bffd4bad65a9ac63c713ee64d1aae` plus those changes, so this
repository and that commit together are the full source of every build.

## Code: GPL-3.0

Oído's code and the changes here are under the GNU General Public License v3 ([LICENSE](LICENSE)).

## Speech model: CC BY-NC-SA 4.0 with Lokutor's terms

The firmware contains two of Lokutor's model files, unchanged except for a 16-byte header the firmware reads
(the file's length): `oido_v2a.tnm` (the speech model) and `oido_v2.tlm` (its language model, the "words" part).

**Oído model by Lokutor (lokutor.com), CC BY-NC-SA 4.0.** The model is adapted from NVIDIA's
`stt_en_conformer_ctc_small` (CC-BY-4.0); NVIDIA's attribution and the training-data credits are in
[licenses/oido/NOTICE](licenses/oido/NOTICE).

- Licence: [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/legalcode), plus
  [Lokutor's terms of use](licenses/oido/TERMS.md). Which file has which licence: [licenses/oido/LICENSE-WEIGHTS](licenses/oido/LICENSE-WEIGHTS).
- **Non-commercial only.** Lokutor's terms count products, paid services and internal business use as commercial.
  For those, ask Lokutor for a licence: contact@lokutor.com (they mention no-cost licences for small makers).
- Personal, hobby, research and education use is welcome.

The files in `licenses/oido/` are copied unchanged from Oído at the commit above.
