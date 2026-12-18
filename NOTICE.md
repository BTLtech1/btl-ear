# Notices

BTL Ear is the [Oído](https://github.com/lokutor-ai/oido) speech recognizer by Lokutor (Hashing Works, S.L.L.),
with small changes (`ear/patch.py`, `ear/sdkconfig.ear`) that make it a push-to-talk board for the BTL Print Bridge.
The firmware is built from Oído's code at commit `c8d60325ba8bffd4bad65a9ac63c713ee64d1aae` plus those changes, so this
repository and that commit together are the full source of every build. The two model files come from Oído's
3 Nov 2026 release, commit `b5c8cd036d9c615dd3190add145482f0a28bebd4` (the build checks they are byte-identical to the
files at the code commit).

## Code: GPL-3.0

Oído's code and the changes here are under the GNU General Public License v3 ([LICENSE](LICENSE)).

## Speech model: CC-BY-SA-4.0 and CC-BY-4.0 (the 3 Nov 2026 release)

The firmware contains two of Lokutor's model files, unchanged except for a 16-byte header the firmware reads
(the file's length):

- `oido_v2a.tnm`, the speech model: **CC-BY-SA-4.0** (https://creativecommons.org/licenses/by-sa/4.0/).
  Oído model by Lokutor (lokutor.com), adapted from NVIDIA's `stt_en_conformer_ctc_small` (CC-BY-4.0) and fine-tuned on
  public speech data that includes share-alike sources.
- `oido_v2.tlm`, its language model (the "words" part): **CC-BY-4.0** (https://creativecommons.org/licenses/by/4.0/).
  By Lokutor (lokutor.com).

These are the licences the files were released under on 3 Nov 2026 ([licenses/oido/NOTICE-2026-11-03](licenses/oido/NOTICE-2026-11-03),
Oído's notice from that release). On 11 Nov 2026 Lokutor moved later releases of these files to CC BY-NC-SA 4.0 with its own
terms; its licence file ([licenses/oido/LICENSE-WEIGHTS](licenses/oido/LICENSE-WEIGHTS), section 3) says copies released
before that change keep the licence they were released under, because Creative Commons licences can't be revoked.

What that means here: commercial use, including inside a business, is allowed with credit. If you change the speech model
itself and share it, share it under CC-BY-SA-4.0 too. NVIDIA's attribution and the training-data credits are in
[licenses/oido/NOTICE](licenses/oido/NOTICE). (Not legal advice.)

The files in `licenses/oido/` are copied unchanged from Oído: `NOTICE-2026-11-03` from the model commit, the others from the code commit.
