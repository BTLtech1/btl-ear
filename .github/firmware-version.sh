#!/bin/bash
# Prints the ear firmware's version: the date and id of the last commit that changed the firmware itself.
# That means the code (ear/, bt/) or, in build.yml, a pinned Oído/BabyTalk commit, the ESP-IDF version or an
# idf.py build line. Web page and README edits keep the version, so ears are only offered real updates.
# Needs the whole history (checkout with fetch-depth: 0).
set -euo pipefail
export TZ=UTC
if [ "$(git rev-parse --is-shallow-repository)" = true ]; then echo "needs the full git history" >&2; exit 1; fi
code=$(git log -1 --format=%H -- ear bt)
pins=$(git log -1 --format=%H -E -G '(OIDO|OIDO_MODEL|BABYTALK)_SHA: [0-9a-f]{40}|espressif/idf:|idf\.py' -- .github/workflows/build.yml)
[ -n "$code" ] && [ -n "$pins" ] || { echo "no firmware commit found" >&2; exit 1; }
last=$code
if git merge-base --is-ancestor "$code" "$pins"; then last=$pins; fi
echo "$(git show -s --date=format-local:%Y.%m.%d --format=%cd "$last")-${last::7}"
