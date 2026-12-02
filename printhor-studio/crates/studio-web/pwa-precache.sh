#!/bin/sh
# Trunk post_build hook: fills the precache list and the build version of the service worker.
#
# sw.js holds two placeholders, __PRECACHE__ (a JSON array of URLs) and __VERSION__ (a hash of the
# built files). A new build gives a different sw.js, so the browser installs the new worker and the
# app offers to update.
set -eu

dir="${TRUNK_STAGING_DIR:?run by trunk (TRUNK_STAGING_DIR is not set)}"
cd "$dir"

# The beta (STUDIO_CHANNEL=beta, also read by the app at build time) installs as an app of its own:
# another name in the manifest and the title. Before the version stamp, which covers them
case "${STUDIO_CHANNEL:-}" in
  "") ;;
  beta)
    sed -e 's|"name": "Printhor Studio"|"name": "Printhor Studio (beta)"|' \
        -e 's|"short_name": "Printhor"|"short_name": "Printhor β"|' manifest.webmanifest > manifest.webmanifest.tmp
    mv manifest.webmanifest.tmp manifest.webmanifest
    sed -e 's|<title>Printhor Studio</title>|<title>Printhor Studio (beta)</title>|' index.html > index.html.tmp
    mv index.html.tmp index.html
    grep -q '"name": "Printhor Studio (beta)"' manifest.webmanifest || { echo "pwa-precache: the manifest name was not changed" >&2; exit 1; }
    ;;
  *)
    echo "pwa-precache: unknown STUDIO_CHANNEL '${STUDIO_CHANNEL}' (only beta)" >&2
    exit 1
    ;;
esac

files=$(find . -type f ! -name 'sw.js' ! -name '*.map' ! -name '.*' | sed 's|^\./||' | LC_ALL=C sort)
# POSIX cksum over the contents: a portable version stamp
version=$( (for f in $files; do printf '%s\n' "$f"; cat "$f"; done) | cksum | cut -d' ' -f1)
list=$(printf '%s\n' $files | awk 'BEGIN { printf "[\"./\"" } { printf ",\"./%s\"", $0 } END { printf "]" }')

sed -e "s|__VERSION__|${version}|" -e "s|__PRECACHE__|${list}|" sw.js > sw.js.tmp
mv sw.js.tmp sw.js
echo "pwa-precache: version ${version}, $(printf '%s\n' $files | wc -l | tr -d ' ') files"
