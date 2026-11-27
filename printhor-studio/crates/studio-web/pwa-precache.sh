#!/bin/sh
# Trunk post_build hook: fills the precache list and the build version of the service worker.
#
# sw.js holds two placeholders, __PRECACHE__ (a JSON array of URLs) and __VERSION__ (a hash of the
# built files). A new build gives a different sw.js, so the browser installs the new worker and the
# app offers to update.
set -eu

dir="${TRUNK_STAGING_DIR:?run by trunk (TRUNK_STAGING_DIR is not set)}"
cd "$dir"

files=$(find . -type f ! -name 'sw.js' ! -name '*.map' ! -name '.*' | sed 's|^\./||' | LC_ALL=C sort)
# POSIX cksum over the contents: a portable version stamp
version=$( (for f in $files; do printf '%s\n' "$f"; cat "$f"; done) | cksum | cut -d' ' -f1)
list=$(printf '%s\n' $files | awk 'BEGIN { printf "[\"./\"" } { printf ",\"./%s\"", $0 } END { printf "]" }')

sed -e "s|__VERSION__|${version}|" -e "s|__PRECACHE__|${list}|" sw.js > sw.js.tmp
mv sw.js.tmp sw.js
echo "pwa-precache: version ${version}, $(printf '%s\n' $files | wc -l | tr -d ' ') files"
