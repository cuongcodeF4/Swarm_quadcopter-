#!/bin/sh
# Run every test, one process per simulator test so that they run side by side.
cd "$(dirname "$0")/.." || exit 1
PYTEST="${PYTEST:-.venv/bin/pytest}"
SITL=$($PYTEST --collect-only -q tests/sitl) || { echo "$SITL"; exit 1; }
{ echo tests/unit; echo "$SITL" | grep '::'; } |
    xargs -P 6 -I{} sh -c 'out=$('"$PYTEST"' -q -rs "$1" 2>&1); code=$?; printf "%s\n%s\n" "== $1" "$out"; exit $code' _ {}
