#!/usr/bin/env bash
# SPDX-License-Identifier: AGPL-3.0-or-later
set -euo pipefail
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
for suite in bb gfsk rx spp; do
    "${CC:-cc}" -std=c11 -O2 -Wall -Wextra -Werror -Icomponents/bt_br/include \
        components/bt_br/src/{bt_bb,bt_gfsk,bt_rx,bt_host}.c \
        "components/bt_br/test/host_${suite}_test.c" -lm -o "$tmp/$suite"
    "$tmp/$suite"
done
# The C3 uses the full DH1 payload and negotiates a larger RFCOMM MTU.
"${CC:-cc}" -std=c11 -O2 -Wall -Wextra -Werror -DCONFIG_IDF_TARGET_ESP32C3=1 \
    -Icomponents/bt_br/include components/bt_br/src/bt_host.c \
    components/bt_br/test/host_spp_test.c -o "$tmp/spp-c3"
"$tmp/spp-c3"
