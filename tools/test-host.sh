#!/usr/bin/env bash
# SPDX-License-Identifier: AGPL-3.0-or-later
set -euo pipefail
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
for suite in bb gfsk rx spp; do
    "${CC:-cc}" -std=c11 -O2 -Wall -Wextra -Werror -Icomponents/classic_spp/bt_br/include \
        components/classic_spp/bt_br/src/{bt_bb,bt_gfsk,bt_rx,bt_host}.c \
        "components/classic_spp/bt_br/test/host_${suite}_test.c" -lm -o "$tmp/$suite"
    "$tmp/$suite"
done
# The C3 uses the full DH1 payload and negotiates a larger RFCOMM MTU.
"${CC:-cc}" -std=c11 -O2 -Wall -Wextra -Werror -DCONFIG_IDF_TARGET_ESP32C3=1 \
    -Icomponents/classic_spp/bt_br/include components/classic_spp/bt_br/src/bt_host.c \
    components/classic_spp/bt_br/test/host_spp_test.c -o "$tmp/spp-c3"
"$tmp/spp-c3"
"${CC:-cc}" -std=c11 -O1 -g -fsanitize=address,undefined -fno-sanitize-recover -Wall -Wextra -Werror \
    -Icomponents/classic_spp/bt_br/include -Icomponents/classic_spp/src \
    components/classic_spp/bt_br/src/bt_host.c components/classic_spp/src/spp_lmp.c \
    components/classic_spp/bt_br/test/host_link_test.c -o "$tmp/link"
"$tmp/link"
"${CC:-cc}" -std=c11 -O2 -g -fsanitize=undefined -fno-sanitize-recover -Wall -Wextra -Werror \
    -Icomponents/classic_spp/bt_br/include -Icomponents/classic_spp/src \
    components/classic_spp/bt_br/src/{bt_bb,bt_gfsk,bt_rx}.c components/classic_spp/src/spp_packet.c \
    components/classic_spp/bt_br/test/host_packet_test.c -lm -o "$tmp/packet"
"$tmp/packet"
# The faster receive path of the ESP32-C3.
"${CC:-cc}" -std=c11 -O2 -Wall -Wextra -Werror -DBT_SOFT_FAST -Icomponents/classic_spp/bt_br/include \
    components/classic_spp/bt_br/src/{bt_bb,bt_gfsk,bt_rx}.c \
    components/classic_spp/bt_br/test/host_rx_test.c -lm -o "$tmp/rx-c3"
"$tmp/rx-c3"
"${CC:-cc}" -std=c11 -O2 -Wall -Wextra -Werror -DBT_SOFT_FAST \
    -Icomponents/classic_spp/bt_br/include -Icomponents/classic_spp/src \
    components/classic_spp/bt_br/src/{bt_bb,bt_gfsk,bt_rx}.c components/classic_spp/src/spp_packet.c \
    components/classic_spp/bt_br/test/host_packet_test.c -lm -o "$tmp/packet-c3"
"$tmp/packet-c3"
