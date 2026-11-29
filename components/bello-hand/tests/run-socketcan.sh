#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
# The test uses the deployed vcan interface names only inside this new namespace.
exec unshare --net sh -ec '
    for i in 0 1; do
        ip link add "vcan$i" type vxcan peer name "o6peer$i"
        ip link set "vcan$i" up
        ip link set "o6peer$i" up
    done
    if [ -n "${SUDO_UID:-}" ]; then
        exec setpriv --reuid "$SUDO_UID" --regid "$SUDO_GID" --init-groups env \
            PYTHONPATH="$PWD/src" BELLO_HAND_VXCAN=1 "$1" -m unittest discover -s tests -v
    fi
    PYTHONPATH="$PWD/src" BELLO_HAND_VXCAN=1 "$1" -m unittest discover -s tests -v
' sh "${1:-python3}"
