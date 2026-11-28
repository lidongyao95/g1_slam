#!/usr/bin/env bash
# System packages for machines where you cannot use sudo.
#
# Packages are downloaded and unpacked under .deps/overlay instead of being installed.
# ./g1_slam then runs everything inside a private mount namespace in which that folder
# is laid over /usr and /opt/ros, so programs find the files in their usual places.
#
#   shared/overlay.sh add PACKAGE...    download packages (no dependencies) and unpack them
#   shared/overlay.sh run COMMAND...    run a command with the overlay in place
set -euo pipefail
repo="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
overlay="$repo/.deps/overlay"

case "${1:-}" in
    add)
        shift
        (($#)) || { echo '用法：shared/overlay.sh add 软件包...' >&2; exit 2; }
        mkdir -p "$overlay"
        downloads=$(mktemp -d)
        trap 'rm -rf -- "$downloads"' EXIT
        (cd "$downloads" && apt-get -o APT::Sandbox::User=root download "$@")
        for package in "$downloads"/*.deb; do
            dpkg-deb -x "$package" "$overlay"
            echo "已解包 $(basename "$package")"
        done ;;
    run)
        shift
        (($#)) || { echo '用法：shared/overlay.sh run 命令...' >&2; exit 2; }
        export G1_OVERLAY=1
        exec unshare --user --map-root-user --mount -- bash -c '
overlay=$1; shift
for layer in usr opt/ros/humble; do
    if [[ -d "$overlay/$layer" && -d "/$layer" ]]; then
        mount -t overlay overlay -o "lowerdir=$overlay/$layer:/$layer" "/$layer"
    fi
done
export LIBRARY_PATH=/usr/lib/x86_64-linux-gnu
exec "$@"
' _ "$overlay" "$@" ;;
    *)
        sed -n '2,9p' "$0" | sed 's/^# \{0,1\}//'
        exit 2 ;;
esac
