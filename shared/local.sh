# Settings of this computer and account, read from local.conf in the repository root
# (template: local.conf.example). Sourced by ./g1_slam and shared/env.sh.
#
# The environment wins over the file, so a single run can still be given its own domain;
# the batch runner relies on that. A leftover `export ROS_DOMAIN_ID=...` in a shell profile
# therefore hides the file, which is said once.
g1_local="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)/local.conf"
if [[ -f "$g1_local" ]]; then
    g1_value=$(sed -n 's/^[[:space:]]*ROS_DOMAIN[[:space:]]*=[[:space:]]*\([0-9][0-9]*\).*/\1/p' "$g1_local" | tail -n 1)
    if [[ -n "$g1_value" ]]; then
        if [[ -z "${ROS_DOMAIN_ID:-}" ]]; then
            export ROS_DOMAIN_ID="$g1_value"
        elif [[ "$ROS_DOMAIN_ID" != "$g1_value" && -z "${G1_LOCAL_SAID:-}" ]]; then
            echo "注意：环境变量 ROS_DOMAIN_ID=$ROS_DOMAIN_ID 与 local.conf 里的 ROS_DOMAIN=$g1_value 不同，这次用的是 $ROS_DOMAIN_ID" >&2
        fi
    fi
    g1_value=$(sed -n 's/^[[:space:]]*JOBS[[:space:]]*=[[:space:]]*\([0-9][0-9]*\).*/\1/p' "$g1_local" | tail -n 1)
    if [[ -n "$g1_value" && -z "${G1_JOBS:-}" ]]; then export G1_JOBS="$g1_value"; fi
    unset g1_value
    export G1_LOCAL_SAID=1
fi
unset g1_local
