#!/usr/bin/env bash
# Installs Ubuntu packages for a CI job without hanging on a stalled mirror.
#
#   .github/scripts/apt-install.sh [--no-update] package...
#
# A plain `apt-get update` waits as long as a mirror keeps the connection
# open, and when azure.archive.ubuntu.com stopped answering part way through
# a transfer, jobs sat in "Install Linux dependencies" for hours, until the
# job's own timeout. Here each fetch gives up after 30 seconds without data
# and is tried again (apt falls back to archive.ubuntu.com), each apt-get is
# stopped if it runs past its limit, and the whole update and install are
# tried three times, a little apart, before the step fails.
#
# --no-update skips `apt-get update`, for a step whose job has already run
# this script once.
set -euo pipefail

update=1
if [[ "${1:-}" == "--no-update" ]]; then
    update=0
    shift
fi
if [[ $# -eq 0 ]]; then
    echo "usage: $0 [--no-update] package..." >&2
    exit 2
fi

tries=3
delay="${APT_RETRY_DELAY:-30}"  # seconds before the second try; twice that before the third

apt_options=(
    -o Acquire::Retries=3
    -o Acquire::http::Timeout=30
    -o Acquire::https::Timeout=30
    -o Dpkg::Use-Pty=0
)

attempt() {
    if [[ "${update}" -eq 1 ]]; then
        sudo timeout 300 apt-get "${apt_options[@]}" update || return 1
    fi
    sudo DEBIAN_FRONTEND=noninteractive timeout 900 \
        apt-get "${apt_options[@]}" install -y --no-install-recommends "$@"
}

for ((try = 1; ; try++)); do
    if attempt "$@"; then
        exit 0
    fi
    if ((try >= tries)); then
        echo "::error::apt-get failed ${tries} times; giving up"
        exit 1
    fi
    wait_for=$((delay * try))
    echo "::warning::apt-get failed (try ${try} of ${tries}); trying again in ${wait_for} s"
    sleep "${wait_for}"
    # An install stopped part way leaves dpkg to finish what it began.
    sudo dpkg --configure -a || true
done
