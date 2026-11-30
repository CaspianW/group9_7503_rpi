#!/usr/bin/env bash
set -eo pipefail
repo=$(cd -- "$(dirname -- "$0")" && pwd)
# Same prior-map stack as prepare/begin, with no second terminal required.
# A fresh real START QR is still required before autonomous movement.
exec bash "$repo/prepare_online.sh" wait_for_start_command:=false "$@"
