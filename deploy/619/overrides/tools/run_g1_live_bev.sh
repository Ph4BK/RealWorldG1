#!/usr/bin/env bash
# Single SSH connection owns both the G1 desktop and its loopback-only browser tunnel.
set -eo pipefail
G1_DESKTOP_ARGS=()
while (($#)); do
  case "$1" in
    --site|--map-dir|--config|--obstacle-mode)
      if (($# < 2)) || [[ "$2" == --* ]]; then
        echo "Missing value for $1" >&2; exit 2
      fi
      if [[ "$1" == --site && "$2" != 803 && "$2" != 619 ]]; then
        echo '--site must be 803 or 619' >&2; exit 2
      fi
      if [[ "$1" == --obstacle-mode && "$2" != dynamic && "$2" != static_test ]]; then
        echo '--obstacle-mode must be dynamic or static_test' >&2; exit 2
      fi
      G1_DESKTOP_ARGS+=("$1" "$2"); shift 2 ;;
    --record-stg-errors|--record-experiment) G1_DESKTOP_ARGS+=("$1"); shift ;;
    -h|--help)
      echo 'Usage: run_g1_live_bev.sh [--site 803|619] [--map-dir PATH] [--config PATH] [--obstacle-mode dynamic|static_test] [--record-stg-errors] [--record-experiment]'
      exit 0 ;;
    *) echo "Unknown option: $1 (use --help)" >&2; exit 2 ;;
  esac
done
G1_TARGET=${G1_TARGET:-unitree@192.168.123.164}
# Use Windows SSH when available so the browser tunnel terminates in Windows,
# independent of WSL's NAT/mirrored mode and localhost forwarding.
if command -v ssh.exe >/dev/null 2>&1; then
  G1_SSH=ssh.exe
else
  G1_SSH=ssh
fi
printf '%s\n' 'After READY, open: http://127.0.0.1:6081/vnc.html?autoconnect=1&resize=scale'
printf '%s\n' 'Keep this terminal open. Closing RViz or pressing Ctrl+C stops this desktop session.'
printf '%s\n' "SSH client: $G1_SSH (the browser must run on this computer)"
# Quote each argument for the remote bash, including paths containing spaces.
printf -v G1_DESKTOP_COMMAND '%q ' bash /workspace/RealWorldG1/posnav/deploy/start_desktop.sh "${G1_DESKTOP_ARGS[@]}"
G1_REMOTE_COMMAND='set -e; if docker info >/dev/null 2>&1; then G1_DOCKER=(docker); else sudo -v; G1_DOCKER=(sudo docker); fi; "${G1_DOCKER[@]}" start g1-posnav-humble >/dev/null; exec "${G1_DOCKER[@]}" exec -it g1-posnav-humble '
G1_REMOTE_COMMAND+="$G1_DESKTOP_COMMAND"
printf -v G1_REMOTE_SHELL 'bash -c %q' "$G1_REMOTE_COMMAND"
exec "$G1_SSH" -t -o ExitOnForwardFailure=yes -o ServerAliveInterval=15 -o ServerAliveCountMax=3 \
  -L 127.0.0.1:6081:127.0.0.1:6081 "$G1_TARGET" \
  "$G1_REMOTE_SHELL"
