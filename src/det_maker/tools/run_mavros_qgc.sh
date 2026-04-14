#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
WORKSPACE_DIR="$(cd "${PROJECT_DIR}/../.." && pwd)"

source /opt/ros/noetic/setup.bash
source "${WORKSPACE_DIR}/devel/setup.bash"
source "${PROJECT_DIR}/tools/ros_local_env.sh"

is_wsl() {
  grep -qiE "(microsoft|wsl)" /proc/sys/kernel/osrelease 2>/dev/null
}

is_ipv4() {
  local ip="${1:-}"
  [[ "${ip}" =~ ^([0-9]{1,3}\.){3}[0-9]{1,3}$ ]]
}

detect_windows_host_ip() {
  local ns_ip route_ip candidate=""
  ns_ip="$(awk '/^nameserver /{print $2; exit}' /etc/resolv.conf 2>/dev/null || true)"
  route_ip="$(ip route show default 2>/dev/null | awk '{print $3; exit}' || true)"

  # In WSL2, default route gateway is usually the Windows host adapter.
  for candidate in "${route_ip}" "${ns_ip}"; do
    if is_ipv4 "${candidate}" && ping -c 1 -W 1 "${candidate}" >/dev/null 2>&1; then
      printf "%s" "${candidate}"
      return 0
    fi
  done

  if is_ipv4 "${route_ip}"; then
    printf "%s" "${route_ip}"
    return 0
  fi
  if is_ipv4 "${ns_ip}"; then
    printf "%s" "${ns_ip}"
    return 0
  fi

  printf ""
}

collect_wsl_candidate_hosts() {
  local ns_ip route_ip ip
  ns_ip="$(awk '/^nameserver /{print $2; exit}' /etc/resolv.conf 2>/dev/null || true)"
  route_ip="$(ip route show default 2>/dev/null | awk '{print $3; exit}' || true)"

  if is_ipv4 "${route_ip}"; then
    echo "${route_ip}"
  fi
  if is_ipv4 "${ns_ip}"; then
    echo "${ns_ip}"
  fi

  if command -v powershell.exe >/dev/null 2>&1; then
    while IFS= read -r ip; do
      ip="${ip//$'\r'/}"
      if is_ipv4 "${ip}" && [[ "${ip}" != 127.* ]] && [[ "${ip}" != 169.254.* ]]; then
        echo "${ip}"
      fi
    done < <(powershell.exe -NoProfile -Command "Get-NetIPAddress -AddressFamily IPv4 | Select-Object -ExpandProperty IPAddress" 2>/dev/null || true)
  fi
}

FCU_URL="${FCU_URL:-udp://:14540@127.0.0.1:14557}"

if [[ -z "${GCS_URL:-}" ]]; then
  QGC_PORT="${QGC_PORT:-6666}"
  if is_wsl; then
    QGC_HOST="${QGC_HOST:-$(detect_windows_host_ip)}"
    # Simple and robust default: direct one-to-one forwarding.
    if [[ -z "${QGC_TARGETS:-}" && -n "${QGC_HOST}" ]]; then
      GCS_URL="udp://0.0.0.0:14555@${QGC_HOST}:${QGC_PORT}"
      QGC_TARGETS="${QGC_HOST}:${QGC_PORT}"
    elif [[ -n "${QGC_TARGETS:-}" && "${QGC_TARGETS}" != *,* ]]; then
      target="${QGC_TARGETS}"
      if [[ "${target}" == *:* ]]; then
        target_host="${target%:*}"
        target_port="${target##*:}"
        GCS_URL="udp://0.0.0.0:14555@${target_host}:${target_port}"
      else
        GCS_URL="udp://0.0.0.0:14555@255.255.255.255:${QGC_PORT}"
      fi
    elif [[ -n "${QGC_TARGETS:-}" ]]; then
      QGC_FANOUT_LISTEN_PORT="${QGC_FANOUT_LISTEN_PORT:-14666}"
      python3 "${PROJECT_DIR}/tools/udp_fanout.py" \
        --listen-host 127.0.0.1 \
        --listen-port "${QGC_FANOUT_LISTEN_PORT}" \
        --targets "${QGC_TARGETS}" &
      FANOUT_PID=$!
      trap 'kill ${FANOUT_PID} 2>/dev/null || true' EXIT
      GCS_URL="udp://0.0.0.0:14555@127.0.0.1:${QGC_FANOUT_LISTEN_PORT}"
    else
      GCS_URL="udp://0.0.0.0:14555@255.255.255.255:${QGC_PORT}"
    fi
  else
    GCS_URL="udp://0.0.0.0:14555@127.0.0.1:${QGC_PORT}"
  fi
fi

echo "[mavros] FCU_URL=${FCU_URL}"
if [[ -n "${QGC_HOST:-}" ]]; then
  echo "[mavros] QGC_HOST=${QGC_HOST} QGC_PORT=${QGC_PORT:-}"
fi
if [[ -n "${QGC_TARGETS:-}" ]]; then
  echo "[mavros] QGC_TARGETS=${QGC_TARGETS}"
fi
echo "[mavros] GCS_URL=${GCS_URL}"

exec roslaunch det_maker px4.launch fcu_url:="${FCU_URL}" gcs_url:="${GCS_URL}"
