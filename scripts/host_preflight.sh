#!/usr/bin/env bash
# READ-ONLY host check. Changes nothing, installs nothing, deletes nothing.
# Run this BEFORE `docker compose build`. Exit code 1 only if a hard blocker is found.
set -u
need_gb="${NEED_FREE_GB:-12}"    # estimated free space needed on the filesystem that holds Docker data
blockers=0
ok()   { printf '  [ OK ] %s\n' "$*"; }
warn() { printf '  [WARN] %s\n' "$*"; }
fail() { printf '  [FAIL] %s\n' "$*"; blockers=$((blockers + 1)); }

echo "== System"
. /etc/os-release 2>/dev/null && ok "OS: ${PRETTY_NAME:-unknown}"
[ "$(uname -m)" = "x86_64" ] && ok "Architecture x86_64" || warn "Architecture $(uname -m): images are only verified for amd64/arm64 availability"
[ "$(id -u)" -ne 0 ] && ok "Running as normal user ($(id -un), uid $(id -u))" || fail "Do not run as root"
mem_kb=$(awk '/MemTotal/ {print $2}' /proc/meminfo 2>/dev/null || echo 0)
[ "$mem_kb" -ge 6000000 ] && ok "RAM $((mem_kb / 1024)) MiB" || warn "RAM only $((mem_kb / 1024)) MiB (Gazebo + RViz2 want >= 6 GiB)"

echo "== Docker"
if ! command -v docker >/dev/null 2>&1; then
  fail "docker not found in PATH"
else
  ok "$(docker --version 2>/dev/null)"
  if docker compose version >/dev/null 2>&1; then ok "$(docker compose version 2>/dev/null)"; else fail "'docker compose' plugin (Compose v2) missing"; fi
  if command -v snap >/dev/null 2>&1 && snap list docker >/dev/null 2>&1; then
    warn "Docker is installed as a SNAP: data lives under /var/snap/docker and X11/bind-mount behaviour differs. See README Troubleshooting."
  fi
  if docker info >/dev/null 2>&1; then
    root_dir=$(docker info --format '{{.DockerRootDir}}' 2>/dev/null)
    ok "Docker daemon reachable, Docker Root Dir = ${root_dir}"
    free_kb=$(df -Pk "${root_dir}" 2>/dev/null | awk 'NR==2 {print $4}')
    fs_mount=$(df -Pk "${root_dir}" 2>/dev/null | awk 'NR==2 {print $6}')
    if [ -n "${free_kb:-}" ]; then
      free_gb=$(awk -v k="$free_kb" 'BEGIN {printf "%.1f", k/1024/1024}')
      if awk -v f="$free_gb" -v n="$need_gb" 'BEGIN {exit !(f >= n)}'; then
        ok "Free space where Docker stores data (${fs_mount}): ${free_gb} GiB (need ~${need_gb} GiB)"
      else
        fail "Only ${free_gb} GiB free on ${fs_mount}, where Docker stores data. This project needs ~${need_gb} GiB. See docs/DOCKER_DATA_ROOT.md (it explains the safe way to move Docker's data-root; this script will NOT do it)."
      fi
    fi
    rt=$(docker info --format '{{json .Runtimes}}' 2>/dev/null)
    case "$rt" in *nvidia*) ok "Docker has the NVIDIA runtime";; *) ok "No NVIDIA runtime registered (fine unless you want NVIDIA rendering)";; esac
  else
    fail "Cannot talk to the Docker daemon (not running, or your user is not in the 'docker' group)"
  fi
fi

echo "== Display / GPU"
echo "  session type: ${XDG_SESSION_TYPE:-unknown}   DISPLAY=${DISPLAY:-<unset>}"
[ -n "${DISPLAY:-}" ] && ok "DISPLAY is set" || fail "DISPLAY is not set: GUI tools (Gazebo, RViz2) need a graphical session"
[ -d /tmp/.X11-unix ] && ok "/tmp/.X11-unix exists" || warn "/tmp/.X11-unix missing"
command -v xauth >/dev/null 2>&1 && ok "xauth available" || warn "xauth missing: scripts/host_setup.sh cannot create the X cookie (see README for the xhost fallback)"
if [ -d /dev/dri ]; then ok "/dev/dri present ($(ls /dev/dri | tr '\n' ' '))"; else warn "/dev/dri missing: only software rendering available"; fi
command -v nvidia-smi >/dev/null 2>&1 && ok "nvidia-smi present" || ok "no NVIDIA driver tools found"
command -v lspci >/dev/null 2>&1 && lspci 2>/dev/null | grep -Ei 'vga|3d|display' | sed 's/^/  GPU: /'

echo "== Filesystem for the project"
here_free_kb=$(df -Pk . 2>/dev/null | awk 'NR==2 {print $4}')
ok "Free space at $(pwd): $(awk -v k="${here_free_kb:-0}" 'BEGIN {printf "%.1f", k/1024/1024}') GiB (colcon build output is < 0.5 GiB)"

echo
if [ "$blockers" -gt 0 ]; then
  echo "RESULT: ${blockers} blocker(s). Fix them before building the image."
  exit 1
fi
echo "RESULT: no blockers found."
