#!/usr/bin/env bash
# Usage: measure_cpu.sh <pid> <seconds>
#        measure_cpu.sh -n <pattern> <seconds>
# Samples /proc/<pid>/stat (utime+stime, all threads) once a second and
# prints per-second CPU as % of one core, then mean/max.
set -euo pipefail

if [[ ${1:-} == -n ]]; then
  [[ $# -eq 3 ]] || { echo "usage: $0 (<pid> | -n <pattern>) <seconds>" >&2; exit 2; }
  mapfile -t pids < <(pgrep -f -- "$2" | grep -vx "$$" || true)
  [[ ${#pids[@]} -eq 1 ]] || { echo "error: pattern '$2' matched ${#pids[@]} processes" >&2; exit 1; }
  pid=${pids[0]}
  secs=$3
else
  [[ $# -eq 2 ]] || { echo "usage: $0 (<pid> | -n <pattern>) <seconds>" >&2; exit 2; }
  pid=$1
  secs=$2
fi

hz=$(getconf CLK_TCK)

# utime+stime in ticks; strip "pid (comm) " first since comm may contain spaces.
ticks() {
  local s
  s=$(<"/proc/$pid/stat") || return 1
  s=${s##*) }
  read -r -a f <<<"$s"
  echo $((f[11] + f[12]))
}

prev=$(ticks)
sum=0
max=0
for ((i = 1; i <= secs; i++)); do
  sleep 1
  cur=$(ticks) || { echo "error: process $pid exited" >&2; exit 1; }
  pct=$(awk -v d=$((cur - prev)) -v hz="$hz" 'BEGIN { printf "%.1f", 100 * d / hz }')
  echo "t=${i}s cpu=${pct}%"
  sum=$(awk -v a="$sum" -v b="$pct" 'BEGIN { print a + b }')
  max=$(awk -v a="$max" -v b="$pct" 'BEGIN { print (b > a) ? b : a }')
  prev=$cur
done
awk -v s="$sum" -v n="$secs" -v m="$max" 'BEGIN { printf "mean=%.1f%% max=%.1f%% (of one core, %d s)\n", s / n, m, n }'
