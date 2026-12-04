#!/usr/bin/env bash
# perception_cpu.sh —— 统计感知链路各算法节点的 CPU 占用
# 用法:
#   bash perception_cpu.sh        # 只看自启动以来的平均占用
#   bash perception_cpu.sh 10     # 额外统计最近 10 秒内每个节点的 CPU 峰值与峰值时刻
set -u

# 与 README 中 cpu 分析命令保持同一匹配规则
PATTERN='install/(lslidar|lidar|pointcloud|range_image|elevation|perception)'

# 可选参数：采样窗口（秒）。不传或传 0 则不统计峰值
T=${1:-0}
if ! [[ "$T" =~ ^[0-9]+$ ]]; then
  echo "参数需为非负整数（秒），已忽略: $1" >&2
  T=0
fi

HZ=$(getconf CLK_TCK 2>/dev/null || echo 100)

# 秒数 → 人类可读
fmt_secs() {
  local s=$1 d h m
  d=$((s/86400)); s=$((s%86400))
  h=$((s/3600));  s=$((s%3600))
  m=$((s/60));    s=$((s%60))
  if   [ "$d" -gt 0 ]; then printf '%dd%dh%dm' "$d" "$h" "$m"
  elif [ "$h" -gt 0 ]; then printf '%dh%dm%ds' "$h" "$m" "$s"
  elif [ "$m" -gt 0 ]; then printf '%dm%ds' "$m" "$s"
  else printf '%ds' "$s"; fi
}

# 读取进程累计 CPU 时间（utime+stime，单位 ticks）
read_ticks() {
  local v
  v=$(sed 's/^.*) //' "/proc/$1/stat" 2>/dev/null | awk '{print $12+$13}')
  [ -n "$v" ] && echo "$v"
}

NOW_EPOCH=$(date +%s)
NOW=$(date '+%Y-%m-%d %H:%M:%S')
CORES=$(nproc)

tmp=$(mktemp)
trap 'rm -f "$tmp"' EXIT
declare -A node_of
pids=()

# 收集每个匹配进程的信息，行格式: pcpu|pid|启动时间|已运行|pmem|节点名
while read -r pid; do
  [ -z "$pid" ] && continue
  etimes=$(ps -o etimes= -p "$pid" 2>/dev/null | tr -d ' ')
  pcpu=$(ps -o pcpu=    -p "$pid" 2>/dev/null | tr -d ' ')
  pmem=$(ps -o pmem=    -p "$pid" 2>/dev/null | tr -d ' ')
  node=$(ps -o args=    -p "$pid" 2>/dev/null | grep -oP '__node:=\K[^ ]+' | head -n1)
  [ -z "$node"   ] && node="?"
  [ -z "$pcpu"   ] && pcpu=0
  [ -z "$etimes" ] && etimes=0
  start=$(date -d "@$((NOW_EPOCH - etimes))" '+%m-%d %H:%M:%S' 2>/dev/null || echo "?")
  pids+=("$pid")
  node_of[$pid]=$node
  echo "${pcpu}|${pid}|${start}|$(fmt_secs "$etimes")|${pmem}|${node}" >> "$tmp"
done < <(ps -eo pid=,args= | grep -E "$PATTERN" | grep -v grep | awk '{print $1}' | sort -u)

echo "===================================================================="
echo " 统计时间: ${NOW}          CPU 核数: ${CORES}"
echo "===================================================================="
printf "%-7s %-14s %-8s %6s %5s  %s\n" "PID" "启动时间" "已运行" "CPU%均" "MEM%" "节点"
printf '%s\n' "----------------------------------------------------------------"

if [ -s "$tmp" ]; then
  sort -t'|' -k1 -rn "$tmp" | \
    awk -F'|' -v cores="$CORES" '
      { printf "%-7s %-14s %-8s %6.1f %5s  %s\n", $2, $3, $4, $1, $5, $6; sum += $1 }
      END {
        printf "%s\n", "----------------------------------------------------------------"
        printf "%-7s %-14s %-8s %6.1f %5s  %s\n", "合计", "", "", sum, "", ""
        printf "\n 节点占用总和 : %.1f%%   (启动以来的平均占用)\n", sum
        printf " 占整机比例   : %.2f%%   ( %.1f / %d 核 )\n", sum/cores, sum, cores
      }'
else
  echo "（未找到匹配的感知节点进程）"
fi

# ---- 峰值统计（可选，T > 0 时启用） ----
if [ "$T" -gt 0 ] && [ "${#pids[@]}" -gt 0 ]; then
  echo ""
  echo "正在采样 ${T} 秒（每秒一次）统计峰值，请稍候…"

  declare -A prev peak peak_at
  for pid in "${pids[@]}"; do
    prev[$pid]=$(read_ticks "$pid")
  done

  for ((i=1; i<=T; i++)); do
    sleep 1
    now=$(date '+%H:%M:%S')
    for pid in "${pids[@]}"; do
      cur=$(read_ticks "$pid")
      [ -z "$cur" ] && continue
      p0=${prev[$pid]:-}
      if [ -n "$p0" ] && [ "$cur" -ge "$p0" ] 2>/dev/null; then
        cpu=$(awk -v d="$((cur - p0))" -v hz="$HZ" 'BEGIN{printf "%.1f", 100*d/hz}')
        prev[$pid]=$cur
        pk=${peak[$pid]:-}
        if [ -z "$pk" ] || awk -v a="$cpu" -v b="$pk" 'BEGIN{exit !(a>b)}'; then
          peak[$pid]=$cpu
          peak_at[$pid]=$now
        fi
      else
        prev[$pid]=$cur
      fi
    done
  done

  pk_tmp=$(mktemp)
  for pid in "${pids[@]}"; do
    [ -n "${peak[$pid]:-}" ] && printf "%s|%s|%s\n" "${peak[$pid]}" "${peak_at[$pid]}" "${node_of[$pid]}" >> "$pk_tmp"
  done

  echo "===================================================================="
  printf "峰值统计（最近 %d 秒采样，每秒一次）\n" "$T"
  printf "%-40s %8s  %s\n" "节点" "峰值%" "峰值时刻"
  printf '%s\n' "----------------------------------------------------------------"
  if [ -s "$pk_tmp" ]; then
    sort -t'|' -k1 -rn "$pk_tmp" | awk -F'|' -v cores="$CORES" '
      { printf "%-40s %8.1f  %s\n", $3, $1, $2; sum += $1 }
      END {
        printf "%s\n", "----------------------------------------------------------------"
        printf "%-40s %8.1f\n", "峰值合计(各节点峰值之和)", sum
        printf "%-40s %8.1f  ( %.1f / %d 核 )\n", "峰值平均(均摊到每核)", sum/cores, sum, cores
        printf "%-40s %8.1f\n", "≈ 满负荷核数", sum/100
      }
    '
  else
    echo "（采样期间未取到数据）"
  fi
  rm -f "$pk_tmp"
fi
