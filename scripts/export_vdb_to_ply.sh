#!/usr/bin/env bash
set -euo pipefail

# export_vdb_to_ply.sh
#
# 用途：
#   调用 vdb_query 查询筛选模块，从已有 VDB 地图版本中筛选点并导出 binary PLY。
#   查询入口以 metadata.json / manifest.json 为准，不直接接收裸 tile.vdb 文件。
#
# 命令格式：
#   ./scripts/export_vdb_to_ply.sh --config <vdb_query_config.yaml>
#
# 示例：
#   ./scripts/export_vdb_to_ply.sh --config vdb_query/config/vdb_query_config.yaml
#
# 实际调用：
#   build/vdb_query/query_vdb_map --config <vdb_query_config.yaml>
#
# 配置文件中最常修改的字段：
#   map.map_id / map.version_id       要查询的地图版本。
#   database.root_dir                 VDB 数据库根目录。
#   query.type                        global、local_xy、tile_list 或 local_prior_map。
#   query.time_mode                   current_active 或 exact_timestamp。
#   query.query_time_timestamp        exact_timestamp 模式使用的 Unix 时间戳。
#   local_xy                          局部 XY 查询范围。
#   tile_list.tiles                   指定 tile key 列表。
#   local_prior_map                   车辆中心和半径；默认半径建议 100 m。
#   output.path                       输出 binary PLY 路径。
#   output.streaming                  false 为内存缓存写出；true 为两遍扫描流式写出。
#   report.path                       输出 query_report.json 路径。
#
# 查询规则：
#   current_active:
#     筛选 time_end = +inf 的当前有效点。
#
#   exact_timestamp:
#     筛选 time_begin <= query_time_timestamp < time_end 的历史点。
#
# 输出：
#   output.path 指定的 binary_little_endian PLY，包含 float x/y/z 与 uchar RGB。
#   report.path 指定的 query_report.json，包含 tile 选择、点数量、耗时、
#   native_query 和 HeightGrid 预留接口说明。
#
# output.streaming 建议：
#   false:
#     适合 local_xy、local_prior_map 等小范围查询；查询结果会保存在内存中。
#   true:
#     适合 global、多 tile、大规模导出；单遍扫描并在结束时回填点数，
#     内存峰值接近单个 OpenVDB leaf/batch，但 VDB 会被扫描两遍。
#
# 注意：
#   查询模块只读 VDB，不修改 VDB、metadata.json 或 manifest.json。
#   如果脚本提示 missing executable，先执行 ./scripts/build_all.sh。

usage() {
  cat >&2 <<'EOF'
usage:
  export_vdb_to_ply.sh --config <vdb_query_config.yaml>

Example:
  ./scripts/export_vdb_to_ply.sh --config vdb_query/config/vdb_query_config.yaml
EOF
}

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TOOL="${ROOT_DIR}/build/vdb_query/query_vdb_map"
CONFIG_PATH=""

while [[ $# -gt 0 ]]; do
  case "$1" in
    --config)
      [[ $# -ge 2 ]] || { usage; exit 2; }
      CONFIG_PATH="$2"
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "unknown argument: $1" >&2
      usage
      exit 2
      ;;
  esac
done

if [[ -z "${CONFIG_PATH}" ]]; then
  usage
  exit 2
fi

if [[ ! -x "${TOOL}" ]]; then
  echo "missing executable: ${TOOL}" >&2
  echo "run ./scripts/build_all.sh first" >&2
  exit 1
fi

"${TOOL}" --config "${CONFIG_PATH}"
