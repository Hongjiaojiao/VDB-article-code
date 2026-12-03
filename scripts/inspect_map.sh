#!/usr/bin/env bash
set -euo pipefail

# inspect_map.sh
#
# 用途：
#   调用 map_update 模块中的 inspect_update_result 工具，检查某个 VDB 地图版本目录。
#
# 命令格式：
#   ./scripts/inspect_map.sh <version_dir>
#
# 示例：
#   ./scripts/inspect_map.sh /home/hx/vdb_database/mine02_avia_mapping_optimized/versions/v000001_initial
#
# 这个脚本实际调用：
#   build/map_update/inspect_update_result --version-dir <version_dir>
#
# 参数说明：
#   <version_dir> 必须是一个完整 VDB 地图版本目录，通常形如：
#     /home/hx/vdb_database/<map_id>/versions/<version_id>
#
# version_dir 下通常应包含：
#   metadata.json
#   manifest.json
#   build_report.json
#   map_init.vdb
#
# 或 tiled 模式：
#   metadata.json
#   manifest.json
#   build_report.json
#   tiles/tile_<x>_<y>.vdb
#
# 适用场景：
#   1. 初始建图后检查记录数量和有效点数量。
#   2. 地图更新后检查全局 active 点数量变化。
#   3. 检查 tiled 地图中各 tile 的记录分布。
#   4. 更新异常时确认某个版本目录是否仍可读。
#
# 注意：
#   这个脚本只读取 VDB 地图并输出统计信息，不会修改 VDB 文件。
#   如果脚本提示 missing executable，先执行 ./scripts/build_all.sh。

if [[ $# -ne 1 ]]; then
  echo "usage: $0 <version_dir>" >&2
  exit 2
fi

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
VERSION_DIR="$1"
TOOL="${ROOT_DIR}/build/map_update/inspect_update_result"

if [[ ! -x "${TOOL}" ]]; then
  echo "missing executable: ${TOOL}" >&2
  echo "run ./scripts/build_all.sh first" >&2
  exit 1
fi

"${TOOL}" --version-dir "${VERSION_DIR}"
