#!/usr/bin/env bash
set -euo pipefail

# build_initial_map.sh
#
# 用途：
#   调用 initial_vdb_builder 模块，把输入点云构建为初始 OpenVDB 地图版本。
#
# 命令格式：
#   ./scripts/build_initial_map.sh <initial_vdb_config.yaml>
#
# 示例：
#   ./scripts/build_initial_map.sh initial_vdb_builder/config/init_vdb_config.yaml
#   ./scripts/build_initial_map.sh initial_vdb_builder/config/init_vdb_config.yaml
#
# 这个脚本实际调用：
#   build/initial_vdb_builder/build_initial_vdb --config <initial_vdb_config.yaml>
#
# 执行前必须确认：
#   1. 已经运行过 ./scripts/build_all.sh。
#   2. 配置文件中的 input_file 指向真实存在的点云。
#   3. 配置文件中的 output_dir 是当前用户可写目录。
#   4. storage_mode、voxel_size、origin、tile_size 符合当前地图任务。
#
# 初始构建配置中最常修改的字段：
#   map_id        地图 ID，会影响输出目录和元数据。
#   version_id    版本 ID，例如 v000001_initial。
#   input_file    输入 LAS/LAZ/PLY/PCD 点云路径。
#   storage_mode  single 表示不分块；tiled 表示按 tile 分块。
#   voxel_size    体素大小，例如 5 cm 写 0.05。
#   origin        坐标变换原点。后续更新必须沿用该规则。
#   tile_size     tiled 模式下每个 tile 的 X/Y 世界坐标尺寸。
#   output_dir    初始 VDB 地图版本输出目录。
#
# 输出结果：
#   single 模式：
#     <output_dir>/map_init.vdb
#     <output_dir>/metadata.json
#     <output_dir>/manifest.json
#     <output_dir>/build_report.json
#
#   tiled 模式：
#     <output_dir>/tiles/tile_<x>_<y>.vdb
#     <output_dir>/metadata.json
#     <output_dir>/manifest.json
#     <output_dir>/build_report.json
#
# 注意：
#   如果脚本提示 missing executable，说明还没有编译或 build/ 被清理了，
#   先执行 ./scripts/build_all.sh。

if [[ $# -ne 1 ]]; then
  echo "usage: $0 <initial_vdb_config.yaml>" >&2
  exit 2
fi

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CONFIG_PATH="$1"
TOOL="${ROOT_DIR}/build/initial_vdb_builder/build_initial_vdb"

if [[ ! -x "${TOOL}" ]]; then
  echo "missing executable: ${TOOL}" >&2
  echo "run ./scripts/build_all.sh first" >&2
  exit 1
fi

"${TOOL}" --config "${CONFIG_PATH}"
