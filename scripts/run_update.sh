#!/usr/bin/env bash
set -euo pipefail

# run_update.sh
#
# 用途：
#   调用 map_update 模块，对已有 VDB 地图版本执行一次 added/removed 更新。
#
# 命令格式：
#   ./scripts/run_update.sh <map_update_config.yaml>
#
# 示例：
#   ./scripts/run_update.sh map_update/config/map_update_config.yaml
#   ./scripts/run_update.sh map_update/config/mine02_avia_mapping_update_conig/mine02_accumulation_test_update.yaml
#
# 这个脚本实际调用：
#   build/map_update/update_vdb_map --config <map_update_config.yaml>
#
# 执行前必须确认：
#   1. 已经运行过 ./scripts/build_all.sh。
#   2. version_dir 指向已经构建完成的 VDB 地图版本目录。
#   3. version_dir 下存在 metadata.json 和 manifest.json。
#   4. removed_points_file 和 added_points_file 指向真实存在的点云。
#   5. removed/added 点云使用的坐标规则必须和初始 VDB 构建时一致。
#
# 更新配置中最常修改的字段：
#   map_id                地图 ID，应和被更新版本一致。
#   version_id            版本 ID，应和被更新版本一致。
#   version_dir           被更新的 VDB 地图版本目录。
#   removed_points_path   本次需要关闭的点云记录，单文件写法。
#   added_points_path     本次需要新增的点云记录，单文件写法。
#   removed_points_paths  多检测区域同一更新时间时的 removed 文件列表。
#   added_points_paths    多检测区域同一更新时间时的 added 文件列表。
#   update_time           本次更新时间戳。
#   backup_before_overwrite 是否覆盖前保留 .bak 备份。
#
# 更新输出：
#   <version_dir>/update_reports/update_<time>.json
#
# 报告中重点查看：
#   - add/remove 输入点数
#   - overlap_added_removed_voxels，同一体素同时出现在 add/remove 中而被忽略的数量
#   - affected tiles
#   - removed 匹配成功/失败数量
#   - added 写入数量
#   - 每个 tile 的处理耗时和写回耗时
#
# 注意：
#   当前更新逻辑按精确体素身份匹配 removed 点，不是最近邻匹配。
#   如果 removed 点云没有遵守初始 VDB 的 transform/voxel center 规则，
#   可能出现大量匹配失败。
#
#   如果同一体素同时出现在 added 和 removed 中，程序会在收集阶段将该体素
#   从两边都移除，本轮不关闭也不新增，并在报告中记录
#   overlap_added_removed_voxels。这可以避免重复执行同一份输入时产生伪更新。
#
#   如果多个检测区域属于同一次更新时间，可以在 YAML 中写：
#     input:
#       added_points_paths:
#         - /path/area1/added_points.pcd
#         - /path/area2/added_points.pcd
#       removed_points_paths:
#         - /path/area1/removed_points.pcd
#         - /path/area2/removed_points.pcd
#       format: auto
#   多个 added 文件会合并为同一批新增体素，多个 removed 文件会合并为
#   同一批关闭体素，并共享同一个 update_time。
#
#   tiled 多 tile 更新时，程序会强制使用有效备份；如果后续 tile 写回失败，
#   已经写回的 tile 会尝试从 .bak 回滚，避免地图版本处于半更新状态。

if [[ $# -ne 1 ]]; then
  echo "usage: $0 <map_update_config.yaml>" >&2
  exit 2
fi

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CONFIG_PATH="$1"
TOOL="${ROOT_DIR}/build/map_update/update_vdb_map"

if [[ ! -x "${TOOL}" ]]; then
  echo "missing executable: ${TOOL}" >&2
  echo "run ./scripts/build_all.sh first" >&2
  exit 1
fi

"${TOOL}" --config "${CONFIG_PATH}"
