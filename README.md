# Open_Pit_map_construct_system

露天矿点云 OpenVDB 地图构建、更新、检查与导出工程。

本工程当前按一个完整系统管理，顶层目录是统一入口：

```text
/home/hx/vscode_/openpit_system
```

正式编译、运行、检查和导出都建议使用顶层 `scripts/` 脚本，不再使用各模块目录下的临时
`build/` 作为正式入口。

## 1. 工程组成

### `initial_vdb_builder`

初始 VDB 构建模块。

主要功能：

- 读取 LAS、LAZ、PLY、PCD 点云文件。
- 按配置中的 `voxel_size`、`origin`、`storage_mode`、`tile_size` 建立 OpenVDB PointDataGrid。
- 支持 `single` 不分块模式和 `tiled` 分块模式。
- 将点云写入 VDB，并为每条记录建立时间属性：
  - `time_begin`
  - `time_end`
  - `is_active`
- 输出地图版本目录，包括：
  - `metadata.json`
  - `manifest.json`
  - `build_report.json`
  - `map_init.vdb` 或 `tiles/*.vdb`

重要配置目录：

```text
initial_vdb_builder/config
```

常用配置示例：

```text
initial_vdb_builder/config/init_vdb_config.yaml
initial_vdb_builder/config/global_scan_map.yaml
```

模块说明文档：

```text
initial_vdb_builder/README.md
```

### `map_update`

地图更新模块。

主要功能：

- 读取已有初始 VDB 地图版本。
- 读取一次更新中的 removed 点云和 added 点云。
- 根据初始构建时的 transform 规则，把世界坐标统一映射到 VDB 体素坐标。
- 对 removed 点对应的历史记录关闭：
  - 设置 `time_end = update_time`
  - 设置 `is_active = false`
- 对 added 点追加新历史记录：
  - 设置 `time_begin = update_time`
  - 设置 `time_end = +infinity`
  - 设置 `is_active = true`
- 如果同一体素同时出现在 removed 和 added 中，本轮视为无明确净变化：
  - 不关闭旧记录；
  - 不新增记录；
  - 在报告中统计为 `overlap_added_removed_voxels`。
- 支持 tiled 地图只更新受影响 tile。
- 多 tile 更新时会强制保留备份；如果某个 tile 写回失败，会回滚已写回 tile，避免版本处于半更新状态。
- 输出更新报告 `update_reports/update_*.json`。

重要配置目录：

```text
map_update/config
```

常用配置示例：

```text
map_update/config/map_update_config.yaml
map_update/config/mine02_avia_mapping_update_conig/mine02_accumulation_test_update.yaml
```

模块说明文档：

```text
map_update/README.md
```

### `vdb_query`

VDB 查询筛选与 PLY 导出模块。

主要功能：

- 读取已有 VDB 地图版本的 `metadata.json` 和 `manifest.json`。
- 复用初始构建的 `CoordinateTransform` 和 `TilePartitioner2D`。
- 支持 `global`、`local_xy`、`tile_list`、`local_prior_map` 四类查询。
- 使用 OpenVDB PointDataGrid 原生遍历读取 `time_begin` / `time_end`。
- 默认筛选当前最新有效点：

```text
time_end = +infinity
```

- 也可以按历史时刻查询：

```text
time_begin <= query_time < time_end
```

- 将筛选结果导出为 binary little-endian PLY，包含 float x/y/z 与 uchar RGB。
- 同时生成 JSON 查询报告，记录 tile 选择、点数统计、耗时、输出文件和 HeightGrid 预留接口。
- 支持 `output.streaming: true` 的单遍流式导出，适合全局或超大点数结果，同时降低查询耗时与内存峰值。
- 查询模块只读 VDB，不修改 VDB、metadata 或 manifest。

模块说明文档：

```text
vdb_query/README.md
```

### `multi_source_fusion`

多源变动检测结果融合模块。

主要功能：

- 读取多个来源的 `added_points.pcd`、`removed_points.pcd` 及其置信度 metadata。
- 校验每个来源与目标 VDB 版本的坐标契约一致性，包括 `voxel_size`、`origin`、体素中心规则和坐标契约 hash。
- 按体素合并多源 added / removed 证据，计算新增、删除或冲突决策。
- 支持孤立噪声标记或从更新输入中排除。
- 输出融合后的 added / removed PCD、冲突点、带属性分析 PCD 和 `fusion_report.json`。
- 仅生成可供 `map_update` 使用的融合更新点云，不直接修改 VDB 地图。

主要可执行文件：

```text
build/multi_source_fusion/generate_source_confidence_metadata
build/multi_source_fusion/run_multi_source_fusion
```

模块说明文档：

```text
multi_source_fusion/README.md
multi_source_fusion/multi_source_fusion_usage.md
```

### `scripts`

顶层运行脚本目录。

这些脚本是当前推荐的正式使用入口：

```text
scripts/build_all.sh
scripts/build_initial_map.sh
scripts/run_update.sh
scripts/inspect_map.sh
scripts/export_vdb_to_ply.sh
```

脚本内部已经固定使用顶层 `build/` 下的可执行文件。若脚本提示缺少可执行文件，先执行：

```bash
./scripts/build_all.sh
```

### `offline_ab_excavation_change_detection_restore.ipynb`

离线 A/B 点云变动检测 notebook。

用途：

- 对两个阶段点云进行离线差异检测。
- 生成 map_update 所需的 removed 点云和 added 点云。

当前检测策略：

- A 表示更新前点云，通常应来自 `vdb_query` 导出的当前有效 VDB 点云。
- B 表示更新后点云，通常来自新的局部建图或处理后点云。
- 检测时先按与 VDB 一致的 `voxel_size`、`origin` 将 A/B 点云归一到体素中心。
- 在 BEV 栅格上进行双向高度变化检测，支持挖除和堆积两类变化。
- 先用严格阈值得到高置信变化区域，再对变化 mask 做小范围闭运算，填补边界小孔。
- removed 输出采用“核心变化区 + 点级边界清理”：
  - 核心变化区内的 A 点作为 removed；
  - 边界候选区不再整格删除；
  - 只有当 A 点相对邻域 B 表面高度包络有明确差异时，才作为边界 removed；
  - 没有 B 邻域支撑的边界区域不会被直接删除。
- added 输出采用“变化区 B 点 + 可选 B-only 邻域补充”，避免把大量未变化背景写成新增点。

关键边界清理参数：

```text
APPLY_CHANGE_CELL_CLOSING
CLOSING_RADIUS_CELLS
DILATE_CELLS_FOR_REMOVE
DILATE_CELLS_FOR_ADD
BOUNDARY_CLEANUP_RADIUS_CELLS
BOUNDARY_NEIGHBOR_RADIUS_CELLS
BOUNDARY_HEIGHT_MARGIN
MAX_CLEANUP_REMOVED_RATIO
```

默认原则：

- `DILATE_CELLS_FOR_REMOVE` 默认保持 `0`，避免整格扩张 remove 造成规则真空带。
- `BOUNDARY_HEIGHT_MARGIN` 控制边界补删的高度证据阈值。
- `MAX_CLEANUP_REMOVED_RATIO` 限制边界额外 removed 点数量，避免过度侵蚀。

注意：

- notebook 当前作为离线变动检测功能入口保留在工程根目录。
- 生成的 add/remove 点云建议放入 `/home/hx/vdb_database/add_expire_points`，不要混入代码目录。
- A/B 输入点云的坐标规则必须和初始 VDB 构建时使用的 transform 规则保持一致，否则后续 VDB 更新会出现体素匹配错误。
- 如果 A 不是来自同一 VDB 版本的当前有效导出，即使初始点云来源相同，也可能因为版本更新次数、局部范围或体素化规则不同导致 removed 匹配率下降。

## 2. 数据目录约定

代码目录：

```text
/home/hx/vscode_/openpit_system
```

大体量原始或处理后点云目录示例：

```text
/home/hx/carla_bag
/home/hx/open_pit_system_data
```

VDB 数据库和运行结果统一放在：

```text
/home/hx/vdb_database
```

建议固定分为：

```text
/home/hx/vdb_database/<map_id>/versions/<version_id>
/home/hx/vdb_database/add_expire_points
/home/hx/vdb_database/vdb_query_outputs
```

含义：

- `<map_id>/versions/<version_id>`：初始构建和后续更新后的 VDB 地图版本。
- `add_expire_points`：变动检测得到的 added/removed 更新点云。
- `vdb_query_outputs`：VDB 查询筛选后导出的 PLY 和 JSON 报告。

不要把大体量 `.vdb`、`.ply`、`.pcd`、`.las`、`.laz` 输出到工程代码目录，避免污染 Git 工作区。

## 3. 编译工程

从工程根目录执行：

```bash
cd /home/hx/vscode_/openpit_system
./scripts/build_all.sh
```

脚本实际执行：

```bash
cmake -S /home/hx/vscode_/openpit_system -B /home/hx/vscode_/openpit_system/build -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build /home/hx/vscode_/openpit_system/build -j2
```

`RelWithDebInfo` 会启用优化并保留调试符号，适合作为当前工程的默认构建类型。若只追求运行速度，可在脚本中改为 `Release`。

编译完成后的正式可执行文件位置：

```text
build/initial_vdb_builder/build_initial_vdb
build/initial_vdb_builder/inspect_vdb
build/map_update/update_vdb_map
build/map_update/inspect_update_result
build/vdb_query/query_vdb_map
build/multi_source_fusion/generate_source_confidence_metadata
build/multi_source_fusion/run_multi_source_fusion
```

如需运行测试：

```bash
ctest --test-dir build --output-on-failure
```

## 4. 构建初始 VDB 地图

命令格式：

```bash
./scripts/build_initial_map.sh <initial_vdb_config.yaml>
```

示例：

```bash
./scripts/build_initial_map.sh initial_vdb_builder/config/init_vdb_config.yaml
```

或：

```bash
./scripts/build_initial_map.sh initial_vdb_builder/config/init_vdb_config.yaml
```

执行前需要检查配置文件中的关键字段：

```yaml
map_id: mine02_avia_mapping_optimized
version_id: v000001_initial
input_file: /path/to/input_point_cloud.ply
storage_mode: tiled
voxel_size: 0.05
origin: [0.0, 0.0, 0.0]
tile_size: [100.0, 100.0]
output_dir: /home/hx/vdb_database/mine02_avia_mapping_optimized/versions/v000001_initial
```

需要按实际任务修改：

- `map_id`：地图名称，也是数据库目录名的一部分。
- `version_id`：地图版本名称。
- `input_file`：初始点云路径。
- `storage_mode`：
  - `single`：不分块，输出单个 `map_init.vdb`。
  - `tiled`：分块，输出 `tiles/tile_x_y.vdb`。
- `voxel_size`：体素大小，例如 5 cm 写为 `0.05`。
- `origin`：VDB 坐标转换原点。后续更新和查询必须沿用同一规则。
- `tile_size`：tiled 模式下每个 tile 在 X/Y 方向的世界坐标尺寸。
- `output_dir`：VDB 版本输出目录。

输出结果：

```text
<output_dir>/metadata.json
<output_dir>/manifest.json
<output_dir>/build_report.json
<output_dir>/map_init.vdb
```

或 tiled 模式：

```text
<output_dir>/metadata.json
<output_dir>/manifest.json
<output_dir>/build_report.json
<output_dir>/tiles/tile_<x>_<y>.vdb
```

## 5. 执行地图更新

命令格式：

```bash
./scripts/run_update.sh <map_update_config.yaml>
```

示例：

```bash
./scripts/run_update.sh map_update/config/map_update_config.yaml
```

或：

```bash
./scripts/run_update.sh map_update/config/mine02_avia_mapping_update_conig/mine02_accumulation_test_update.yaml
```

执行前需要检查更新配置文件中的关键字段：

```yaml
map_id: mine02_avia_mapping_optimized
version_id: v000001_initial
version_dir: /home/hx/vdb_database/mine02_avia_mapping_optimized/versions/v000001_initial
removed_points_file: /home/hx/vdb_database/add_expire_points/example/removed_points.pcd
added_points_file: /home/hx/vdb_database/add_expire_points/example/added_points.pcd
update_time: 1782529591.897658
backup_before_overwrite: true
```

需要按实际任务修改：

- `version_dir`：要更新的已有 VDB 地图版本目录。
- `removed_points_file`：需要关闭历史记录的点云。
- `added_points_file`：需要追加为新有效记录的点云。
- `update_time`：本次更新写入的时间戳。若配置支持自动生成，可按模块配置说明使用。
- `backup_before_overwrite`：是否在覆盖 VDB 前保留 `.bak`。多 tile 更新时系统会强制启用有效备份。

更新后通常会生成：

```text
<version_dir>/update_reports/update_<time>.json
```

报告中应重点检查：

- 输入 add/remove 点数。
- 受影响 tile 数量。
- removed 匹配成功数量和失败数量。
- added 写入数量。
- 每个 tile 处理耗时。
- VDB 写回耗时。

## 6. 检查 VDB 地图版本

命令格式：

```bash
./scripts/inspect_map.sh <version_dir>
```

示例：

```bash
./scripts/inspect_map.sh /home/hx/vdb_database/mine02_avia_mapping_optimized/versions/v000001_initial
```

用途：

- 检查某个版本目录下的 VDB 文件。
- 统计历史记录总数。
- 统计当前有效点数量。
- 检查 tiled 地图中各 tile 的记录情况。

常用场景：

- 初始构建完成后确认输出是否正常。
- map_update 完成后确认 active 点数量是否符合预期。
- 大规模更新前后做定量对比。

## 7. 查询筛选 VDB 并导出 PLY

命令格式：

```bash
./scripts/export_vdb_to_ply.sh --config <vdb_query_config.yaml>
```

示例：

```bash
./scripts/export_vdb_to_ply.sh --config vdb_query/config/vdb_query_config.yaml
```

查询类型在 YAML 中配置：

```yaml
query:
  type: global              # global / local_xy / tile_list / local_prior_map
  time_mode: current_active # current_active / exact_timestamp
  query_time_timestamp: 0.0
```

`current_active` 筛选条件：

```text
time_end = +infinity
```

含义：

- 只导出当前最新有效点。
- 已被 removed 关闭的历史点不会导出。

输出路径由配置控制：

```yaml
output:
  format: binary_ply
  path: /home/hx/vdb_database/vdb_query_outputs/query_result.ply

report:
  path: /home/hx/vdb_database/vdb_query_outputs/query_report.json
```

输出文件：

```text
/home/hx/vdb_database/vdb_query_outputs/query_result.ply
/home/hx/vdb_database/vdb_query_outputs/query_report.json
```

查询模块支持：

- `global`：读取 manifest 中全部 VDB 文件。
- `local_xy`：先按 XY 范围筛选相关 tile，再对点做精确 XY 过滤。
- `tile_list`：读取指定 tile key。
- `local_prior_map`：根据车辆中心点和半径生成圆形局部先验地图，默认半径 100 m。

## 8. 按历史时刻导出 VDB 地图

将配置中的时间模式改为：

```yaml
query:
  type: global
  time_mode: exact_timestamp
  query_time_timestamp: 1782141778.966
```

然后执行：

```bash
./scripts/export_vdb_to_ply.sh --config vdb_query/config/vdb_query_config.yaml
```

历史查询筛选规则：

```text
time_begin <= query_time < time_end
```

适用场景：

- 恢复某次更新后的历史地图状态。
- 对比第一次、第二次、第三次更新之间的地图变化。
- 生成用于历史状态检查或可视化的阶段性 PLY。

## 9. 推荐完整工作流

### 初始建图

```bash
cd /home/hx/vscode_/openpit_system
./scripts/build_all.sh
./scripts/build_initial_map.sh initial_vdb_builder/config/init_vdb_config.yaml
./scripts/inspect_map.sh /home/hx/vdb_database/mine02_avia_mapping_optimized/versions/v000001_initial
```

### 一次地图更新

如果更新点来自 A/B 变动检测，推荐顺序是：

1. 使用 `vdb_query` 从当前 VDB 版本导出更新前 A 点云；
2. 准备更新后的 B 点云；
3. 在 `offline_ab_excavation_change_detection_restore.ipynb` 中生成 `removed_points.pcd` 和 `added_points.pcd`；
4. 使用 `map_update` 将这组 removed/add 应用到同一个 VDB 版本。

```bash
cd /home/hx/vscode_/openpit_system
./scripts/run_update.sh map_update/config/mine02_avia_mapping_update_conig/mine02_accumulation_test_update.yaml
./scripts/inspect_map.sh /home/hx/vdb_database/mine02_avia_mapping_optimized/versions/v000001_initial
```

### 导出受影响 tile 的最新点检查更新效果

```bash
./scripts/export_vdb_to_ply.sh --config vdb_query/config/vdb_query_config.yaml
```

### 查看导出报告

```bash
cat /home/hx/vdb_database/vdb_query_outputs/query_report.json
```

### 多车批次更新与可选融合

标准时间窗口内的多车批次不做点云预融合：后端把各车辆上传的多份
`added_points.pcd` / `removed_points.pcd` 一次性交给 `map_update`，由其按体素去重并完成一次更新。

只有明确需要按来源置信度解决相互冲突时，才可选用 `multi_source_fusion` 生成融合输入：

```bash
build/multi_source_fusion/generate_source_confidence_metadata --config multi_source_fusion/config/source_metadata_config_example.yaml
build/multi_source_fusion/run_multi_source_fusion --config multi_source_fusion/config/fusion_config_example.yaml
./scripts/run_update.sh <fused_map_update_config.yaml>
```

可选融合模块只负责输出 fused added / removed 点云和报告；真正写入 VDB 的步骤仍由 `map_update` 完成。

## 10. 配置修改原则

### 初始构建配置

修改点：

- 输入点云路径：`input_file`
- 输出版本目录：`output_dir`
- 地图编号：`map_id`
- 版本编号：`version_id`
- 是否分块：`storage_mode`
- 分块尺寸：`tile_size`
- 体素大小：`voxel_size`
- 坐标原点：`origin`

原则：

- 同一个 VDB 地图版本一旦构建完成，后续更新必须沿用该版本的 `metadata.json` 和 `manifest.json` 中的坐标规则。
- 不要在已有版本上随意改变 `voxel_size`、`origin`、`tile_size` 后继续更新。
- 大范围地图建议使用 `tiled`。
- 小范围局部验证可使用 `single`。

### 更新配置

修改点：

- 被更新的版本目录：`version_dir`
- removed 点云路径：`removed_points_file`
- added 点云路径：`added_points_file`
- 更新时间：`update_time`
- 备份策略：`backup_before_overwrite`

原则：

- removed 和 added 必须来自与当前 VDB 地图坐标规则一致的点云。
- removed 匹配依据是精确体素身份，不是最近邻搜索。
- 如果 removed 点云不是从同一坐标规则下的 VDB 或 A/B 检测结果得到，可能出现大量匹配失败。
- 多 tile 更新时不要手动删除 `.bak`，除非已经确认更新成功且不再需要回滚。

### 查询导出配置

查询导出使用 `vdb_query/config/vdb_query_config.yaml`：

- `query.type`：`global`、`local_xy`、`tile_list` 或 `local_prior_map`。
- `query.time_mode`：`current_active` 或 `exact_timestamp`。
- `query.query_time_timestamp`：历史查询时间戳。
- `local_xy`：局部 XY 查询范围。
- `tile_list.tiles`：指定 tile key 列表。
- `local_prior_map`：车辆中心、半径和 pose 来源。
- `output.path`：输出 binary PLY 路径。
- `report.path`：输出 query report 路径。

## 11. 常见问题

### 提示 `missing executable`

原因：

- 还没有编译。
- `build/` 被删除。
- 当前不在工程根目录执行脚本。

处理：

```bash
cd /home/hx/vscode_/openpit_system
./scripts/build_all.sh
```

### 输出目录创建失败

原因：

- 配置中的 `output_dir` 指向了无权限路径，例如 `/data/...`。

处理：

- 改成当前用户可写目录，例如：

```text
/home/hx/vdb_database/<map_id>/versions/<version_id>
```

### removed 点匹配数量很低

常见原因：

- removed 点云和 VDB 初始构建时的体素坐标规则不一致。
- A/B 变动检测输入点云未统一到同一 transform 规则。
- 点云经过重采样、滤波或坐标偏移后，不再落在原来的体素中心。
- 当前更新逻辑按精确体素匹配，不是距离阈值匹配。

处理：

- 确认 removed/added 生成算法使用和初始 VDB 完全一致的 `voxel_size`、`origin`、体素中心定义。
- 优先从 VDB 导出的当前有效点或同规则体素化后的点云生成 removed。

### 更新后爆堆边缘有残渣

常见原因：

- A/B 检测输出的 `removed_points` 没覆盖到边缘旧体素。
- 边缘处 B 点云遮挡、稀疏或缺失，检测算法没有足够证据判断这些 A 点应被删除。
- BEV 栅格内新旧点混合，变化比例或高度分位差不足，边缘 cell 被漏检。
- `map_update` 是精确 voxel 更新，不会主动扩张 remove 范围。

处理：

- 优先检查 `summary.json` 中 `raw_removed_points`、`removed_points`、`boundary_cleanup_points_after_cap`。
- 如果残渣明显，可以小幅降低 `BOUNDARY_HEIGHT_MARGIN`，例如从 `0.20` 调到 `0.15`。
- 也可以适当增大 `BOUNDARY_CLEANUP_RADIUS_CELLS`，但需要观察是否产生过删。
- 不建议在 `map_update` 中做邻域删除；边界策略应放在变动检测阶段。

### 更新后出现点云真空带

常见原因：

- remove 范围整格扩张过大。
- `GRID_RESOLUTION` 较粗，例如 `0.50m`，而 VDB 体素为 `0.05m`，扩张 1 个 BEV cell 就相当于 10 个 voxel 宽。
- 边界 cleanup 删除了没有 B 邻域支撑的 A 点。

处理：

- 保持 `DILATE_CELLS_FOR_REMOVE = 0`。
- 使用点级边界清理，不要直接把扩张 cell 内所有 A 点作为 removed。
- 如果仍然出现真空带，降低 `MAX_CLEANUP_REMOVED_RATIO`，例如从 `0.25` 调到 `0.15`。
- 如果边界过于激进，提高 `BOUNDARY_HEIGHT_MARGIN`。

### tiled 模式 tile 数量太多

原因：

- `tile_size` 设置过小。
- 点云范围很大。

处理：

- 先统计点云范围和点数。
- 根据地图范围选择合理 `tile_size`。
- 目标是避免单 tile 过大，同时也避免 tile 数量过多造成管理和更新开销。

### VDB 文件比 PLY 大

可能原因：

- VDB 保存的是带时间历史属性的 PointDataGrid，不只是 xyz。
- 每条记录可能包含 `time_begin`、`time_end`、`is_active` 等属性。
- VDB 还包含树结构、attribute array、metadata、tile/grid 结构开销。
- 如果经历多次更新，同一体素可能保留多条历史记录。

## 12. Git 与生成文件管理

代码、配置、脚本、README 应纳入 Git 管理。

不应纳入 Git 的内容：

- `build/`
- 模块内临时 `build/`
- `.vdb`
- `.ply`
- `.pcd`
- `.las`
- `.laz`
- 大体量实验输出
- VDB 数据库目录 `/home/hx/vdb_database`

如发现大体量输出进入工程目录，应迁移到：

```text
/home/hx/vdb_database
```

并检查 `.gitignore` 是否覆盖相关文件类型。
