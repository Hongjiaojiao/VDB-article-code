# 地图更新模块

`map_update` 在已有 `initial_vdb_builder` 初始地图基础上维护每个体素的历史状态链。
它不会创建新版本，也不会扩展地图边界，而是安全覆盖目标版本中受影响的 VDB 文件。

## 与初始构建模块的关系

更新模块直接链接并复用 `initial_vdb_builder_lib` 中的公共实现：

- `CoordinateTransform`：保证更新点与初始地图使用完全相同的 world-to-voxel 规则。
- `TilePartitioner2D`：保证更新点映射到已有的相同 tile。
- `IPointReader` / `PointReaderFactory`：通过 PDAL 流式读取 LAS、LAZ、PLY、PCD。
- `TileKey2D`、`VoxelKey` 及哈希类型。
- `VDBSchema`、`VDBWriter` 和初始版本的文件组织约定。

`map_update_config.yaml` 不允许配置体素尺寸、Transform 原点、tile 尺寸或 Grid 名称。
这些参数只从目标版本的 `metadata.json` 和 `manifest.json` 读取，避免更新地图与初始地图发生坐标漂移。

坐标统一遵循初始 VDB 的 OpenVDB Transform：

```text
index_float = transform.worldToIndex(world)
voxel_coord = floor(index_float + 0.5)
world_center = transform.indexToWorld(voxel_coord)
P = (0,0,0)
```

其中 metadata 的 origin 表示索引 `(0,0,0)` 的体素中心世界坐标。

## 更新语义

每个 VDB 点保存：

```text
P, time_begin, time_end, rgb_r, rgb_g, rgb_b
```

点的空间位置由全局 `voxel_coord` 表达，所有历史点的 `P` 恒为 `(0,0,0)`。
added 点云读取逐点 RGB，并写入新增历史记录；同一体素的重复 added 点颜色取逐通道平均。输入不含 RGB 时使用白色 `(255,255,255)`。

同一体素允许存在多条历史记录，并按 `time_begin` 从早到晚排列：

```text
record 0: [t0, t1)
record 1: [t1, t2)
record 2: [t2, +inf)
```

任意时刻最多只能有一条 active 记录。查询时间 `t` 的有效状态时使用：

```text
time_begin <= t < time_end
```

### removed_points

`removed_points` 只关闭对应体素内 `time_begin` 最大且 `time_end=+inf` 的最新记录：

```text
latest.time_end = update_time
```

无历史、最新记录已关闭或时间冲突时忽略该点，并写入 `update_report.json`。

### added_points

`added_points` 只在以下情况写入新 active 记录：

- 该体素没有历史记录；
- 最新记录已关闭，且 `latest.time_end <= update_time`。

如果最新记录仍为 active，则忽略并统计。

同一体素同时出现在 removed 和 added 中时，认为本轮检测对该体素没有明确净变化。
收集阶段会把该体素从两类输入中同时移除，不关闭旧记录，也不新增记录：

```text
removed_voxels 中存在 voxel A
added_voxels 中也存在 voxel A
=> voxel A 本轮忽略
```

被忽略的交集数量写入报告字段 `input.overlap_added_removed_voxels` 和
`quantitative_analysis.overlap_added_removed_voxels`。该规则避免同一份更新输入重复执行时，
交集体素反复产生“关闭再新增”的伪更新。

## 地图范围限制

更新模块不扩展地图：

- `tiled`：更新点计算出的 `tile_key` 必须已存在于 `manifest.json`。
- `single`：更新点必须落在 `metadata.json` 的 `voxel_bounds` 中。
- 旧 single metadata 缺少 `voxel_bounds` 时，会读取 `map_init.vdb` 计算并补写。
- tiled 模式绝不因为 added 点而创建新 tile。

## 大点云处理

added 和 removed 点云均通过已有 PDAL 流式读取器读取，只保留去重后的体素坐标。
两类输入分别去重、分别建立 tile 队列，不会混合：

```text
added_voxels   -> added_tile_queues
removed_voxels -> removed_tile_queues
```

每个受影响 tile 单独读取、更新、重建和覆盖，未受影响 tile 不会重写。

## 安全覆盖

每个 VDB 文件使用以下流程：

```text
写 target.vdb.tmp
重新打开并确认 tmp 可读
target.vdb -> target.vdb.bak（可配置）
tmp -> target.vdb
替换失败时恢复 bak
```

`.bak` 文件保留为本次覆盖前的备份。

## 属性压缩

当前工程使用 OpenVDB PointDataGrid 属性优化能力：

- 已验证为零的 `P` 折叠为常量；
- RGB 仅在所有记录颜色一致时折叠为常量，非白色逐记录颜色保持不变；
- `time_begin`、`time_end` 不强制常量值，只使用通用 compact；
- VDB 文件写入继续使用 OpenVDB 自身文件压缩机制。

## 编译

```bash
cd /home/hx/vscode_/openpit_system
./scripts/build_all.sh
ctest --test-dir build --output-on-failure
```

生成：

```text
build/map_update/update_vdb_map
build/map_update/inspect_update_result
```

## 配置

配置文件：[map_update_config.yaml](config/map_update_config.yaml)

```yaml
map:
  map_id: mine_area_001
  version_id: v000001_initial

database:
  root_dir: /home/hx/vdb_database

input:
  added_points_path: /home/hx/update_data/added_points.las
  removed_points_path: /home/hx/update_data/removed_points.las
  format: auto

update:
  update_time_mode: now
  update_time: 0.0
  overwrite_original: true
  backup_before_overwrite: true

policy:
  out_of_range_policy: ignore_and_report
  removed_no_active_latest_policy: ignore_and_report
  added_active_latest_exists_policy: ignore_and_report

compression:
  enable_attribute_compression: true
```

`update_time_mode: manual` 时，`update_time` 必须是正的有限 Unix 时间戳，并且严格大于
metadata 中的 `last_update_time`。

## 执行更新

```bash
./scripts/run_update.sh map_update/config/map_update_config.yaml
```

更新后：

- 覆盖原版本中的受影响 VDB；
- 不新增版本号；
- 不新增 tile；
- 写入 `update_reports/update_<time>.json`；
- 更新 metadata 的 `last_update_time`、`update_count`、`last_update_report` 和 `update_history`；
- 更新 manifest 的 `last_update_time`、`update_count` 和 `update_history`。

## update_report 字段

- `input`：输入点数、非法点、越界点、重复体素、add/remove 交集体素和有效体素统计。
- `tile_queue`：added/removed 队列数量和受影响 tile 数。
- `update_result`：关闭、新增、异常、历史校验、重写文件和失败 tile 统计。
- `history_rule`：历史排序、latest 定义、removed/added 规则以及 add/remove 交集处理规则。
- `p_rule`：记录 `P=(0,0,0)` 约束。
- `attribute_compression`：记录属性压缩状态。
- `overwrite`：记录覆盖与备份策略。
- `timing`：记录 metadata/初始化、点云收集、VDB 更新及写报告前的总耗时。
- `quantitative_analysis`：记录总输入、有效体素、实际变更、忽略数量、
  removed 匹配率、added 接受率以及点云收集和 VDB 更新吞吐率。

## 检查更新结果

```bash
./scripts/inspect_map.sh /home/hx/vdb_database/mine_area_001/versions/v000001_initial
```

检查器验证：

- metadata、manifest 和最后一次 update report 可读；
- manifest 中所有 VDB 存在，且 tiles 目录没有清单之外的 `.vdb`；
- Grid 类型、名称和体素尺寸正确；
- 必需属性存在并可读取；
- VDB 内同一体素的实际记录顺序按 `time_begin` 升序；
- 时间区间合法，最多一条 active，active 必须是最后一条；
- 所有 `P` 为零；
- 最后一次报告启用了属性压缩。

## 当前实验限制

1. removed 读取 x/y/z；added 读取 x/y/z 和可选 RGB。
2. added 缺少 RGB 时写入白色；重复体素的颜色取逐通道平均。
3. 所有历史点的 `P` 固定为 `(0,0,0)`。
4. 更新点必须属于已有 VDB 地图范围。
5. tiled 模式不允许创建新 tile。
6. 更新覆盖原版本，不新增版本号。
7. 同一体素可有多条历史记录，但任意时刻最多一个 active。
8. tiled 模式只按 XY 二维分块，Z 不分块。
9. 每个文件独立安全替换，不提供跨多个 tile 的全局事务回滚。
10. 地图边界扩展应由后续独立的 `MapExpansion` 模块实现。
