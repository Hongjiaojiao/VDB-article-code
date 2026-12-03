# vdb_query 查询筛选模块

`vdb_query` 是当前露天矿 OpenVDB 地图系统的只读查询筛选模块。它读取已有 VDB 地图版本，根据配置筛选点，输出 binary PLY 和 `query_report.json`。

## 模块边界

本模块负责：

- 读取 `metadata.json` 和 `manifest.json`；
- 复用 `CoordinateTransform`、`TilePartitioner2D` 和已有 VDB Schema；
- 按查询类型规划要读取的 VDB 文件或 tile；
- 使用 OpenVDB PointDataGrid 原生遍历读取点；
- 读取 `time_begin` / `time_end` 属性并执行时间筛选；
- 执行 `global`、`local_xy`、`tile_list`、`local_prior_map` 查询；
- 输出包含 `float x/y/z` 与 `uchar red/green/blue` 的 binary little-endian PLY；
- 输出带定量统计和耗时的 `query_report.json`；
- 预留 HeightGrid 输入接口。

本模块不负责：

- 不修改 VDB；
- 不更新 metadata 或 manifest；
- 不创建 tile；
- 不执行 map_update；
- 不构建 HeightGrid；
- 不构建 Mesh；
- 不实现 ROS；
- 不实现桌面端、车端或后端通信。

## 与已有模块关系

`vdb_query` 直接复用已有模块：

- `initial_vdb_builder::CoordinateTransform`
- `initial_vdb_builder::TilePartitioner2D`
- `TileKey2D` / `TileKey2DHash`
- `map_update::MetadataReader`
- `map_update::ManifestReader`
- `map_update::MapMetadata`
- `map_update::MapManifest`

查询模块不重新配置 `voxel_size`、`origin`、`tile_size` 或 `grid_name`。这些信息全部从被查询版本的 `metadata.json` 和 `manifest.json` 读取。

## 为什么不使用 VDBPointRecord

`VDBPointRecord` 适合 `map_update`，因为更新需要关闭历史记录、追加记录、排序并重建 PointDataGrid。

`vdb_query` 只读不改，因此主流程采用：

```text
OpenVDB PointDataGrid 原生遍历
-> 原生属性读取 time_begin/time_end
-> 时间筛选
-> 空间筛选
-> voxelToWorld
-> 输出 PLY
```

报告中固定写入：

```json
"native_query": {
  "use_vdb_point_record": false,
  "method": "openvdb_pointdatagrid_native_traversal"
}
```

## 查询类型

### global

读取整张地图。

- `tiled`：读取 manifest 中全部 tile；
- `single`：读取 `map_init.vdb`。

### local_xy

按世界坐标 XY 包围盒查询。

流程：

```text
world XY bounds
-> CoordinateTransform::worldToVoxel
-> TilePartitioner2D 粗筛 tile
-> 点级 XY 精筛
-> 输出
```

### tile_list

按 tile key 查询。仅 `tiled` 模式有效。

不存在的 tile key 会被忽略，并计入：

```json
tile_selection.invalid_tile_keys
```

### local_prior_map

局部先验地图查询，用车辆中心点和半径生成圆形范围。

支持：

- `center_source: manual`
- `center_source: pose_json`

默认半径：

```yaml
radius_meter: 100.0
```

当前模块不从 ROS 获取车辆位置。后续通信模块应把车辆位姿写入配置或 pose JSON 后调用本工具。

## 时间筛选

### current_active

当前有效点：

```text
time_end = +infinity
```

不要把查询时间设为 `+inf` 后再判断 `time_begin <= t < time_end`，因为 `+inf < +inf` 不成立。

### exact_timestamp

指定历史时刻：

```text
time_begin <= query_time_timestamp < time_end
```

当前测试阶段只接收 double 类型 Unix 时间戳，不解析中文年月日时分。

### change_window_added / change_window_removed

给定 `window_start_timestamp < window_end_timestamp`，按同一体素的 interval records
直接判断两个端点的活跃状态：

```text
change_window_added:   inactive(start) and active(end)
change_window_removed: active(start) and inactive(end)
```

这两个模式返回窗口净变化，不返回窗口内曾变化但最终恢复原状态的体素。配置示例：

```yaml
query:
  type: global_map
  time_mode: change_window_removed
  window_start_timestamp: 1787000000.0
  window_end_timestamp: 1787000010.0
```

## 配置示例

```yaml
map:
  map_id: mine_area_001
  version_id: v000001_initial

database:
  root_dir: /home/hx/vdb_database

query:
  type: local_prior_map
  time_mode: current_active
  query_time_timestamp: 0.0

local_prior_map:
  center_source: manual
  center_x: -4050.0
  center_y: -4050.0
  center_z: 1035.0
  frame_id: map
  radius_meter: 100.0

output:
  format: binary_ply
  path: /home/hx/vdb_database/vdb_query_outputs/local_prior_map.ply
  # 小范围查询可用 false；全局或超大结果导出建议 true。
  streaming: true

report:
  path: /home/hx/vdb_database/vdb_query_outputs/query_report.json
```

## 执行

从工程根目录：

```bash
./scripts/build_all.sh
./scripts/export_vdb_to_ply.sh --config vdb_query/config/vdb_query_config.yaml
```

或者直接调用：

```bash
build/vdb_query/query_vdb_map --config vdb_query/config/vdb_query_config.yaml
```

## 输出

PLY 格式：

```text
ply
format binary_little_endian 1.0
element vertex <N>
property float x
property float y
property float z
property uchar red
property uchar green
property uchar blue
end_header
```

输出：

- `x` / `y` / `z`
- `red` / `green` / `blue`

不输出内部历史字段：

- `time_begin`
- `time_end`
- `voxel_coord`

内存结果也不再重复保存可由 metadata 坐标契约反算的 `voxel_coord`，从而降低非流式查询的结果内存占用。PLY 输出使用 `float x/y/z + uchar RGB`。

## 输出模式

### buffered

配置：

```yaml
output:
  streaming: false
```

流程：

```text
扫描 VDB
-> 筛选出的点全部保存在内存 vector<QueryResultPoint>
-> 一次性写 binary PLY
```

适合：

- 小范围 `local_xy`；
- 小半径 `local_prior_map`；
- 输出点数量较少、需要后续 HeightGrid 直接复用内存点集的场景。

### streaming single-pass

配置：

```yaml
output:
  streaming: true
```

流程：

```text
写入预留 vertex 数量字段的 PLY header
-> 单遍扫描 VDB：按 leaf/batch 边筛选边写 PLY
-> 结束时回填准确 vertex 数量
```

作用：

- 输出点不再全量驻留内存；
- `peak_buffer_points` 从“输出点总量级”降为“单个 leaf/batch 级”；
- 适合全局地图、多个 tile 合并、上千万或上亿点级导出。

代价：

- PLY 输出必须是可 seek 的普通文件，结束时需要回填 header；
- 当前系统不在查询后端构建 HeightGrid；桌面端从已加载的 PLY 点云直接构建 Mesh。

## query_report.json

报告使用 `schema_version: vdb_query_report_v2`。旧 `point_statistics` 不再输出。

报告包含：

- `query_target`：`map_id`、`version_id`、`metadata_path`、`manifest_path` 和从 metadata 读取的 `metadata_last_update_time`；
- `resolved_time_state`：查询时间模式、请求时间、解析时间和时间筛选规则；
- 查询类型和时间模式；
- 查询范围；
- `local_prior_map` 的车辆位置信息；
- tile 选择统计；
- `candidate_statistics` 空间候选与时间有效性闭合统计；
- 输出文件信息；
- HeightGrid 预留接口；
- OpenVDB 原生查询方式；
- 分阶段耗时；
- `overall_query_seconds`。

`resolved_time_state` 的规则：

```json
{
  "query_time_mode": "current_active",
  "requested_timestamp": null,
  "resolved_timestamp": null,
  "active_rule": "time_end_is_positive_infinity",
  "historical_rule": "time_begin_lte_t_and_t_lt_time_end"
}
```

- `current_active` 不会把 `metadata_last_update_time` 当成严格查询时刻；
- `exact_timestamp` 会把 `requested_timestamp` 和 `resolved_timestamp` 都写为配置中的实际 double 时间戳。

流式模式下还会重点记录：

- `output.streaming`
- `candidate_statistics.peak_buffer_points`
- `timing.count_pass_seconds`
- `timing.streaming_write_pass_seconds`

其中：

- `candidate_statistics.spatial_candidate_records = time_tested_records`，且 `output_points = time_valid_records`；
- `timing.count_pass_seconds` 为兼容旧报告保留，单遍流式导出固定为 `0`；
- `timing.streaming_write_pass_seconds` 是单遍扫描加写 PLY 的总耗时；
- `timing.binary_ply_write_seconds` 在普通缓存模式下表示一次性写 PLY 的耗时；在流式模式下表示 PLY header、逐点写出、回填点数和 close 的近似写盘耗时，不包含扫描中的时间筛选和空间筛选。

注意：`timing` 中部分字段是包含关系，不应简单相加。例如 `native_traversal_seconds` 已包含 leaf 遍历过程，`spatial_candidate_seconds`、`time_filter_seconds`、`result_collect_seconds` 是其中的子阶段统计。

## HeightGrid / Mesh 边界

`vdb_query` 只负责导出点云，不在后端构建 HeightGrid 或 Mesh。桌面端直接使用已加载的查询点云构建地表 Mesh，避免再次查询 VDB。

当 `output.streaming: true` 时，查询结果不会保留全量内存点集，报告中会写：

```json
"heightgrid_interface": {
  "status": "not_available_in_query_output",
  "input_source": "binary_ply_output",
  "contains_voxel_coord": false
}
```

`heightgrid_interface` 仅作为旧报告兼容信息保留；当前系统不再提供无实际构建能力的 HeightGrid 占位类。

## 测试

```bash
./scripts/build_all.sh
ctest --test-dir build --output-on-failure
```
