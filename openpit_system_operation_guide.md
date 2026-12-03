# openpit_system 操作流程说明

本文档用于说明 `/home/hx/vscode_/openpit_system` 工程的常用编译、测试、初始 VDB 构建、地图更新、地图检查和 VDB 导出 PLY 流程。

---

## 1. 进入工程目录

```bash
cd /home/hx/vscode_/openpit_system
```

---

## 2. 编译全部模块

第一次运行、代码改动后，或者 `build/` 被清理后，都先执行：

```bash
./scripts/build_all.sh
```

编译完成后会生成以下程序：

```text
build/initial_vdb_builder/build_initial_vdb
build/initial_vdb_builder/inspect_vdb
build/map_update/update_vdb_map
build/map_update/inspect_update_result
build/vdb_query/query_vdb_map
build/multi_source_fusion/generate_source_confidence_metadata
build/multi_source_fusion/run_multi_source_fusion
```

如果编译速度较慢，可以修改：

```text
scripts/build_all.sh
```

将最后一行中的并行编译数量调小或调大：

```bash
cmake --build "${ROOT_DIR}/build" -j2
```

如果机器资源足够，可以改成：

```bash
cmake --build "${ROOT_DIR}/build" -j4
```

---

## 3. 运行自动测试

编译完成后执行：

```bash
ctest --test-dir build --output-on-failure
```

正常情况下应看到类似结果：

```text
100% tests passed
```

### 3.1 只运行地图更新相关测试

```bash
ctest --test-dir build -R update --output-on-failure
```

### 3.2 只运行某个指定测试

例如只运行 `test_removed_only_fast_path`：

```bash
ctest --test-dir build -R test_removed_only_fast_path --output-on-failure
```

---

## 4. 构建初始 VDB 地图

使用脚本：

```bash
./scripts/build_initial_map.sh initial_vdb_builder/config/init_vdb_config.yaml
```

或：

```bash
./scripts/build_initial_map.sh initial_vdb_builder/config/init_vdb_config.yaml
```

初始 VDB 构建配置文件位于：

```text
initial_vdb_builder/config/*.yaml
```

---

### 4.1 重点配置项

```yaml
map:
  map_id: mine02_avia_mapping_optimized
  version_id: v000001_initial

input:
  input_file: /path/to/your/input.ply
  format: auto

storage:
  storage_mode: tiled   # tiled 分块；single 不分块
  voxel_size: 0.05      # 5cm
  origin: [0, 0, 0]
  tile_size: [100, 100]

output:
  output_dir: /home/hx/vdb_database/<map_id>/versions/<version_id>
```

---

### 4.2 storage_mode 选择建议

大点云建议使用分块模式：

```yaml
storage_mode: tiled
```

小点云或临时测试可以使用单文件模式：

```yaml
storage_mode: single
```

---

## 5. 执行地图更新

使用脚本：

```bash
./scripts/run_update.sh map_update/config/mine02_avia_mapping_update_conig/mine02_accumulation_test_update.yaml
```

地图更新配置文件位于：

```text
map_update/config/*.yaml
```

---

### 5.1 重点配置项

```yaml
map:
  map_id: mine02_avia_mapping_optimized
  version_id: v000001_initial

database:
  root_dir: /home/hx/vdb_database

input:
  added_points_path: /path/to/added_points.pcd
  removed_points_path: /path/to/removed_points.pcd
  format: auto

update:
  update_time_mode: now      # 自动使用当前时间
  update_time: 0.0
  overwrite_original: true
  backup_before_overwrite: true
```

---

### 5.2 手动指定更新时间

如果需要手动指定更新时间：

```yaml
update:
  update_time_mode: manual
  update_time: 1783000000.0
```

注意：

```text
update_time 必须大于上一次更新的 last_update_time
```

否则可能导致时间线不合法，影响历史查询和当前有效点筛选。

---

### 5.3 更新报告位置

更新完成后，报告会输出到：

```text
/home/hx/vdb_database/<map_id>/versions/<version_id>/update_reports/update_<time>.json
```

重点查看报告中的以下字段：

```json
"update_result"
"timing"
"quantitative_analysis"
```

其中：

- `update_result`：查看新增点、删除点、匹配失败点、实际更新结果等；
- `timing`：查看各阶段耗时；
- `quantitative_analysis`：查看更新前后数量变化和统计结果。

---

## 6. 检查地图是否正常

更新完成后执行：

```bash
./scripts/inspect_map.sh /home/hx/vdb_database/mine02_avia_mapping_optimized/versions/v000001_initial
```

正常情况下应看到：

```text
passed: yes
```

注意：

```text
inspect_map.sh 会扫描整个地图，数据量较大时会比较慢。
```

---

## 7. 导出 VDB 为 PLY 检查效果

导出当前有效点，即：

```text
time_end = +infinity
```

示例命令：

```bash
./scripts/export_vdb_to_ply.sh --config vdb_query/config/vdb_query_config.yaml
```

输出目录由配置文件中的 `output.path` 和 `report.path` 决定，例如：

```text
/home/hx/vdb_database/vdb_query_outputs/
```

执行后会生成：

```text
check_active.ply
check_active_query_report.json
```

---

### 7.1 输出模式：普通缓存与流式导出

`vdb_query` 支持两种 PLY 输出模式，由配置文件中的 `output.streaming` 控制。

#### 普通缓存模式

```yaml
output:
  format: binary_ply
  path: /home/hx/vdb_database/vdb_query_outputs/query_result.ply
  streaming: false
```

特点：

- 查询结果会先保存在内存中的 `vector<QueryResultPoint>`；
- 然后一次性写出 binary PLY；
- 适合 `local_xy`、`local_prior_map`、少量 tile 等小范围查询；
- 后续 HeightGrid / Mesh 若需要复用内存中的 `voxel_coord`，应使用该模式。

#### 单遍扫描流式模式

```yaml
output:
  format: binary_ply
  path: /home/hx/vdb_database/vdb_query_outputs/query_result.ply
  streaming: true
```

流程：

```text
写入预留 vertex 数量字段的 PLY header
-> 单遍扫描 VDB：按 OpenVDB leaf/batch 边筛选边写 PLY
-> 结束时回填准确 vertex 数量
```

特点：

- 适合 `global`、多 tile、上千万或上亿点级导出；
- 内存峰值从“全部输出点数量级”降低到“单个 leaf/batch 数量级”；
- 不保留全部输出点，也不再为 PLY header 重复扫描 VDB；
- 输出 PLY 包含 `float x/y/z` 与 `uchar red/green/blue`，不包含内部 `voxel_coord`。

流式模式下，`query_report.json` 中重点查看：

```json
"output": {
  "streaming": true
},
"candidate_statistics": {
  "peak_buffer_points": 12345
},
"timing": {
  "count_pass_seconds": 0.0,
  "streaming_write_pass_seconds": 4.56
}
```

其中：

- `peak_buffer_points` 越接近单个 leaf/batch 点数，说明内存优化生效；
- `count_pass_seconds` 为旧报告兼容字段，单遍流式模式固定为 `0`；
- `streaming_write_pass_seconds` 是单遍扫描加写 PLY 的耗时。

注意：流式模式不会保留全量内存点集，报告中会写：

```json
"heightgrid_interface": {
  "status": "not_available_in_streaming_output",
  "input_source": "binary_ply_output",
  "contains_voxel_coord": false
}
```

如果后续模块需要直接使用 `voxel_coord`，不要使用流式模式，或需要另行实现专用流式 HeightGrid 接口。

---

### 7.2 临时测试时输出到 `/tmp`

如果只是临时测试，建议输出到 `/tmp`，避免污染正式数据库目录：

```yaml
output:
  path: /tmp/vdb_query/check_active.ply
  streaming: false
report:
  path: /tmp/vdb_query/check_active_query_report.json
```

---

## 8. 按历史时间导出地图

如果要导出某个历史时刻 `t` 的地图：

```bash
./scripts/export_vdb_to_ply.sh --config vdb_query/config/vdb_query_config.yaml
```

历史时刻在配置中设置：

```yaml
query:
  time_mode: exact_timestamp
  query_time_timestamp: 1782529591.897658
```

历史查询筛选规则为：

```text
time_begin <= query_time < time_end
```

也就是说：

- 查询时间大于等于点的 `time_begin`；
- 查询时间小于点的 `time_end`；
- 若 `time_end = +infinity`，表示该点在当前时刻仍然有效。

---

## 9. 推荐完整日常流程

日常调试或正式更新时，可以按以下顺序执行：

```bash
cd /home/hx/vscode_/openpit_system

./scripts/build_all.sh

ctest --test-dir build --output-on-failure

./scripts/run_update.sh map_update/config/mine02_avia_mapping_update_conig/mine02_accumulation_test_update.yaml

./scripts/inspect_map.sh /home/hx/vdb_database/mine02_avia_mapping_optimized/versions/v000001_initial

./scripts/export_vdb_to_ply.sh --config vdb_query/config/vdb_query_config.yaml
```

标准多车时间窗口由后端把每辆车的一批 added / removed 文件直接汇集给
`map_update`，不进行点云预融合。只有明确需要按来源置信度处理冲突时，才执行可选融合：

```bash
build/multi_source_fusion/generate_source_confidence_metadata --config multi_source_fusion/config/source_metadata_config_example.yaml
build/multi_source_fusion/run_multi_source_fusion --config multi_source_fusion/config/fusion_config_example.yaml
./scripts/run_update.sh <fused_map_update_config.yaml>
```

`multi_source_fusion` 不在标准多车更新链路中，也不直接写 VDB；启用时只输出融合更新点云和 `fusion_report.json`。

---

## 10. 最容易改错的地方

地图更新时，最容易出错的是以下配置项：

```yaml
map:
  map_id: ...
  version_id: ...

database:
  root_dir: ...

input:
  added_points_path: ...
  removed_points_path: ...
```

需要重点确认：

1. `map_id` 是否和初始 VDB 构建时一致；
2. `version_id` 是否指向正确版本；
3. `root_dir` 是否为真实 VDB 数据库根目录；
4. `added_points_path` 是否指向新增点云；
5. `removed_points_path` 是否指向删除点云；
6. added / removed 点云是否和初始 VDB 使用同一套坐标规则；
7. `update_time` 是否大于上一次更新的 `last_update_time`；
8. 变动检测 `summary.json` 中的 `filled_b_coverage_cells`、
   `safe_b_detection_cells` 是否合理，并查看 `bev_b_coverage_domain.png`，确认仅 B
   点云二维凸外包络被向内收缩，爆堆内部孔洞没有形成额外排除带。图中灰色为填充后的
   B 外包络，蓝色为实际检测区域，橙色为被排除的外边界保护带；橙色如果出现在爆堆
   内部，说明 B 外轮廓提取或闭合参数异常；
9. 如果后续需要多源融合或审计 remove 来源，确认 `summary.json` 中的
   `removed_evidence_cells_path` 指向 `removed_evidence_cells.jsonl`，且
   `removed_evidence_schema` 为 `restore_removed_cell_evidence_v1`。该文件是 cell 级
   remove 证据 metadata，不是 `map_update` 直接输入；
10. 如果希望 A 图内部空洞由 B 图补齐，检查 `summary.json` 中的
    `a_enclosed_hole_fill_cells`。该值表示 A 的 BEV 占据格包络住的空洞中，B 图实际有点
    并被直接加入 `added_points.pcd` 的 cell 数；该逻辑只判断 A 是否包络、B 是否有点；
11. 如果空洞中 A 图只残留少量点或 A/B 点数比例明显偏低，检查
    `a_weak_hole_fill_cells` 和 `a_weak_hole_removed_points`。该逻辑只在 B safe domain 内
    生效，要求四向 A 支撑和高度连续性成立；通过后会把对应 B 点加入 add，同时把同 cell
    的 A 残点加入 remove。

当雷达 range 或采集覆盖范围变化时，优先检查第 8 项。`B_COVERAGE_GUARD_METER`
用于屏蔽 B 图最外圈的不可靠边界，适用于 60m 和 120m 等不同 range；它不负责修复
爆堆内部的真实漏检，内部漏删或浮空残渣仍需回到变动检测阈值和支撑面参数排查。

---

## 11. 坐标规则注意事项

更新点云必须和初始 VDB 使用同一套坐标规则。

如果初始 VDB 构建时使用的坐标、体素大小、origin 或分块规则，与 added / removed 点云不一致，会导致：

```text
removed 点大量匹配不上
```

常见表现包括：

- 删除点找不到对应体素；
- 更新报告中 removed failed / unmatched 数量异常偏高；
- 导出当前有效点后，旧点没有被正确删除；
- 局部区域出现重复点或错位点。

因此，构建初始地图、生成 added / removed 点云、执行更新时，应保持以下规则一致：

```yaml
voxel_size: 0.05
origin: [0, 0, 0]
storage_mode: tiled 或 single
tile_size: [100, 100]
```

尤其要注意 `removed_points_path` 中的点，应尽量来自同一套 VDB 导出或相同体素规则下的点云结果。

---

## 12. 常用命令速查

### 编译

```bash
./scripts/build_all.sh
```

### 运行全部测试

```bash
ctest --test-dir build --output-on-failure
```

### 运行地图更新测试

```bash
ctest --test-dir build -R update --output-on-failure
```

### 构建初始地图

```bash
./scripts/build_initial_map.sh initial_vdb_builder/config/init_vdb_config.yaml
```

### 执行地图更新

```bash
./scripts/run_update.sh map_update/config/mine02_avia_mapping_update_conig/mine02_accumulation_test_update.yaml
```

### 检查地图

```bash
./scripts/inspect_map.sh /home/hx/vdb_database/mine02_avia_mapping_optimized/versions/v000001_initial
```

### 导出当前有效点

```bash
./scripts/export_vdb_to_ply.sh --config vdb_query/config/vdb_query_config.yaml
```

### 导出历史时刻地图

```bash
./scripts/export_vdb_to_ply.sh --config vdb_query/config/vdb_query_config.yaml
```

---

## 13. 建议检查顺序

如果更新结果异常，建议按以下顺序排查：

1. 检查工程是否重新编译；
2. 检查自动测试是否通过；
3. 检查更新配置中的 `map_id/version_id/root_dir`；
4. 检查 added / removed 点云路径是否正确；
5. 检查 added / removed 点云是否和初始 VDB 坐标规则一致；
6. 检查 `update_time` 是否大于 `last_update_time`；
7. 查看更新报告中的 `update_result`；
8. 查看更新报告中的 `quantitative_analysis`；
9. 使用 `inspect_map.sh` 检查地图完整性；
10. 大范围或全局导出时，检查 `vdb_query` 配置是否已开启 `output.streaming: true`；
11. 导出 PLY 到 CloudCompare 或其他点云软件中可视化检查。

---

## 14. 总结

完整流程可以概括为：

```text
进入工程目录
  ↓
编译全部模块
  ↓
运行自动测试
  ↓
构建或确认初始 VDB 地图
  ↓
执行地图更新
  ↓
检查更新后地图
  ↓
导出当前或历史时刻 PLY
  ↓
可视化检查点云效果
```

核心注意点：

```text
初始 VDB、added 点云、removed 点云、更新配置必须使用同一套坐标和体素规则。
```
