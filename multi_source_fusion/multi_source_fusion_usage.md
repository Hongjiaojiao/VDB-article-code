# multi_source_fusion 使用说明

## 1. 构建

```bash
cmake -S . -B build
cmake --build build --target \
  generate_source_confidence_metadata \
  run_multi_source_fusion -j2
```

## 2. 生成单源置信度 metadata

```bash
build/multi_source_fusion/generate_source_confidence_metadata \
  --config multi_source_fusion/config/source_metadata_config_example.yaml
```

输入 observation 只接受 `MSF_OBS_BIN_V2`。置信度配置：

```yaml
confidence:
  lambda_time: 60.0
  lambda_distance: 30.0
  support_cell_size: 0.50
  height_axis: z
  removed_support_aggregation: max
  missing_removed_support_policy: error
  missing_added_observation_policy: error
```

公式：

```text
C_time = exp(-(T_end - t_obs_aligned) / lambda_time)
C_dist = exp(-distance / lambda_distance)
C_point = C_time * C_dist
```

输出 schema 为 `multi_source_fusion_source_metadata_v2`。removed 必须有 B 侧实际观测支撑；`missing_removed_support_policy` 只允许 `error` 或 `exclude`。

## 3. 执行多源融合

```bash
build/multi_source_fusion/run_multi_source_fusion \
  --config multi_source_fusion/config/fusion_config_example.yaml
```

唯一正式融合配置：

```yaml
fusion_params:
  confidence_mode: time_distance
  tau_source_evidence: 0.10
  tau_add: 0.50
  tau_remove: 0.65
  tau_conflict: 0.20
  isolated_neighbor_threshold: 2
  isolated_noise_policy: mark_only
  missing_removed_support_policy: error
  report_mode: summary
```

要求 `tau_remove > tau_add`。旧 `theta_conflict`、`consistency_bonus`、`remove_confidence_filter`、`lambda_d` 和最低置信度字段会被拒绝。

每个来源方向先取最大有效置信度并应用 `tau_source_evidence`；同一来源同一 voxel 的有效 add/remove 双向剔除。跨来源使用：

```text
S = 1 - product(1 - C_source)
```

判决为 `fused_added`、`fused_removed`、`conflict` 或 `insufficient_evidence`。后两类不进入更新 PCD。

## 4. 报告检查

`fusion_report.json` schema 为 `multi_source_fusion_report_v2`。至少检查：

```text
fusion_method.algorithm = paper_3_3_2
source_internal_conflict_source_voxels
fused_added_voxels
fused_removed_voxels
conflict_voxels
insufficient_evidence_voxels
decision_accounting.unaccounted_voxels = 0
```

闭合：

```text
total_evidence_voxels
= fused_added_voxels + fused_removed_voxels
 + conflict_voxels + insufficient_evidence_voxels
```

输出 PCD 和 report 采用原子发布；任何一个目标发布失败都会回滚已替换文件。

## 5. 测试

```bash
cmake --build build --target test_multi_source_fusion -j2
ctest --test-dir build --output-on-failure
```
