# multi_source_fusion

C++ implementation of the multi-source voxel change fusion preprocessing layer.

The module does not change `initial_vdb_builder`, `vdb_query`, `map_update`, or
the VDB schema. It writes ordinary `FIELDS x y z` PCD files for `map_update`.

## Tools

```bash
build/sfm_mapping/export_observations_from_bag --config sfm_mapping/config/sfm_mapping.yaml --target_metadata /path/to/target/metadata.json --output /tmp/source/observations.bin
build/multi_source_fusion/generate_source_confidence_metadata --config multi_source_fusion/config/source_metadata_config_example.yaml
build/multi_source_fusion/run_multi_source_fusion --config multi_source_fusion/config/fusion_config_example.yaml
```

`generate_source_confidence_metadata` reads pre-aggregated observation `.bin`
instead of ROS bag files directly. Observation JSON/JSONL is no longer supported.
New `.bin` exports use `MSF_OBS_BIN_V2`, which stores the target VDB voxel key beside the
raw world observation point. `export_observations_from_bag` lives in
`sfm_mapping` because it depends on ROS bag, PointCloud2 and odometry
interpolation. The C++ metadata builder then constructs source metadata using
streaming voxel/support-cell aggregation.
When `time_alignment` is configured, source metadata generation maps raw
observation seconds onto one global fusion-task timeline with source-level
offsets only (`scale=1.0`). The record field `t_obs` is the aligned time and
equals `t_obs_aligned`; raw bag time is kept as `t_obs_raw`.

## Source Layout

- `src/Config.cpp`: YAML config loading and policy validation.
- `src/MultiSourceFusion.cpp`: public model helpers, coordinate contract and JSON file wrappers.
- `src/PcdIO.cpp`: PCD x/y/z read/write and voxel-key validation.
- `src/SourceConfidenceBuilder.cpp`: single-source confidence metadata generation.
- `src/FusionEngine.cpp`: multi-source evidence loading, scoring and decision logic.
- `src/AtomicOutputPublisher.cpp`: staged output writing and rollback-aware publishing.
- `include/multi_source_fusion/internal/Utils.h`: shared internal helpers.

## Fusion Semantics

- PCD/metadata validation uses full voxel-key multiset comparison and rejects
  duplicate PCD voxels.
- Fusion outputs are staged in a temporary directory and published only after
  all configured outputs have been written successfully.
- Source metadata generation keeps bounded aggregation state: best observation
  per voxel and max observation per support cell.
- Removed confidence uses restore notebook cell-level evidence when
  `summary.removed_evidence_cells_path` is present. For neighbor-supported
  remove cells, it follows `support_radius` / `b_support_neighbor_cells` and
  records non-zero `ok` confidence with `confidence_source=b_support_neighbor_cell`;
  no neighbor confidence decay is applied.
- `time_reference` is validated against every source metadata file.
- Time and distance confidence use exponential decay without minimum clamps.
- Evidence is reduced to one maximum per source/direction, then source-internal
  add/remove conflicts are excluded from both directions.
- Cross-source evidence uses probabilistic OR. Decisions are fused added,
  fused removed, conflict, or insufficient evidence.
- Missing removed support is either an error or excluded; no synthetic minimum
  confidence is generated.
- Reports use `multi_source_fusion_report_v2` and close over all four decisions.

Legacy bonus, adaptive remove quantile, and minimum-confidence configuration
fields are rejected. See `multi_source_fusion_usage.md` for the current YAML.
