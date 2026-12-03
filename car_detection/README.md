# car_detection

`car_detection` 是车端地形变化检测模块。检测算法只输出地图坐标系中的真实
`added_points`、`removed_points` 和证据元数据；VDB 查询、体素化、冲突处理与地图
写入仍由后端模块负责，不经过 `sfm_mapping`。

## 后端连接

`BackendMapClient` 提供以下能力：

- 提交 `local_prior_map` 查询并轮询异步任务；
- 下载 prior PLY、查询报告和目标版本 metadata 快照；
- 通过 MQTT QoS 1 分片上传 `car_detection` 生成的 PCD；
- 读取后端权威的当前更新窗口及 `base_update_count`；
- 使用 `vehicle_id + batch_id` 向该窗口提交一次变化批次；
- 等待 receipt 进入 `committed`，再下载更新报告与 metadata 快照。

`run_car_backend_cycle` 用于验证或编排一个车端批次。例如，先获取当前先验，再将
已有检测输出提交给后端：

```bash
./build/car_detection/run_car_backend_cycle \
  --mqtt_host 127.0.0.1 --mqtt_port 1883 \
  --map_id mine_001 \
  --version_id v000001_initial \
  --vehicle_id truck_001 \
  --batch_id batch_000042 \
  --center_x 100.0 --center_y 200.0 --center_z 0.0 \
  --radius 130 \
  --added_points /path/to/added_points.pcd \
  --removed_points /path/to/removed_points.pcd \
  --output_dir /path/to/backend_cycle
```

输出目录包含：

```text
prior_map.ply
metadata.json
query_report.json
update_report.json
metadata_after_update.json
```

进程会显示后端当前采用的窗口 ID 和分钟数。检测文件若不是从窗口起点开始累计，
应通过 `--observation_start` 和 `--observation_end` 传入实际 Unix 时间戳。

进程只在窗口 receipt 状态为 `committed` 后输出“detector may ACK batch”。调用方此时
才可以执行 `acknowledgeBatch(batch_id, true)`，随后应再次请求 `current_active`
先验并用它重新初始化 `TerrainChangeFrontEnd`。

`run_car_detection_bag` 也可以让检测导出周期直接跟随后端当前设置：

```bash
./build/car_detection/run_car_detection_bag \
  --prior_ply /path/to/prior.ply \
  --bag /path/to/input.bag \
  --output_dir /path/to/output \
  --mqtt_host 127.0.0.1 --mqtt_port 1883 \
  --sync_backend_window
```

启用后，程序根据 prior 对应的 `map_id/version_id` 查询后端窗口，将
`export_interval_s` 设置为后端返回的分钟数。显式 `--export_interval` 仍可用于不接
后端的离线实验。

需要完整执行“首次获取先验 -> 检测 -> 上传 -> 窗口更新 -> ACK -> 刷新先验”时，
使用自动模式。此时无需手工准备或传入 `--prior_ply`：

```bash
./build/car_detection/run_car_detection_bag \
  --bag /path/to/input.bag \
  --output_dir /path/to/output \
  --mqtt_host 127.0.0.1 --mqtt_port 1883 \
  --map_id mine_001 \
  --version_id v000001_initial \
  --backend_auto_update \
  --vehicle_id truck_001
```

程序先读取 bag 里处理时间段的车辆轨迹，以首个位姿为查询中心，并按轨迹覆盖范围、
检测半径和先验裁剪余量计算查询半径；然后从后端下载 `current_active` 先验及其版本
metadata。首次先验保存在：

```text
<output_dir>/backend_initial_prior/prior_map.ply
<output_dir>/backend_initial_prior/metadata.json
<output_dir>/backend_initial_prior/query_report.json
```

下载的 metadata 必须与命令行指定的 `map_id/version_id` 一致，否则程序停止，避免在
错误地图版本上检测或更新。后端查询半径上限也适用于自动计算出的轨迹覆盖半径；若
单个 bag 的轨迹过长，应缩短单次处理区间或提高后端允许的查询半径。

自动模式隐含启用 `--sync_backend_window`。默认在后端窗口结束前 30 秒导出批次，
为 PCD 写盘和上传留出时间；可用 `--backend_upload_lead <秒>` 调整。每个批次会：

1. 写入 `<output_dir>/backend_batches/<window_id>/batch_<id>/`；
2. 分别上传非空的 added/removed PCD，并携带该 `window_id` 提交；
3. 等待 receipt 进入 `committed` 后才调用检测器 ACK；
4. 查询并加载新的 `current_active` 局部先验；
5. 读取下一个后端窗口，窗口尺度发生变化时同步修改下一批导出周期。

MQTT 上传和提交会在原进程中有限重试。更新未提交成功时不会 ACK，批次 PCD 和
`backend_state.json` 会保留。静态 bag 的时间戳会按检测时长映射到当前后端窗口；
处理到窗口边界时程序会等待后端提交完成，因此多窗口 bag 按真实后端窗口节奏推进。

## 当前边界

- `run_car_detection_bag` 的检测算法和参数未被网络代码修改。
- `run_car_backend_cycle` 仍保留为单批次通信诊断工具；当前自动联调链路使用
  `run_car_detection_bag --backend_auto_update`。真实车载在线 ROS 数据接入仍需把同一
  批次提交逻辑接到在线节点，而不是把 bag 工具直接当作常驻生产进程。
- 后端会持久化并恢复尚未完成的窗口和 receipt。
