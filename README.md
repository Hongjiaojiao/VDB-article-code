# VDB-article-code

面向露天矿点云的 OpenVDB 地图系统，提供初始建图、时序更新、历史查询、车端变化检测、MQTT 通信和桌面可视化功能。

## 模块功能

| 模块 | 功能 |
| --- | --- |
| `initial_vdb_builder` | 读取 LAS、LAZ、PLY、PCD 点云，构建单文件或分块 OpenVDB 地图，保存时间属性、元数据和构建报告。 |
| `map_update` | 根据 added/removed 点云更新地图，保留历史记录，支持多文件批次输入和受影响分块更新。 |
| `vdb_query` | 按全局、XY 范围、分块列表或车辆局部范围查询当前及历史地图，导出 PLY 和查询报告。 |
| `car_detection` | 对比先验地图与车端观测，输出 added/removed 点云；支持 ROS bag 输入和后端更新流程。 |
| `mqtt_transport` | 提供 MQTT 请求响应、文件分片传输及完整性校验。 |
| `backend_comm_exec` | 接收车端数据，调度先验查询和更新任务，按时间窗口汇集多车批次。 |
| `multi_source_fusion` | 可选的多源置信度融合，输出融合后的更新点云与冲突报告，由 `map_update` 写入地图。 |
| `MineScene` | 桌面点云与网格浏览，支持本地 VDB 建图、历史查询及后端状态查看；单独编译。 |
| `scripts` | 提供统一编译、建图、更新、检查和导出入口。 |

标准多车更新由后端将窗口内的多份 added/removed 文件直接交给 `map_update`。需要按来源置信度处理冲突时，再使用 `multi_source_fusion`。

## 环境与编译

以下命令在 Linux/Bash 环境的仓库根目录执行。

核心工程需要 CMake ≥ 3.16、C++17 编译器、OpenVDB、TBB、yaml-cpp、pkg-config、JsonCpp、OpenSSL 和 libmosquitto。点云读写需要 PDAL 及相应格式驱动；ROS bag 工具另需 catkin、nav_msgs、rosbag、roscpp、sensor_msgs、tf2_msgs 和 Eigen3。

```bash
git clone https://github.com/Hongjiaojiao/VDB-article-code.git
cd VDB-article-code
bash scripts/build_all.sh
```

编译结果位于顶层 `build/`。未安装 ROS 依赖时，`run_car_detection_bag` 不会生成。

## 建图、更新与查询

运行前修改各 YAML 配置中的输入文件、数据库根目录、地图 ID、版本 ID 和输出路径。示例配置中的本机路径需替换为实际路径。

### 1. 构建初始地图

配置文件：[initial_vdb_builder/config/init_vdb_config.yaml](initial_vdb_builder/config/init_vdb_config.yaml)。

主要配置项：`map.map_id`、`map.version_id`、`input.pointcloud_path`、`output.root_dir`、`output.storage_mode`、`vdb.voxel_size`、`coordinate.origin_x/y/z`、`tiling.tile_size_x_meter/tile_size_y_meter`。

```bash
bash scripts/build_initial_map.sh initial_vdb_builder/config/init_vdb_config.yaml
```

结果写入 `<output.root_dir>/<map_id>/versions/<version_id>/`，包含 `metadata.json`、`manifest.json`、`build_report.json`，以及 `map_init.vdb` 或 `tiles/*.vdb`。

### 2. 执行地图更新

配置文件：[map_update/config/map_update_config.yaml](map_update/config/map_update_config.yaml)。

设置 `map.map_id`、`map.version_id`、`database.root_dir`、`input.added_points_path` 和 `input.removed_points_path`。多文件输入使用 `input.added_points_paths`、`input.removed_points_paths`。更新时间由 `update.update_time_mode` 和 `update.update_time` 控制。

```bash
bash scripts/run_update.sh map_update/config/map_update_config.yaml
```

更新报告保存在版本目录的 `update_reports/` 下。

### 3. 检查地图

将示例路径替换为实际版本目录：

```bash
bash scripts/inspect_map.sh /path/to/database/map_id/versions/version_id
```

### 4. 查询并导出 PLY

配置文件：[vdb_query/config/vdb_query_config.yaml](vdb_query/config/vdb_query_config.yaml)。

设置地图与数据库路径、`query.type`、`query.time_mode`、`output.path` 和 `report.path`，然后执行：

```bash
bash scripts/export_vdb_to_ply.sh --config vdb_query/config/vdb_query_config.yaml
```

- `query.type`：`global`、`local_xy`、`tile_list` 或 `local_prior_map`。
- `query.time_mode: current_active`：导出当前有效点。
- `query.time_mode: exact_timestamp`：同时设置 `query.query_time_timestamp`，按 `time_begin <= t < time_end` 查询历史点。
- 大规模导出可设置 `output.streaming: true`。

### 5. 可选多源融合

修改示例配置中的输入与输出路径后执行：

```bash
build/multi_source_fusion/generate_source_confidence_metadata --config multi_source_fusion/config/source_metadata_config_example.yaml
build/multi_source_fusion/run_multi_source_fusion --config multi_source_fusion/config/fusion_config_example.yaml
```

将融合输出配置为 `map_update` 的输入，再执行地图更新。

## 车端与后端

先配置并启动 MQTT Broker，再在另一终端启动后端。修改后端配置中的数据库、程序路径及 MQTT 地址，使其与实际环境一致。

```bash
mosquitto -c backend_comm_exec/config/mosquitto.conf
```

```bash
build/backend_comm_exec/backend_server --config backend_comm_exec/config/backend_comm_exec_config.yaml
```

车端自动获取先验、检测并提交更新的示例：

```bash
build/car_detection/run_car_detection_bag \
  --bag /path/to/input.bag \
  --output_dir /path/to/output \
  --mqtt_host 127.0.0.1 --mqtt_port 1883 \
  --map_id mine_area_001 --version_id v000001_initial \
  --backend_auto_update --vehicle_id truck_001
```

点云与位姿话题等参数见 [car_detection 使用说明](car_detection/README.md)；服务配置及传输说明见 [backend_comm_exec 使用说明](backend_comm_exec/README.md)。

## MineScene 桌面端

MineScene 不参与顶层编译，需要 CMake ≥ 3.24、C++20 编译器及 OpenGL、JsonCpp、LASzip 等依赖。平台依赖和运行方式见 [MineScene 使用说明](MineScene/README.md)。

```bash
cmake -S MineScene -B MineScene/build -DCMAKE_BUILD_TYPE=Release
cmake --build MineScene/build -j2
```

在桌面端配置共享的本地 VDB 数据库目录及建图、查询程序路径，即可构建或浏览地图。

## 使用要点

- 建图、变化检测与更新应使用一致的坐标系、体素大小和原点；更新及查询沿用目标版本的元数据。
- removed 点按精确体素身份匹配。生成更新输入时应使用同一地图版本及坐标规则。
- 手动设置的更新时间应晚于目标版本上一次更新时间；更新前保留备份。
- 地图数据和运行输出应放在代码目录之外。

编译后可运行项目自带测试：

```bash
ctest --test-dir build --output-on-failure
```
