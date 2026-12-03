# backend_comm_exec

`backend_comm_exec` 是车端与 VDB 后端之间的 MQTT 编排服务。MineScene 桌面端不经过
本服务传输点云，而是与后端共用本地 VDB 数据库。

当前 MQTT 链路支持：

- 获取后端权威的 10–60 分钟更新窗口；
- 请求并下载车端局部先验地图；
- 上传 `added/removed` PCD；
- 每辆车在一个窗口内提交至多一个变化批次；
- 查询 receipt，等待窗口中的一次 `map_update` 完成；
- 更新完成后重新下载 `current_active` 先验。

后端不会预先融合多辆车的点云。窗口关闭时，它将窗口内各车辆成功上传的多份
`added/removed` 路径一次性交给 `map_update`。

## MQTT 传输

控制消息采用 JSON、QoS 1，请求与响应主题为：

```text
openpit/v1/requests/<client_id>/<request_id>
openpit/v1/responses/<client_id>/<request_id>
```

点云和查询结果使用同一请求/响应通道分片传输。默认分片为 512 KiB：KB 级文件只有
一个分片，较大文件自动拆分。接收端验证连续分片编号、声明文件大小和 SHA-256。
`upload.max_file_size_bytes` 默认 256 MiB，只是异常保护，可按部署需要调整；100 MB
不是协议硬限制。

QoS 1 可能重复投递，因此后端按请求主题缓存响应，重复请求不会重复写入文件。

## 本地状态与每日更新日志

后端运行时每 2 秒原子刷新：

```text
<task_root>/status/current.json
```

该文件汇总服务状态、点云接收计数、最近窗口、车辆批次、add/remove 文件数和更新任务
状态。MineScene 的“后端状态”栏直接读取此文件，不通过网络访问后端。

窗口创建、文件接收完成、车辆批次接收、更新排队、开始、成功、失败及服务启停事件按
本地日期追加到：

```text
<task_root>/update_logs/YYYY-MM-DD.jsonl
```

默认 `task_root` 为 `/home/hx/vdb_database/backend_comm_exec`。每行是一个独立 JSON
事件，便于按天归档和故障追踪。

## 依赖和启动

Ubuntu/Debian：

```bash
sudo apt install mosquitto mosquitto-clients libmosquitto-dev
```

开发环境可使用仓库提供的 Broker 配置：

```bash
mosquitto -c backend_comm_exec/config/mosquitto.conf
./scripts/build_all.sh
./build/backend_comm_exec/backend_server \
  --config backend_comm_exec/config/backend_comm_exec_config.yaml
```

默认配置连接 `127.0.0.1:1883`，主题前缀为 `openpit/v1`。车端使用：

```bash
./build/car_detection/run_car_detection_bag \
  --prior_ply /path/to/prior.ply \
  --bag /path/to/input.bag \
  --output_dir /path/to/output \
  --mqtt_host 192.168.1.10 \
  --mqtt_port 1883 \
  --backend_auto_update \
  --vehicle_id truck_001
```

`mosquitto.conf` 中的匿名访问只用于可信网络内开发。实际矿区网络部署时应配置账号、
ACL 和 TLS，再开放 Broker 端口。

## 本地数据职责

- `initial_vdb_builder`：初始地图构建；
- `vdb_query`：先验和历史查询；
- `map_update`：窗口关闭后的地图更新；
- `backend_comm_exec`：MQTT 接收、任务编排、窗口持久化和状态回复。

地图查询持跨进程共享锁，地图更新持跨进程独占锁，锁文件位于
`<vdb_root>/.locks/<map_id>/<version_id>.lock`。
