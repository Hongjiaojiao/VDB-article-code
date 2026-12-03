# initial_vdb_builder

`initial_vdb_builder` 是一个实验型 C++ 命令行工程，用于从点云构建初始 OpenVDB 点地图。

当前实现读取点云中的 `x/y/z` 与可选逐点 RGB，按统一原点和体素大小进行体素化。每个体素最多形成一条点记录；同体素多点的 RGB 取逐通道平均，缺少 RGB 时使用配置默认值（默认白色）。

## 功能概览

- 支持输入格式预留为 `las/laz/ply/pcd`
- 使用 PDAL 统一读取点云
- 支持 `single` 单文件模式
- 支持 `tiled` 二维 XY 分块模式
- 体素坐标使用 `floor(index_float + 0.5)` 归属最近体素中心，负坐标可正确处理
- 所有输出 VDB 使用同一套 `origin_x/origin_y/origin_z`、`voxel_size` 和 transform
- 每个体素最多写入一个点
- 点属性 `P` 固定为 `(0,0,0)`
- `time_begin` 使用构建开始时刻
- `time_end` 写为正无穷
- `rgb_r/rgb_g/rgb_b` 保存输入逐点颜色；输入无颜色时默认写为 `255/255/255`
- 提供 `inspect_vdb` 验证工具

## 编译方法

依赖库：

- C++17 编译器
- OpenVDB
- TBB
- yaml-cpp
- PDAL

正式编译从工程根目录执行：

```bash
cd /home/hx/vscode_/openpit_system
./scripts/build_all.sh
ctest --test-dir build --output-on-failure
```

CMake 输出中应能看到：

```text
PDAL found: point cloud readers enabled
```

如果没有 PDAL，工程仍可编译，但读取真实点云时会报出明确错误。

## 配置文件

默认配置文件：

```bash
config/init_vdb_config.yaml
```

运行时指定配置：

```bash
./scripts/build_initial_map.sh initial_vdb_builder/config/init_vdb_config.yaml
```

常用字段：

- `input.pointcloud_path`：输入点云路径
- `input.format`：输入格式，建议使用 `auto`
- `output.root_dir`：输出根目录
- `output.storage_mode`：`tiled` 或 `single`
- `vdb.voxel_size`：体素大小，单位为米
- `coordinate.origin_x/y/z`：OpenVDB 索引 `(0,0,0)` 的体素中心世界坐标
- `tiling.tile_size_x_meter/y_meter`：二维分块尺寸，单位为米

## 修改输入点云

在 `config/init_vdb_config.yaml` 中修改：

```yaml
input:
  pointcloud_path: /home/hx/data/mine_init.las
  format: auto
```

`format: auto` 会根据文件后缀自动判断。也可以手动写：

```yaml
format: las
```

支持值：

- `las`
- `laz`
- `ply`
- `pcd`
- `auto`

## 体素大小

在配置中修改：

```yaml
vdb:
  voxel_size: 0.05
```

`0.05` 表示 5 cm。

体素越小，地图越精细，但输出文件和内存消耗越大。体素越大，地图越粗，但构建更快、文件更小。

## 不分块模式

如果不需要分块，把 `storage_mode` 改成 `single`：

```yaml
output:
  root_dir: /home/hx/vdb_database
  storage_mode: single
```

运行：

```bash
./scripts/build_initial_map.sh initial_vdb_builder/config/init_vdb_config.yaml
```

输出结构：

```text
output_root/
└── map_id/
    └── versions/
        └── version_id/
            ├── map_init.vdb
            ├── metadata.json
            ├── manifest.json
            └── build_report.json
```

`single` 模式下配置文件里的 `tiling` 字段可以保留，但程序不会使用。

## 分块模式

如果需要分块，把 `storage_mode` 设为 `tiled`：

```yaml
output:
  root_dir: /home/hx/vdb_database
  storage_mode: tiled

tiling:
  tile_size_x_meter: 100.0
  tile_size_y_meter: 100.0
```

含义：

- 只按 XY 平面分块
- Z 方向不分块
- tile 文件名为 `tile_x_y.vdb`
- tile 内部仍使用全局 VDB 体素坐标
- 不会为每个 tile 重设原点

例如：

```yaml
vdb:
  voxel_size: 0.05
tiling:
  tile_size_x_meter: 100.0
  tile_size_y_meter: 100.0
```

则每个 tile 在 X/Y 方向各包含：

```text
floor(100.0 / 0.05) = 2000
```

个体素。

输出结构：

```text
output_root/
└── map_id/
    └── versions/
        └── version_id/
            ├── tiles/
            │   ├── tile_0_0.vdb
            │   ├── tile_0_1.vdb
            │   └── ...
            ├── metadata.json
            ├── manifest.json
            └── build_report.json
```

## 输出路径规则

假设配置为：

```yaml
map:
  map_id: mine_area_001
  version_id: v000001_initial
output:
  root_dir: /home/hx/vdb_database
```

最终版本目录为：

```text
/home/hx/vdb_database/mine_area_001/versions/v000001_initial/
```

`single` 模式输出：

```text
/home/hx/vdb_database/mine_area_001/versions/v000001_initial/map_init.vdb
```

`tiled` 模式输出：

```text
/home/hx/vdb_database/mine_area_001/versions/v000001_initial/tiles/tile_x_y.vdb
```

## inspect_vdb 验证

验证单文件：

```bash
./build/initial_vdb_builder/inspect_vdb \
  --vdb /home/hx/vdb_database/mine_area_001/versions/v000001_initial/map_init.vdb \
  --config initial_vdb_builder/config/init_vdb_config.yaml
```

验证分块目录：

```bash
./build/initial_vdb_builder/inspect_vdb \
  --dir /home/hx/vdb_database/mine_area_001/versions/v000001_initial/tiles \
  --config initial_vdb_builder/config/init_vdb_config.yaml
```

检查内容包括：

- 是否存在 `points` grid
- grid 类型是否为 `PointDataGrid`
- voxel size 是否正确
- 是否存在 `P/time_begin/time_end/rgb_r/rgb_g/rgb_b`
- `P` 是否全部为 `(0,0,0)`
- `time_end` 是否全部为正无穷
- RGB 属性是否存在；无颜色输入时是否正确使用默认白色
- 每个体素是否最多一个点
- 点数量

## 当前实验限制

- 读取 `x/y/z` 和可选逐点 RGB
- 同体素多点的 RGB 取逐通道平均
- 不使用 intensity、classification、timestamp、normal 等其他属性
- 输入缺少 RGB 时使用默认白色
- `P` 固定为 `(0,0,0)`
- 每体素最多一个点
- `tiled` 模式只按 XY 二维分块，不按 Z 分块
- `tiled` 模式采用磁盘临时分桶，整体内存峰值主要取决于最大 tile
- 当前输出的是实验型 VDB 数据库目录结构，不是完整数据库服务

## 后续模块复用建议

后续地图更新、地图查询、VDB 数据库统一管理模块应复用：

- `spatial/CoordinateTransform`
- `spatial/TilePartitioner2D`
- `vdb/VDBSchema`
- `vdb/VDBWriter`
- `storage/OutputPathManager`
- `ManifestWriter` 写出的 manifest 结构

这些模块集中维护坐标转换、分块规则、VDB schema 和输出路径，避免后续模块重复定义属性名或重新解释坐标。
