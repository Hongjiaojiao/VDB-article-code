#!/usr/bin/env bash
set -euo pipefail

# build_all.sh
#
# 用途：
#   从工程根目录统一配置和编译当前露天矿 VDB 地图系统的全部 C++ 模块。
#
# 会编译的模块：
#   1. mqtt_transport       车端与后端 MQTT 传输模块
#   2. initial_vdb_builder  初始 VDB 构建模块
#   3. map_update           地图更新模块
#   4. vdb_query            VDB 查询筛选与 PLY 导出模块
#   5. multi_source_fusion  可选的多源置信度融合模块
#   6. car_detection        车端时序变动检测模块
#   7. backend_comm_exec    上传、建图、查询、更新与窗口调度后端
#
# 推荐执行位置：
#   cd /home/hx/vscode_/openpit_system
#   ./scripts/build_all.sh
#
# 输出目录：
#   /home/hx/vscode_/openpit_system/build
#
# 生成的主要可执行文件：
#   build/initial_vdb_builder/build_initial_vdb
#   build/initial_vdb_builder/inspect_vdb
#   build/map_update/update_vdb_map
#   build/map_update/inspect_update_result
#   build/vdb_query/query_vdb_map
#   build/multi_source_fusion/run_multi_source_fusion
#   build/multi_source_fusion/generate_source_confidence_metadata
#   build/car_detection/run_car_detection_bag
#   build/backend_comm_exec/backend_server
#
# 可修改项：
#   - 默认使用 RelWithDebInfo，兼顾 -O2 性能优化和调试符号。
#   - 如果需要极限运行性能，可以把 CMAKE_BUILD_TYPE 改成 Release。
#   - 如果机器 CPU/内存充足，可以把最后一行的 -j2 改成 -j4 或更大。
#   - 如果编译时内存不足，保持 -j2 或改成 -j1。
#
# 注意：
#   正式运行只使用顶层 build/。不要把 initial_vdb_builder/build、
#   map_update/build、vdb_query/build 或其他模块内 build 当作正式入口。

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

cmake -S "${ROOT_DIR}" -B "${ROOT_DIR}/build" -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build "${ROOT_DIR}/build" -j2
