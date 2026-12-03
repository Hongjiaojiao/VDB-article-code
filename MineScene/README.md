# MineScene

MineScene 是一个面向矿山场景的桌面可视化程序，当前重点支持大规模点云、普通网格、`vdb_query` 导出的 binary PLY 查询结果，以及 DJI Terra 导出的分块 PLY 场景浏览。

## 当前能力

- 支持加载 `PLY` 点云，覆盖 `vdb_query` 默认导出的 `binary_little_endian` / `x y z` 查询结果
- 支持加载 `LAS` / `LAZ` 点云（通过 LASzip 解码）
- 支持加载 `PCD` 点云
  - 支持 `DATA ascii` 与 `DATA binary`
  - 支持 `x/y/z` 坐标字段、`rgb/rgba` packed color 或独立 `r/g/b` 颜色字段
  - 当前不支持 `binary_compressed`
- 支持加载 `OBJ` 网格
- 支持加载 Terra 目录
  - `terra_ply_rgb` 这类带纹理分块 PLY
  - `terra_ply` 这类不带纹理的分块 PLY
- 支持扫描共享的本地 VDB 数据库并发起历史查询
  - MineScene 与后端共用 VDB 数据库目录，不经过网络传输点云
  - 支持数据库中的多个地图和版本，并显示其历史时间范围
  - 支持全局、Tile 网格、`xmin/xmax/ymin/ymax` 范围三类空间查询
  - 本地异步执行 `vdb_query`，查询生成的 PLY 与报告直接由客户端加载渲染
  - 在“工具 -> 地图更新窗口设置”读写后端共享的本地配置，支持 10–60 分钟、每档 5 分钟
  - 右侧“后端状态”栏每秒读取本地 `backend_comm_exec/status/current.json`，展示服务、点云接收、当前窗口、车辆批次和地图更新状态
  - 已经开始收集的窗口保持原边界，调整值从后续新窗口生效
- 支持直接使用本地点云构建初始 VDB 地图
  - 在“文件 -> 构建初始 VDB 地图”中选择 `PLY` / `PCD` / `LAS` / `LAZ`
  - 与后端共用本地 VDB 数据库目录，支持配置地图/版本 ID、单文件或分块存储、体素尺寸、原点和分块尺寸
  - 点云不上传，直接交给本地 `initial_vdb_builder` 处理
  - 客户端后台执行建图任务，界面持续显示建图进度
- 支持从视口中选中的单个点云直接构建 2.5D 地表 Mesh
  - 使用客户端内存中的完整点集，不重新查询 VDB，也不使用 GPU 渲染抽样点
  - 按 XY 高程网格聚合后进行三角化，可配置网格分辨率、单元最少点数和三角面最大高差
  - 默认使用栅格中位数/MAD与局部坡面残差/MAD两级自适应异常高程过滤，不依赖固定米制阈值
  - 支持弱、标准、强三档过滤和最大剔除比例；按异常程度最多剔除比例范围内的点，并始终保留至少 3 点
  - 异常候选超过比例上限时不再舍弃整个栅格；坡面拟合不稳定时使用有效点中位数兜底
  - 生成的 Mesh 继承源点云的局部坐标基准和渲染平移，作为新图层加入场景，源点云保持不变
- 支持点选、框选、图层显隐、重命名、删除
- 支持前/后/左/右/上/下与两个方向的等轴测视图、透视/正交切换、视口比例尺和 XYZ 坐标轴
- 支持 CloudCompare 风格的 Eye-Dome Lighting（EDL）深度增强
  - 视图 Ribbon 可快速开关
  - 设置 -> 视图 可调整 EDL 强度与采样半径
- 支持 CloudCompare 类似的中性白/灰渲染、按高程着色、Clear 颜色模式、点大小调节、大规模点云预算、块缓存、自适应 LOD
- 点云渲染预算最高可配置为 1 亿点，GPU 块缓存预算最高可配置为 4096 MB
- 支持 CloudCompare 类似的选中对象包围盒显示，选中时不再改变点云/网格本体颜色
- 支持以当前视口中心可见表面为旋转轴的虚拟轨迹球视角旋转，并在旋转时显示轴环辅助线
- 支持普通网格与 Terra 网格的拾取加速
- 支持 Terra 纹理 GPU 上传策略切换
  - 一次性上传
  - 分帧渐进上传
- 支持中英文界面与设置持久化

## 技术栈

- `C++20`
- `CMake >= 3.24`
- `GLFW`
- `GLAD`
- `OpenGL 4.6 Core`
- `ImGui`
- `libpng`
- `libjpeg-turbo`

## 目录结构

```text
desktop/        桌面程序源码
resource/       图标、控制器纹理等运行资源
third_party/    第三方代码（GLAD、ImGui 等）
docs/           架构与开发文档
proto/          协议定义
backend/        预留
frontend/       预留
```

当前仓库已 vendored 或通过子模块提供的图形/资源相关第三方库包括：

- `third_party/glfw`
- `third_party/zlib`
- `third_party/libjpeg-turbo`
- `third_party/libpng`
- `third_party/glm`
- `third_party/tinyobjloader`
- `third_party/glad`
- `third_party/imgui`

其中 `glfw`、`zlib`、`libjpeg-turbo`、`libpng`、`glm` 与 `tinyobjloader` 是 Git 子模块。首次克隆后需要执行：

```bash
git submodule update --init --recursive
```

当前仓库还随程序分发一套包内 CJK 字体资源：

- `resource/fonts/SourceHanSansSC-Medium.otf`
- `resource/fonts/SourceHanSansSC-Regular.otf`
- `resource/fonts/HarmonyOS_Sans_SC_Regular.ttf`
- `resource/fonts/NotoSansCJK-Regular.ttc`

## 跨平台构建

当前桌面端已经改成跨平台友好的构建方式：

- `glfw`、`zlib`、`libpng` 与 `libjpeg-turbo` 优先使用仓库内 vendored 源码构建
- UI 字体会优先从包内字体加载，顺序为 `Source Han Sans SC Medium` -> `Source Han Sans SC Regular` -> `HarmonyOS Sans SC` -> `Noto Sans CJK`
- 运行时资源不再强依赖源码目录，可从可执行文件旁的打包目录查找
- 配置文件按平台写入用户目录
  - Linux: `$XDG_CONFIG_HOME/MineSceneDesktop/settings.ini` 或 `$HOME/.config/MineSceneDesktop/settings.ini`
  - macOS: `$HOME/Library/Application Support/MineSceneDesktop/settings.ini`
  - Windows: `%APPDATA%\\MineSceneDesktop\\settings.ini`

## 依赖安装示例

### Ubuntu / Debian

```bash
sudo apt update
sudo apt install -y \
  build-essential \
  cmake \
  libgl1-mesa-dev \
  libx11-dev \
  libxrandr-dev \
  libxinerama-dev \
  libxcursor-dev \
  libxi-dev \
  libxxf86vm-dev \
  libjsoncpp-dev \
  liblaszip-dev \
  nasm
```

### macOS

推荐使用 Homebrew：

```bash
brew install cmake nasm jsoncpp laszip
```

说明：

- `glfw`、`zlib`、`libpng` 与 `libjpeg-turbo` 默认使用仓库内源码构建
- `jsoncpp` 与 `LASzip` 由系统包管理器提供
- 仍需要系统提供 OpenGL / Cocoa / IOKit 等平台框架

### Windows

推荐使用 Visual Studio + vcpkg，例如：

```powershell
vcpkg install nasm
cmake -S . -B build -DCMAKE_TOOLCHAIN_FILE=%VCPKG_ROOT%/scripts/buildsystems/vcpkg.cmake
cmake --build build --config Release --target MineSceneDesktop
```

说明：

- `glfw`、`zlib`、`libpng` 与 `libjpeg-turbo` 默认使用仓库内源码构建
- 仍需要 Visual Studio 自带的 MSVC 运行时与 Windows 系统图形组件

## 编译

### 直接使用 CMake

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --target MineSceneDesktop -j4
```

默认生成可执行文件：

```bash
./build/bin/ms_desktop
```

### 使用仓库脚本

```bash
./build.sh desktop
```

调试构建：

```bash
BUILD_TYPE=Debug ./build.sh desktop
```

## 运行

```bash
./build/bin/ms_desktop
```

或：

```bash
./build.sh run-desktop
```

启动后在“视图”Ribbon 勾选 `EDL` 可启用 Eye-Dome Lighting。当前实现采用 CloudCompare qEDL 类似的 1x、1/2x、1/4x 三尺度 shade pass，对 1/2x 与 1/4x 层做深度感知 bilateral smoothing，并按 1.0、0.5、0.25 权重混合。默认显示点云自身 RGB；用户可按需切换高程或中性着色。EDL 仍使用接近 CloudCompare 的暗色视口背景。

默认视口背景采用接近 CloudCompare 的蓝到近黑渐变，点云默认使用文件自身 RGB；无 RGB 文件使用白色，以减少无 RGB 查询结果变暗的问题。点云细节不足时，可在“设置 -> 性能”里增大“点大小”，必要时开启“圆形点”。CloudCompare 的 EDL 插件也建议在 EDL 下增大点大小，以获得更连续的深度图和更清晰的地形纹理。

## 打包

仓库根目录提供了 `package.sh`，会完成：

- 配置并构建桌面程序
- 执行 `cmake --install`
- 生成可分发目录
- 调用 `cpack` 生成归档包

使用方式：

```bash
./package.sh
```

可选变量：

```bash
BUILD_TYPE=Release ./package.sh
BUILD_DIR=/tmp/minescene-build PACKAGE_ROOT=/tmp/minescene-dist ./package.sh
```

默认产物目录类似：

```text
dist/
  MineScene-0.1.0-linux-x86_64/
    README.md
    resource/
    bin/
      ms_desktop
  MineScene-0.1.0-linux-x86_64.tar.gz
```

说明：

- 当前 `package.sh` 打出来的是“可重定位目录包”
- 资源会跟随包一起安装
- 包内会携带 `resource/fonts/NotoSansCJK-Regular.ttc`，以保证中文界面显示一致
- Linux 下会在发行目录额外生成 `RUNTIME_INFO.txt`，汇总 ELF `NEEDED` 与 `ldd` 结果
- 已 vendored 并静态接入的库包括：
  - `glfw`
  - `zlib`
  - `libpng`
  - `libjpeg-turbo`
- 系统级运行库通常仍由目标机器提供
  - OpenGL 驱动
  - Linux 下的基础运行时，如 `glibc`、`libstdc++`、`libgcc_s`、`libm`

## 运行时资源查找

程序启动时会优先从打包目录查找 `resource/`：

1. 可执行文件同级的 `resource/`
2. 可执行文件上一级目录下的 `resource/`
3. macOS 常见的 `../Resources` 或 `../Resources/resource`
4. 仅在开发态构建目录运行时，才回退到源码树下的 `resource/`
5. 仅在开发态构建目录运行时，才回退到当前工作目录下的 `resource/`

因此：

- 开发态可以直接在源码树中运行
- 打包后应携带整个发行目录运行，而不是依赖源码树回退

## 使用说明

### 支持的数据

- `LAS` / `LAZ`
- `PLY`
- `PCD`
- `OBJ`
- Terra 目录

### 常用入口

- `文件`
  - 打开数据
  - 构建初始 VDB 地图
  - VDB 查询

- `主页`
  - 打开文件
  - 打开目录
  - 适配全部数据
  - 打开设置
- `视图`
  - 前 / 后 / 左 / 右 / 上 / 下 / 等轴测 1 / 等轴测 2
  - 透视 / 正交切换
- `工具`
  - 从选中点云构建 Mesh
  - 地图更新窗口设置
- `选择`
  - 视图模式 / 选择模式切换
  - 清空选择
- 图层面板
  - 显隐图层
  - 双击适配
  - 右键菜单
  - `Shift` 区间多选
  - `Ctrl` 增减选择

### 视图操作

- `左键拖拽`
  - 视图模式下旋转
  - 选择模式下框选
- `中键拖拽`: 平移
- `滚轮`: 缩放
- `中键双击`: 复位视图
- `右键释放`: 打开视口上下文菜单

### 视角辅助

- 左侧 Ribbon 与右侧工具条都提供常用视角一键切换
- 视口右下角显示比例尺与 XYZ 坐标轴
- 选中对象后视口用黄绿色包围盒表示选中状态

## 已知说明

- 打包目录已可重定位，但当前不主动收集系统共享库
- 字体会优先从包内 `resource/fonts/` 查找；若包内没有字体，则回退到系统字体
- Terra 带纹理场景比无纹理场景更吃内存和 GPU 带宽
- JPEG 纹理解码使用 `libjpeg-turbo`
- 若本机安装了 `nasm`，`libjpeg-turbo` 会启用 SIMD 汇编优化；未安装时仍可构建，但 JPEG 解码峰值性能会下降
- Terra 纹理上传策略可在设置面板中配置；大场景更适合“分帧渐进上传”

## 许可证

仓库当前还没有正式 License。若要对外发布，请先补充明确的许可证文件。
