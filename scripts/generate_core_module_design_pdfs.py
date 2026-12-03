#!/usr/bin/env python3
"""Generate design PDFs for the three core OpenVDB modules.

The generated documents are based on the current source layout and contracts of:
- initial_vdb_builder
- map_update
- vdb_query
"""

from __future__ import annotations

import re
from pathlib import Path

from reportlab.lib import colors
from reportlab.lib.enums import TA_LEFT
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle, getSampleStyleSheet
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.cidfonts import UnicodeCIDFont
from reportlab.platypus import (
    PageBreak,
    Paragraph,
    Preformatted,
    SimpleDocTemplate,
    Spacer,
    Table,
    TableStyle,
)


REPO_ROOT = Path(__file__).resolve().parents[1]
DOCS_DIR = REPO_ROOT / "docs"


def register_fonts() -> str:
    try:
        pdfmetrics.registerFont(UnicodeCIDFont("STSong-Light"))
        return "STSong-Light"
    except Exception:
        return "Helvetica"


def esc(text: str) -> str:
    return text.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


def inline_markup(text: str) -> str:
    text = esc(text)

    def format_inline_code(match: re.Match[str]) -> str:
        value = match.group(1)
        if value.isascii():
            return f"<font name='Courier'>{value}</font>"
        return value

    text = re.sub(r"`([^`]+)`", format_inline_code, text)
    text = re.sub(r"\*\*([^*]+)\*\*", r"<b>\1</b>", text)
    return text


def split_table_row(line: str) -> list[str]:
    line = line.strip()
    if line.startswith("|"):
        line = line[1:]
    if line.endswith("|"):
        line = line[:-1]
    return [cell.strip() for cell in line.split("|")]


def is_separator_row(line: str) -> bool:
    cells = split_table_row(line)
    return bool(cells) and all(re.fullmatch(r":?-{3,}:?", c) for c in cells)


def build_styles(font_name: str):
    styles = getSampleStyleSheet()
    styles.add(ParagraphStyle("DocTitle", parent=styles["Title"], fontName=font_name, fontSize=20, leading=26, spaceAfter=10, alignment=TA_LEFT))
    styles.add(ParagraphStyle("Heading1CJK", parent=styles["Heading1"], fontName=font_name, fontSize=15, leading=20, spaceBefore=12, spaceAfter=6))
    styles.add(ParagraphStyle("Heading2CJK", parent=styles["Heading2"], fontName=font_name, fontSize=12, leading=16, spaceBefore=8, spaceAfter=4))
    styles.add(ParagraphStyle("BodyCJK", parent=styles["BodyText"], fontName=font_name, fontSize=9.2, leading=14, spaceAfter=4))
    styles.add(ParagraphStyle("BulletCJK", parent=styles["BodyText"], fontName=font_name, fontSize=9.2, leading=14, leftIndent=12, firstLineIndent=-8, spaceAfter=3))
    styles.add(ParagraphStyle("TableCJK", parent=styles["BodyText"], fontName=font_name, fontSize=7.4, leading=10))
    return styles


def make_table(rows: list[list[str]], styles):
    data = [[Paragraph(inline_markup(cell), styles["TableCJK"]) for cell in row] for row in rows]
    table = Table(data, repeatRows=1)
    table.setStyle(TableStyle([
        ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor("#E8EEF7")),
        ("GRID", (0, 0), (-1, -1), 0.35, colors.HexColor("#9AA7B4")),
        ("VALIGN", (0, 0), (-1, -1), "TOP"),
        ("LEFTPADDING", (0, 0), (-1, -1), 4),
        ("RIGHTPADDING", (0, 0), (-1, -1), 4),
        ("TOPPADDING", (0, 0), (-1, -1), 3),
        ("BOTTOMPADDING", (0, 0), (-1, -1), 3),
    ]))
    return table


def markdown_to_story(markdown: str, styles):
    story = []
    lines = markdown.splitlines()
    i = 0
    in_code = False
    code_lines: list[str] = []
    while i < len(lines):
        line = lines[i]
        if line.startswith("```"):
            if not in_code:
                in_code = True
                code_lines = []
            else:
                story.append(Preformatted("\n".join(code_lines), styles["CodeBlock"]))
                story.append(Spacer(1, 4))
                in_code = False
            i += 1
            continue
        if in_code:
            code_lines.append(line)
            i += 1
            continue
        if not line.strip():
            story.append(Spacer(1, 3))
            i += 1
            continue
        if line.startswith("# "):
            story.append(Paragraph(inline_markup(line[2:].strip()), styles["DocTitle"]))
        elif line.startswith("## "):
            story.append(Paragraph(inline_markup(line[3:].strip()), styles["Heading1CJK"]))
        elif line.startswith("### "):
            story.append(Paragraph(inline_markup(line[4:].strip()), styles["Heading2CJK"]))
        elif line.strip() == "---":
            story.append(PageBreak())
        elif line.startswith("|") and i + 1 < len(lines) and is_separator_row(lines[i + 1]):
            rows = [split_table_row(line)]
            i += 2
            while i < len(lines) and lines[i].startswith("|"):
                rows.append(split_table_row(lines[i]))
                i += 1
            story.append(make_table(rows, styles))
            story.append(Spacer(1, 6))
            continue
        elif line.startswith("- "):
            story.append(Paragraph("- " + inline_markup(line[2:].strip()), styles["BulletCJK"]))
        else:
            story.append(Paragraph(inline_markup(line.strip()), styles["BodyCJK"]))
        i += 1
    return story


def write_pdf(markdown: str, output: Path) -> None:
    font_name = register_fonts()
    styles = build_styles(font_name)
    styles.add(ParagraphStyle("CodeBlock", fontName=font_name, fontSize=7.2, leading=9, leftIndent=6, rightIndent=6, backColor=colors.HexColor("#F5F5F5")))
    doc = SimpleDocTemplate(
        str(output),
        pagesize=A4,
        rightMargin=14 * mm,
        leftMargin=14 * mm,
        topMargin=14 * mm,
        bottomMargin=14 * mm,
        title=output.stem,
    )
    doc.build(markdown_to_story(markdown, styles))


INITIAL_VDB_BUILDER_MD = r"""# initial_vdb_builder 初始 VDB 构建模块设计方案

## 1. 模块定位

`initial_vdb_builder` 是露天矿 OpenVDB 地图系统的初始版本构建模块。它负责从 LAS、LAZ、PLY、PCD 等点云输入中生成第一个可更新、可查询的 VDB 地图版本，并输出后续 `map_update` 和 `vdb_query` 必须复用的 `metadata.json`、`manifest.json` 和 `build_report.json`。

该模块的核心设计目标是：

- 统一坐标定义：世界坐标到 VDB 全局体素坐标的映射由 `CoordinateTransform` 固化。
- 保证体素中心语义：点的 `P=(0,0,0)`，点位置由整数体素坐标表达。
- 支持大规模点云：`tiled` 模式采用 PDAL 流式读取和磁盘临时分桶，避免一次性加载 1 亿级点云。
- 输出可追溯 sidecar：后续模块只读取 sidecar，不重新猜测体素大小、origin、tile size。

## 2. 输入、输出和数据契约

### 2.1 输入

配置结构由 `InitVDBConfig` 表达，主要字段包括：

| 字段 | 含义 |
|---|---|
| `map_id` | 地图编号 |
| `version_id` | 初始版本编号 |
| `input_path` | 输入点云路径 |
| `input_format` | `auto` 或显式格式 |
| `output_root` | VDB 数据库根目录 |
| `storage_mode` | `single` 或 `tiled` |
| `voxel_size` | 体素边长，当前常用 0.05 m |
| `grid_name` | OpenVDB grid 名称，默认 `points` |
| `origin_x/y/z` | index=(0,0,0) 的体素中心世界坐标 |
| `tile_size_x/y_meter` | tiled 模式 XY 分块尺寸 |

### 2.2 输出

版本目录形态：

```text
<root_dir>/<map_id>/versions/<version_id>/
  metadata.json
  manifest.json
  build_report.json
  map_init.vdb              # single 模式
  tiles/tile_x_y.vdb        # tiled 模式
```

`metadata.json` 描述坐标、体素、属性和点规则；`manifest.json` 描述 VDB 文件索引；`build_report.json` 描述构建统计。

## 3. 坐标和体素定义

`CoordinateTransform.cpp` 当前定义为：

- OpenVDB transform 是线性 transform，体素大小为 `voxel_size`。
- transform 经过 `postTranslate(origin)`，因此 `index=(0,0,0)` 对应世界坐标 `(origin_x, origin_y, origin_z)`。
- 世界坐标转体素坐标时，先执行 `worldToIndex`，再用 `floor(index + 0.5)` 归属到最近整数体素中心。
- 半体素边界归入较大的索引，对正负坐标采用同一规则。

因此当前系统的严格坐标契约是：

```text
world = index_to_world_matrix * [i, j, k, 1]^T
P = (0, 0, 0)
(i, j, k) 表示体素中心
```

这个定义被 `map_update`、`vdb_query` 和 `multi_source_fusion` 复用，不能在后续模块中重新解释。

## 4. VDB 数据模型

`PointDataGridBuilder.cpp` 使用 OpenVDB Points 构建 `PointDataGrid`。当前属性 schema 由 `VDBSchema.h` 固定：

| 属性 | 类型 | 语义 |
|---|---|---|
| `P` | `Vec3f` | 点在体素内偏移，固定折叠为 `(0,0,0)` |
| `time_begin` | `double` | 点记录开始生效时间 |
| `time_end` | `double` | 点记录结束时间；初始地图为 `+infinity` |
| `rgb_r/g/b` | `uint8` | 默认颜色属性 |

构建时使用 `createPointDataGrid` 生成 point leaf，然后调用 `collapseAttribute` 折叠常量属性，降低初始 VDB 文件体积。

## 5. 存储模式

### 5.1 single 模式

`runSingleMode()` 适合小范围或局部验证：

- 读入点云流。
- 每个点转换为体素坐标。
- 用 `PointVoxelDeduplicator` 去重。
- 在内存中保存全部唯一体素坐标。
- 一次性构建 `map_init.vdb`。

风险：输入点数很大时，去重集合和坐标数组会占用大量内存。

### 5.2 tiled 模式

`runTiledMode()` 是大点云正式构建方式：

- 第一阶段：流式读取点云，将体素坐标按 tile key 写入磁盘临时桶。
- 第二阶段：逐 tile 读回桶文件，排序、去重、构建 VDB tile。
- tile 输出顺序按 `TileKey2D` 排序，保证 manifest 稳定可复现。
- 构建成功后删除临时桶目录。

这种设计使内存峰值主要取决于单个最大 tile，而不是输入点云总点数。

## 6. 分块规则

`TilePartitioner2D.cpp` 只按 XY 分块，Z 不分块。

- tile 尺寸由米换算为整数体素数。
- `floorDiv` 使用数学向下整除，保证负坐标区域 tile 连续且对称。
- tile key 为 `(tile_x, tile_y)`。

该 tile 规则会写入 `metadata.json` 和 `manifest.json`，后续更新与查询必须复用。

## 7. 主要 cpp 文件职责

| 文件 | 职责 |
|---|---|
| `ConfigLoader.cpp` | 读取 YAML 配置并填充 `InitVDBConfig`，执行基础合法性校验 |
| `PdalPointReader.cpp` | 基于 PDAL 读取 LAS/LAZ/PLY/PCD，支持流式 `streamPoints` |
| `PointReaderFactory.cpp` | 根据输入格式创建点云读取器 |
| `CoordinateTransform.cpp` | 定义世界坐标和全局体素坐标的双向映射 |
| `TilePartitioner2D.cpp` | 将全局体素坐标映射到 XY tile key |
| `PointVoxelDeduplicator.cpp` | 保证每个体素最多保留一个初始点 |
| `PointDataGridBuilder.cpp` | 从体素坐标构建 OpenVDB PointDataGrid 并附加属性 |
| `VDBWriter.cpp` | 将一个或多个 grid 写入 `.vdb` 文件 |
| `MetadataWriter.cpp` | 写出坐标、体素、属性和点规则 metadata |
| `ManifestWriter.cpp` | 写出 single/tiled VDB 文件索引 |
| `BuildReportWriter.cpp` | 写出输入点数、去重、tile 数和耗时统计 |
| `OutputPathManager.cpp` | 统一生成版本目录、single VDB 路径、tile 路径 |
| `InitialVDBBuildService.cpp` | 编排完整构建流程 |
| `VDBInspector.cpp` | 检查已有 VDB 文件或目录的点数、grid 和属性信息 |

## 8. 构建流程

```text
build_initial_vdb
  -> ConfigLoader 读取配置
  -> InitialVDBBuildService::run
  -> 校验配置并创建版本目录
  -> 清理旧 sidecar 和旧输出
  -> single 或 tiled 构建
  -> 写 VDB 数据
  -> 写 metadata.json / manifest.json / build_report.json
```

失败策略：

- VDB 数据未完整写入时，不发布正式 `metadata.json` 和 `manifest.json`。
- 失败时最多保留 `build_report.json`，避免后续模块误读半成品版本。

## 9. 性能设计

- PDAL 主流程使用 `StreamCallbackFilter` 和 `FixedPointTable(10000)`，避免完整 PointView 常驻内存。
- tiled 模式临时桶中每点只保存 3 个 `int32` 体素坐标，单点临时记录 12 字节。
- 每个 tile 读回后用排序 + `unique` 去重，避免为单 tile 再构建大哈希表。
- 初始属性常量折叠，降低 VDB 文件体积。

## 10. 测试覆盖

当前测试覆盖：

- 配置加载：`test_config_loader`
- 坐标 transform：`test_coordinate_transform`
- tile 分区：`test_tile_partitioner_2d`
- 体素去重：`test_voxel_deduplicator`
- VDB 检查器：`test_vdb_inspector`
- 构建失败 sidecar 行为：`test_initial_build_failure_sidecars`

## 11. 当前约束和注意事项

- `single` 模式不适合超大点云。
- tiled 模式不会新建空 tile，只写有点的有效 tile。
- 体素坐标为全局坐标，不因 tile 切分而局部归零。
- 坐标契约一旦写入 metadata，后续更新和查询必须严格复用。
"""


MAP_UPDATE_MD = r"""# map_update 地图更新模块设计方案

## 1. 模块定位

`map_update` 是已有 OpenVDB 地图版本的历史状态更新模块。它不创建新版本目录，不扩展地图范围，而是在当前版本内对已有 VDB 文件执行覆盖式历史更新。

核心职责：

- 读取 `initial_vdb_builder` 输出的 `metadata.json` 和 `manifest.json`。
- 复用初始构建的坐标 transform 和 tile 分区规则。
- 读取一次更新时间内的 removed / added 点云。
- 将 removed 对应的 latest active 历史记录关闭。
- 将 added 作为新的 active 历史记录追加。
- 写出 `update_reports/update_<time>.json`、更新 metadata 和 manifest 的 update history。

## 2. 更新语义

### 2.1 时间历史规则

每个体素可以存在多条历史记录，但最多只能有一条当前有效记录。

```text
current active: time_end = +infinity
historical active at t: time_begin <= t < time_end
```

removed 规则：

- 只关闭该体素 latest active 记录。
- 如果没有历史记录，记为 `removed_no_history_points`。
- 如果 latest 记录已经不是 active，记为 `removed_latest_not_active_points`。
- 如果 latest `time_begin >= update_time`，记为 `removed_time_conflict_points`。

added 规则：

- 只有该体素没有 active latest 记录时才新增。
- 新记录 `time_begin=update_time`，`time_end=+infinity`。
- 如果已有 active latest，记为 `added_active_latest_exists_points`。

### 2.2 同体素 add/remove 交集规则

`UpdatePointCloudCollector.cpp` 在收集阶段消解同一 voxel 同时出现在 add 和 remove 中的情况：

```text
same voxel in added and removed -> drop from both inputs
```

该数量写入 `overlap_added_removed_voxels`。这样可以避免重复执行同一份输入时反复关闭再新增同一体素。

## 3. 输入、输出和配置

配置结构由 `MapUpdateConfig` 表达：

| 字段 | 含义 |
|---|---|
| `map_id` / `version_id` | 目标地图版本 |
| `vdb_database_root` | VDB 数据库根目录 |
| `added_points_path(s)` | added 点云单文件或多文件 |
| `removed_points_path(s)` | removed 点云单文件或多文件 |
| `input_format` | `auto` 或显式格式 |
| `update_time_mode` | `now` 或 `manual` |
| `backup_before_overwrite` | 覆盖前是否保留 `.bak` |
| `enable_attribute_compression` | 是否启用属性压缩 |

输出：

```text
<version_dir>/update_reports/update_<time>.json
metadata.json
manifest.json
被重写的 map_init.vdb 或 tiles/*.vdb
```

## 4. 坐标和范围校验

`MapUpdateService` 从目标 `metadata.json` 读取：

- `voxel_size`
- `origin_x/y/z`
- `tile_size_x/y_meter`
- `grid_name`
- `voxel_bounds`
- `coordinate_mode`

更新点云不允许重新配置这些空间参数。

`MapExtentValidator` 负责判断 added/removed 是否落在已有地图范围内：

- tiled 地图：根据 manifest 中已有 tile 判断是否可更新。
- single 地图：使用 metadata 中 `voxel_bounds`；旧版本缺失时会从已有 VDB 推导一次。
- 默认策略是越界点忽略并统计，不创建新 tile。

## 5. 点云收集流程

`UpdatePointCloudCollector.cpp`：

```text
for each added/removed file:
  -> PDAL streamPoints
  -> finite check
  -> CoordinateTransform::worldToVoxel
  -> MapExtentValidator::isInsideExistingMap
  -> UpdateVoxelDeduplicator 去重
  -> 记录输入、非法、越界、重复、有效体素数
```

多文件输入共享同一个去重器，因此同一次更新时间内多个检测区域的重复体素只会保留一次。

## 6. tiled 更新规划

`TileUpdateQueueBuilder` 按 tile key 将 added/removed 体素分组。

`TileUpdatePlanner` 将队列和 manifest 关联，生成 `TileUpdateTask`：

- 每个任务包含目标 VDB 文件路径。
- 每个任务包含该 tile 内的 added / removed 体素队列。
- 只计划 manifest 中存在的 tile，不创建新 tile。

## 7. VDB 更新流水线

当前核心实现在 `VDBUpdatePipeline.cpp`。

### 7.1 leaf 级更新路径

当包含 added 或需要重建点记录时：

```text
open VDB file
groupUpdatesByLeaf
for each affected leaf:
  extractLeafRecords
  PZeroValidator 检查 P 是否恒为 0
  VoxelHistorySorter 排序
  VoxelHistoryValidator 校验历史链
  TileStateUpdater 执行 removed/added
  收集 replacement_records
replaceLeavesFromRecords
SafeVDBOverwrite 写回
```

该路径只抽取和重建受影响 leaf，而不是重建整个 tile 的全部 leaf。它是当前性能优化的核心。

### 7.2 removed-only 快路径

当本次更新只有 removed、没有 added 时，`closeRemovedRecordsInPlace` 不重建 leaf 点数组，只扫描受影响 leaf 并直接写 `time_end` 属性：

- 找到每个 remove voxel 的 latest record。
- 校验 latest 是否 active 且时间合法。
- 用 `AttributeWriteHandle<double>` 原地设置 `time_end=update_time`。
- 通过 `SafeVDBOverwrite` 安全覆盖文件。

该路径减少了 removed-only 更新的 CPU 和内存开销。

### 7.3 fallback 全 tile 路径

保留完整 tile 提取和重建逻辑作为兼容路径。当 leaf 级路径失败且未产生 failed 标记时，才进入全 tile 流程。

## 8. 安全覆盖和回滚

`SafeVDBOverwrite.cpp`：

- 先写临时 VDB 文件。
- 成功后备份原文件为 `.bak`。
- 再用临时文件替换目标文件。

`MapUpdateService`：

- tiled 更新实际触及 tile 时会强制有效备份。
- report 写入失败会恢复 VDB 备份。
- metadata/manifest 更新失败会恢复 VDB、metadata、manifest，并删除本次 report。

目标是避免版本处于半更新状态。

## 9. 报告设计

`UpdateReportWriter.cpp` 输出：

- `input`：输入文件、输入点数、非法点、越界点、重复体素、有效体素、add/remove overlap。
- `tile_queue`：added/removed tile 队列数和 affected tile 数。
- `update_result`：关闭记录、新增记录、忽略原因、重写 VDB 文件路径、updated tile 文件名。
- `history_rule`：历史排序、latest 定义、removed/added 规则。
- `p_rule`：P 恒为零约束。
- `timing`：metadata/setup、点云收集、VDB 更新、leaf 阶段耗时、写盘耗时。
- `quantitative_analysis`：匹配率、写入率、吞吐和平均耗时。

## 10. 主要 cpp 文件职责

| 文件 | 职责 |
|---|---|
| `MapUpdateConfigLoader.cpp` | 读取并校验更新 YAML |
| `UpdatePointCloudCollector.cpp` | 流式读取 added/removed，体素化、去重、交集消解 |
| `MapExtentValidator.cpp` | 判断更新体素是否在已有地图范围内 |
| `TileUpdateQueueBuilder.cpp` | 将更新体素按 tile 分组 |
| `TileUpdatePlanner.cpp` | 根据 manifest 生成 VDB 更新任务 |
| `VDBUpdatePipeline.cpp` | leaf 级更新、removed-only 快路径、fallback 全 tile 路径 |
| `TileStateUpdater.cpp` | 对体素历史记录执行关闭和新增 |
| `VoxelHistorySorter.cpp` | 按体素和 `time_begin` 排序历史记录 |
| `VoxelHistoryValidator.cpp` | 校验历史链顺序和 active 唯一性 |
| `VDBPointExtractor.cpp` | 从 PointDataGrid 提取历史记录 |
| `VDBPointRecordBuilder.cpp` | 根据历史记录重建 PointDataGrid |
| `PointAttributeCompressionOptimizer.cpp` | 折叠常量属性，压缩 VDB 属性数组 |
| `SafeVDBOverwrite.cpp` | 安全写回和备份 |
| `MetadataUpdateWriter.cpp` | 推进 metadata update history |
| `ManifestUpdateWriter.cpp` | 推进 manifest update history |
| `UpdateReportWriter.cpp` | 写出定量分析报告 |
| `MapUpdateService.cpp` | 编排完整更新流程 |

## 11. 性能设计

- 点云读取使用 PDAL 流式接口。
- 更新点按 tile、leaf 分组，避免扫描全部 tile。
- leaf 级重建只处理受影响 leaf。
- removed-only 快路径直接写 `time_end` 属性。
- 报告中记录 leaf 级耗时，便于定位瓶颈。

## 12. 测试覆盖

当前测试覆盖：

- 输入收集和同体素 add/remove 交集消解。
- tile 队列和规划。
- removed / added 单元更新。
- end-to-end 更新。
- 多文件同更新时间更新。
- removed-only 快路径。
- leaf replacement 可行性。
- 安全覆盖和 tiled 回滚。
- report 写失败回滚。
- 历史排序和历史校验。

## 13. 当前约束

- 不支持更新时自动创建新 tile。
- 不支持最近邻或模糊匹配，removed 必须精确落在目标 voxel。
- P 必须恒为 `(0,0,0)`，否则更新失败。
- `update_time` 必须严格大于 metadata 中的 `last_update_time`。
"""


VDB_QUERY_MD = r"""# vdb_query 查询筛选模块设计方案

## 1. 模块定位

`vdb_query` 是 OpenVDB 地图系统的只读查询和 PLY 导出模块。它不修改 VDB、metadata 或 manifest，只根据时间状态和空间范围筛选点，并输出 binary PLY 与 `query_report.json`。

核心目标：

- 直接使用 OpenVDB PointDataGrid 原生 leaf 遍历，避免转换成 `VDBPointRecord`。
- 支持当前有效地图、历史时刻地图、局部范围、指定 tile 和车辆局部先验地图查询。
- 支持两种输出模式：内存缓存写出和单遍扫描流式写出。
- 生成可量化的查询报告，包括点数、tile 选择、耗时和 HeightGrid 预留接口状态。

## 2. 配置模型

`VDBQueryConfig` 主要字段：

| 字段 | 含义 |
|---|---|
| `map_id` / `version_id` | 查询目标地图版本 |
| `vdb_database_root` | VDB 数据库根目录 |
| `query_type` | `GlobalMap`、`LocalXYRange`、`TileList`、`LocalPriorMap` |
| `query_time` | `CurrentActive` 或 `ExactTimestamp` |
| `local_xy` | XY 矩形范围 |
| `tile_keys` | 指定 tile key 列表 |
| `local_prior_center_source` | `manual` 或 `pose_json` |
| `manual_pose` / `pose_json_path` | 车辆位置来源 |
| `local_prior_radius_meter` | 局部先验半径，默认 100 m |
| `output_path` | binary PLY 输出路径 |
| `output_streaming` | 是否启用单遍扫描流式写出 |
| `reserve_heightgrid_interface` | 是否在报告中保留 HeightGrid 接口信息 |
| `report_path` | 查询报告输出路径 |

## 3. 查询类型

| 类型 | 说明 |
|---|---|
| `global` | 查询 manifest 中全部 VDB 文件 |
| `local_xy` | 根据 XY bbox 先筛 tile，再对点做精确 XY 过滤 |
| `tile_list` | 只读取用户指定 tile key |
| `local_prior_map` | 根据车辆中心和半径构造圆形范围，输出局部先验地图 |

`local_prior_map` 可以从手动配置读取车辆中心，也可以从 JSON 位姿文件读取。

## 4. 时间筛选规则

`TimeStateFilter` 当前支持：

```text
current_active: time_end = +infinity
exact_timestamp: time_begin <= t < time_end
```

该规则与 `map_update` 的历史链语义一致，因此可以导出任意更新阶段的历史地图状态。

## 5. 查询规划

`QueryPlanners.cpp` 根据 manifest 和配置生成 `TileQueryTask`：

- global：所有 tile 或 single VDB。
- local_xy：根据 `TilePartitioner2D` 选择可能相交的 tile，再保留 XY filter 做点级精筛。
- tile_list：验证指定 tile 是否存在，统计 invalid tile。
- local_prior_map：以车辆中心和半径生成 circle filter，同时用 bbox 粗筛 tile。

规划阶段只决定要读哪些 VDB 文件，真正点级过滤在原生 reader 中完成。

## 6. 原生 OpenVDB 查询实现

`VDBNativePointQueryReader.cpp` 当前不使用 `VDBPointExtractor`，而是直接：

```text
open VDB file
read PointDataGrid
for each leaf:
  find time_begin/time_end attribute index
  current_active 只读取 time_end
  exact_timestamp 读取 time_begin/time_end
  leaf 级 XY/circle 保守相交判断
  leaf.beginIndexOn 遍历点
  时间筛选
  voxelToWorld 转世界坐标
  XY / circle 空间筛选
  输出 QueryResultPoint 或回调 consumer
```

这种方式减少中间结构和拷贝，适合查询场景。

`current_active` 的判定只依赖 `time_end` 是否为正无穷，因此 reader 在该模式下不创建 `time_begin` handle，也不读取 `time_begin` 值；`exact_timestamp` 仍按 `time_begin <= t < time_end` 读取两项时间属性。局部查询会先用 leaf 的世界坐标 XY 包围盒与 `local_xy` / `local_prior_map` 的范围做保守相交判断，确定不相交的 leaf 不再执行逐点 `voxelToWorld` 和空间过滤，但仍保留扫描记录和时间匹配统计口径。

## 7. 输出模式

### 7.1 buffered 模式

`output.streaming=false`：

- 所有输出点存入 `QueryResult.points`。
- 最后由 `BinaryPlyQueryResultWriter::write` 一次性写 PLY。
- 内存结果包含世界坐标与逐记录 RGB。

适合小范围查询、局部先验地图、后续需要直接复用内存点集的场景。

### 7.2 streaming 模式

`output.streaming=true`：

- 单遍扫描并通过 point consumer 逐点写入 PLY。
- 结束时回填 PLY header 的 vertex 数量。
- 内存峰值接近单个 leaf/batch，而不是结果点总量。

适合全局导出或超大 tile 查询。

## 8. PLY 输出格式

`BinaryPlyQueryResultWriter.cpp` 输出：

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

每个点写 float32 x/y/z 与 uint8 RGB；time_begin/time_end 仅用于筛选，不写入 PLY。

`BinaryPlyQueryResultWriter` 内部按固定点数批量缓冲 `x/y/z + RGB` 记录后写盘，减少大结果导出时的 per-point 写调用次数。该优化不改变 PLY header、字段顺序、字段类型或二进制 body 的值；writer 在重新 `open()` 新文件前会先刷新并关闭旧文件缓冲。

## 9. 查询报告设计

`QueryReportWriter.cpp` 输出 `schema_version: vdb_query_report_v1`，并在保留旧字段的基础上显式记录查询目标和解析后的时间状态：

- `query_target`：`map_id`、`version_id`、`metadata_path`、`manifest_path`、`metadata_last_update_time`。其中 `metadata_last_update_time` 只表示 metadata 中记录的最后更新时间，不作为 `current_active` 的严格查询时刻。
- `resolved_time_state`：`query_time_mode`、`requested_timestamp`、`resolved_timestamp`、`active_rule`、`historical_rule`。`current_active` 下两个 timestamp 均为 `null`；`exact_timestamp` 下二者均为配置中的实际查询时间戳。
- `query`：查询类型、时间模式、当前有效规则、历史时间规则。
- `vehicle_position`：local prior 时记录车辆中心和来源。
- `range`：global、XY bbox 或 circle 范围。
- `tile_selection`：manifest tile 数、选中 tile 数、跳过和非法 tile 数。
- `point_statistics`：扫描记录、时间匹配、空间匹配、输出点数、峰值 buffer。
- `output`：PLY 路径、字段、字节数和 streaming 状态。
- `heightgrid_interface`：是否预留、当前是否可用、输入来源、是否包含 `voxel_coord`。
- `timing`：overall、metadata、manifest、planning、VDB open、traversal、filter、write、report 耗时。
- `native_query`：标记当前方法为 `openvdb_pointdatagrid_native_traversal`。

成功报告写出前会校验统计闭合关系：`scanned_records >= time_matched_records >= spatial_matched_records`，且 `output_points == spatial_matched_records`。buffered 模式还要求 `output_points` 等于内存结果点数；streaming 模式要求不保留全量结果点。

## 10. 桌面 Mesh 边界

查询后端不构建 HeightGrid 或 Mesh，只输出带 RGB 的 PLY。MineScene 使用已加载的完整点云在本地构建地表 Mesh，避免再次查询 VDB。`heightgrid_interface` 仅作为旧报告兼容字段保留，并明确标记不可用。

## 11. 主要 cpp 文件职责

| 文件 | 职责 |
|---|---|
| `VDBQueryConfigLoader.cpp` | 读取并校验查询 YAML |
| `VDBQueryConfig.cpp` | 查询枚举到字符串转换 |
| `QueryPlanners.cpp` | 根据 query type 和 manifest 规划 VDB 文件/ tile |
| `VDBNativePointQueryReader.cpp` | 原生 OpenVDB leaf 遍历、时间筛选、空间筛选 |
| `BinaryPlyQueryResultWriter.cpp` | 写 binary little-endian PLY |
| `QueryReportWriter.cpp` | 写查询报告 JSON |
| `VehiclePoseProvider.cpp` | 从手动配置或 JSON 读取车辆位姿 |
| `VDBQueryService.cpp` | 编排 metadata/manifest 读取、规划、查询、写 PLY、写 report |

## 12. 服务流程

```text
query_vdb_map
  -> VDBQueryConfigLoader
  -> VDBQueryService::run
  -> openvdb initialize / register PointDataGrid
  -> MetadataReader / ManifestReader
  -> 校验 map_id/version_id/storage_mode 一致
  -> CoordinateTransform + TilePartitioner2D
  -> QueryPlanners 规划任务
  -> VDBNativePointQueryReader 查询
  -> BinaryPlyQueryResultWriter 写 PLY
  -> QueryReportWriter 写 report
```

## 13. 性能设计

- 原生 leaf 遍历避免构造历史记录对象。
- leaf 内复用 `time_matched_voxels` 和 `leaf_points` buffer。
- local 查询先粗筛 tile，再做点级精筛。
- `current_active` 查询跳过 `time_begin` 属性读取，只检查 `time_end`。
- local 查询使用 leaf 级 XY/circle 保守相交判断跳过确定无交集 leaf 的坐标转换和空间过滤。
- PLY 写出使用 `x/y/z + RGB` 批量缓冲写盘，降低大结果导出的写调用开销。
- streaming 模式将输出内存从结果点总量级降低到 leaf/batch 级。
- 报告中记录各阶段耗时，便于比较 buffered 与 streaming 的成本。

## 14. 测试覆盖

当前测试覆盖：

- 查询时间规则：`test_query_time`
- 空间过滤：`test_range_filters`
- 车辆位姿：`test_vehicle_pose_provider`
- 查询规划：`test_query_planners`
- PLY 写入：`test_binary_ply_writer`
- HeightGrid 输入接口：`test_heightgrid_input_provider`
- report 写入：`test_query_report_writer`
- 原生 reader：`test_native_point_query_reader`
- end-to-end 查询：`test_query_end_to_end`
- 手动性能评估：`benchmark_query_optimizations`，生成临时小 VDB 数据集并对比 global/local current-active buffered 查询耗时。

## 15. 当前约束

- 查询模块输出 x/y/z 与逐记录 RGB，不输出内部时间属性。
- streaming 模式下不保留全量 `voxel_coord`。
- 查询模块不负责生成 HeightGrid 或 Mesh，只保留接口信息。
- 查询不会修复或修改 VDB 历史记录，只读目标版本。
"""


DOCUMENTS = {
    "initial_vdb_builder_module_design": INITIAL_VDB_BUILDER_MD,
    "map_update_module_design": MAP_UPDATE_MD,
    "vdb_query_module_design": VDB_QUERY_MD,
}


def main() -> None:
    DOCS_DIR.mkdir(parents=True, exist_ok=True)
    for stem, markdown in DOCUMENTS.items():
        md_path = DOCS_DIR / f"{stem}.md"
        pdf_path = DOCS_DIR / f"{stem}.pdf"
        md_path.write_text(markdown.strip() + "\n", encoding="utf-8")
        write_pdf(markdown, pdf_path)
        print(f"wrote {md_path}")
        print(f"wrote {pdf_path}")


if __name__ == "__main__":
    main()
