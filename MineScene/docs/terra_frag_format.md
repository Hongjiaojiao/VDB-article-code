# Terra `.frag` Format Notes

本文档记录对 DJI Terra `Block?.frag` 文件的进一步逆向结果，基于下面两套数据交叉验证：

- `terra_ply`
- `terra_ply_rgb`

配套验证工具：

- [tools/inspect_terra_frag.py](/home/bilin/src/MineScene/msv2.0/tools/inspect_terra_frag.py)

注意：

- 本文档不是官方格式规范
- 文中会明确区分“高置信度结论”和“仍属推断的部分”

## 结论摘要

`Block?.frag` 不是纹理文件，也不是完整几何文件。  
它更像是 **Terra 为单个 block 构建的块内 fragment 索引结构**，描述了：

- block 被拆成多少个 fragment
- 每个 fragment 的空间尺度信息
- 每个 fragment 关联的一组 `PLY face index`

目前高置信度可以确认：

- 文件是 little-endian
- 头部固定为 `u32 version` + `u32 fragment_count`
- 每个 fragment 后跟 6 个 `float`
- 后半段整数表依次是：
  - `fragment_ids`
  - `face_ref_counts`
  - `face_ref_total`
  - `face_ref_pool`
- `face_ref_pool` 中存的是 `PLY face index`
- `face_ref_pool` 在当前样本中 **不重复**
- 每个 fragment 内的 `face_ref` 基本按升序排列，且通常只形成 `1 ~ 2` 个连续区间
- `terra_ply` 和 `terra_ply_rgb` 对应 block 的 `.frag` 内容一致

目前仍不能完全确认：

- 前 3 个 `float` 是否就是“与 PLY 同一坐标系下的精确 bbox center”
- 它们也可能是 Terra 内部另一个局部坐标系下的 fragment anchor / center-like 值

## 样本范围

在 `terra_ply_rgb` 中共统计到：

- `34` 个 `.frag` 文件
- `version` 取值始终为 `256`
- `fragment_count` 范围为 `0 .. 52`
- 其中 `9` 个 block 的 `fragment_count == 0`

例如：

```text
Block10.frag -> version=256, fragment_count=0, file_size=8
Block11.frag -> version=256, fragment_count=45, file_size=7944
Block16.frag -> version=256, fragment_count=52, file_size=5392
```

全体样本的粗统计：

- 平均 `fragment_count` 约为 `11.24`
- 平均 `face_ref_total` 约为 `292.15`
- `face_ref_total / ply_face_count` 平均约为 `0.095%`
- 最大占比约为 `0.2915%`

这进一步说明 `.frag` 里的几何引用是**高度稀疏**的。

## 二进制布局

当前逆向出的结构如下，均为 **little-endian**：

```text
struct TerraFragFile
{
    u32 version;
    u32 fragment_count;

    FragmentRecord fragments[fragment_count];

    u32 fragment_ids[fragment_count];
    u32 face_ref_counts[fragment_count];
    u32 face_ref_total;
    u32 face_ref_pool[face_ref_total];
}

struct FragmentRecord
{
    f32 p0;
    f32 p1;
    f32 p2;
    f32 s0;
    f32 s1;
    f32 s2;
}
```

其中：

- `s0/s1/s2` 已较高置信度可视为 3 个轴向的半尺寸
- `p0/p1/p2` 是 fragment 的位置参数，但其精确几何含义仍需谨慎表述

## 字段说明

### `version`

当前样本里固定为 `256`。

高置信度判断：

- 这是文件格式版本号或固定 schema id
- 可以作为合法性检查条件

当前没有证据表明它携带更多业务语义。

### `fragment_count`

当前 block 内 fragment 的数量。

例如：

- `Block10.frag` 为 `0`
- `Block11.frag` 为 `45`
- `Block16.frag` 为 `52`

当 `fragment_count == 0` 时，文件通常只有 8 字节：

```text
u32 version = 256
u32 fragment_count = 0
```

这说明：

- “空 `.frag`” 是合法情况
- 它表示该 block 没有额外 fragment 数据

### 每个 fragment 的 6 个 `float`

布局是：

```text
(p0, p1, p2, s0, s1, s2)
```

#### 后 3 个值：`s0/s1/s2`

这是目前最有把握的部分。

把 `face_ref_pool` 中引用到的 `PLY face` 顶点取出后，重新计算它们的 AABB，可观察到：

- 用这些面算出的 bbox half extent
- 与 `.frag` 记录的 `s0/s1/s2`
- 在当前样本中高度一致

因此可以高置信度认为：

```text
(s0, s1, s2) ~= fragment 的轴向半尺寸
```

这 3 个值在高效渲染中的直接意义是：

- 可立即构造 fragment 的 AABB
- 可用于视锥裁剪
- 可用于拾取/框选预筛
- 可作为块内 streaming / 调度的空间边界

#### 前 3 个值：`p0/p1/p2`

这一组值**不能再像旧版本文档那样直接断言为“精确 bbox center”**。

进一步验证后发现：

- 对同一 block 内多个 fragment 来说
- `PLY` 引用面重新计算得到的 bbox center
- 与 `.frag` 里的 `(p0, p1, p2)` 之间存在明显偏差

例如 `Block11`：

- `bbox_center - (p0,p1,p2)` 的平均值约为：
  - `(+0.1755, -0.0096, +0.0021)`
- 但标准差约为：
  - `(0.1318, 0.0859, 0.0016)`

这说明：

- 它们和真实 bbox center 是相关的
- 但不是“同一坐标系下可直接一一相等”的值

因此当前更稳妥的表述是：

```text
(p0, p1, p2) 是 fragment 的位置参数 / center-like 参数
```

它很可能是：

- Terra 内部某个局部坐标系下的 fragment 中心
- 或 fragment 的 anchor / representative center

但目前**没有足够证据**把它直接写死成：

- 精确几何 bbox center

在高效渲染里，这组值即使不完全等于精确几何中心，也仍然可能有价值：

- 作为 fragment 的代表位置
- 作为排序 key
- 作为流式加载、LOD 或可见性评估时的“近似位置参数”

但因为其几何语义未完全坐实，不建议把它单独作为精确裁剪或精确碰撞判断依据。

### `fragment_ids`

长度为 `fragment_count` 的 `u32` 数组。

当前样本中始终是：

```text
2, 3, 4, ..., fragment_count + 1
```

例如 `fragment_count = 45` 时：

```text
2..46
```

高置信度判断：

- 这是 Terra 内部使用的 fragment / node id

当前用途：

- 结构合法性校验

当前未发现它和几何/排序/纹理存在直接业务关联。

在高效渲染里，它更像是：

- 内部节点 id
- 或稳定 fragment 编号

适合做：

- 调试输出
- 运行时索引

不适合单独推导几何关系。

### `face_ref_counts`

长度为 `fragment_count` 的 `u32` 数组。

每个元素表示：

- 该 fragment 在 `face_ref_pool` 中拥有多少个 `PLY face index`

例如：

```text
face_ref_counts = [6, 10, 8, 94, ...]
```

含义是：

- fragment 0 关联 6 个 face
- fragment 1 关联 10 个 face
- fragment 2 关联 8 个 face
- fragment 3 关联 94 个 face

当前样本里，`face_ref_counts` 的意义在渲染上非常直接：

- 它给出了每个 fragment 的“代表面数量”
- 可以粗略反映 fragment 的复杂度
- 也可以作为调度优先级或构建自定义 proxy mesh 时的工作量估计

### `face_ref_total`

这是所有 `face_ref_counts` 之和。

已验证关系：

```text
sum(face_ref_counts) == face_ref_total == len(face_ref_pool)
```

例如：

- `Block11.frag`
  - `fragment_count = 45`
  - `face_ref_total = 1623`

在高效渲染里，这个值的意义是：

- 可以预估 `.frag` 代表面总规模
- 可快速判断当前 block 的 proxy/index 结构有多稀疏
- 可帮助决定是否值得为该 block 单独生成自定义 fragment proxy

### `face_ref_pool`

这是一个连续的 `u32` face 索引池。

访问方式：

```text
fragment 0 -> pool[0 : count[0]]
fragment 1 -> pool[count[0] : count[0] + count[1]]
...
```

高置信度判断：

- 这些索引确实是 `Block?.ply` 中的 face 序号
- 它们不是 vertex index，也不是 texture index

进一步验证得到的新结论：

- 在当前样本中，`face_ref_pool` **没有重复**
- 也就是每个 face ref 只属于一个 fragment
- 在每个 fragment 内部，`face_ref` 基本按升序排列
- 并且通常只形成 `1 ~ 2` 个连续区间，而不是完全随机分布

这说明 `.frag` 至少在“代表面层面”上是一个 **按 fragment 划分的互斥 face 采样集**。

这也是目前最接近“高效渲染意义”的一部分：

- `face_ref_pool` 很像 fragment 到完整 `PLY` 的稀疏索引桥梁
- 它不够拿来直接画完整远景
- 但足够拿来做：
  - fragment seed faces
  - fragment 到完整 mesh 的自动切分起点
  - 交互预筛
  - 自定义 fragment proxy mesh 的构建入口

## 与 `PLY` 的关系

`.frag` 不包含完整几何。  
完整几何仍然在 `Block?.ply` 中。

例如：

- `Block11.ply` 有 `636331` 个 face
- `Block11.frag` 中所有 fragment 总共只引用 `1623` 个 face

再结合其他 block 的统计，可以得到：

- `.frag` 引用面数量通常只占完整 `PLY face` 的极小比例
- 面积占比也非常低，大约在 `0.1% ~ 0.2%` 量级

因此 `.frag` 更像：

- fragment 的索引样本面
- 代表性面集
- Terra 内部的块内加速结构

而不是：

- 完整低模
- 完整远景代理网格

更准确地说，它更像：

- **块内 fragment 的空间索引**
- **fragment 到完整 PLY 的稀疏代表面映射**

## 高置信度结论

下面这些结论目前可以认为较稳：

- `.frag` 是 Terra 的块内 fragment 索引结构
- 后 3 个 `float` 与 fragment 的轴向半尺寸强相关
- 后半段整数表的结构是：
  - `fragment_ids`
  - `face_ref_counts`
  - `face_ref_total`
  - `face_ref_pool`
- `face_ref_pool` 存的是 `PLY face index`
- `face_ref_pool` 在样本里不重复
- `.frag` 在 `terra_ply` 和 `terra_ply_rgb` 中一致

## 仍未完全确认的点

下面这些点当前仍应视为推断，而不是结论：

- 前 3 个 `float` 的精确语义
  - 它们显然是 fragment 位置参数
  - 但尚不能写死为“与 PLY 完全同坐标系下的精确 bbox center”

- `fragment_ids` 的真实业务用途
  - 当前只看出它像内部节点编号

- Terra 在自身软件中如何使用这些代表面
  - 目前更像“fragment 到完整 PLY 的索引样本”
  - 但还不能断言它是用于预览、LOD、裁剪还是多者兼有

## 工程意义

从工程角度，`.frag` 最值得利用的不是“直接拿代表面去画完整远景”，而是：

- 用它提供 fragment 粒度的分区信息
- 用它提供 fragment 的代表性 face 种子
- 用它帮助把完整 `PLY` 的三角面自动归属到各个 fragment

更适合的用途是：

- fragment 级索引
- fragment 级调度提示
- fragment 级拾取/框选预筛
- 作为“从完整 PLY 反推 fragment 完整面集”的 seed 数据

而不是直接当成：

- 完整远景 LOD mesh

## 各字段在高效渲染中的作用

这一节把“结构意义”和“渲染意义”对应起来。

### `version`

渲染作用：

- 几乎没有直接渲染价值
- 主要用于格式识别和容错

### `fragment_count`

渲染作用：

- 决定 block 内可细分到多少个 fragment
- 是后续做 fragment 级裁剪、缓存、拾取、LOD 的粒度上限

### `(s0, s1, s2)`

渲染作用：

- 最直接的块内空间边界数据
- 可用于：
  - 视锥裁剪
  - 屏幕空间覆盖估计
  - fragment 级调度
  - picking/box selection 的第一层预筛

### `(p0, p1, p2)`

渲染作用：

- 更适合作为“位置提示”而非精确几何中心
- 可用于：
  - fragment 排序
  - 距离评估
  - 调度启发式

不建议直接用于：

- 精确几何拟合
- 精确 AABB 重建

### `fragment_ids`

渲染作用：

- 稳定索引
- 调试/日志/运行时映射

### `face_ref_counts`

渲染作用：

- 估计 fragment 复杂度
- 可作为构建自定义 fragment proxy 时的成本参考
- 可作为优先级权重

### `face_ref_pool`

渲染作用：

- 这是 `.frag` 最有价值的部分之一
- 它把 fragment 和完整 `PLY face` 连接起来

直接用途：

- 作为 fragment 的 seed faces
- 作为从完整 `PLY` 自动切分 fragment 的起点
- 作为交互预筛的代表面集合

局限：

- 太稀疏，不足以直接替代完整远景渲染

## 对高效渲染的最稳妥解释

基于目前证据，`.frag` 更适合支撑的是：

1. **块内索引**
   - 把一个大 block 再拆成多个 fragment

2. **粗粒度可见性与调度**
   - 用 fragment 的空间参数决定“先处理哪块”

3. **完整 PLY 的二次切分**
   - 用 `face_ref_pool` 作为 seed
   - 再从完整 `PLY` 中扩展/归属更多 face

不适合直接承担的是：

1. **完整远景代理显示**
2. **无孔洞低模**
3. **完整替代真实贴图网格**

## 参考命令

查看单个 block：

```bash
python3 tools/inspect_terra_frag.py \
  /home/bilin/src/MineScene/data/openpit/terra_ply_rgb/Block11/Block11.frag \
  --ply /home/bilin/src/MineScene/data/openpit/terra_ply_rgb/Block11/Block11.ply \
  --limit 8
```

这会输出：

- `version`
- `fragment_count`
- `face_ref_total`
- 每个 fragment 的 6 个 `float`
- 对应 face 数量与索引范围
- 与 `PLY` 的粗对照结果
