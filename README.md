# 《迷你三维展厅》PBL —— 模块 A：几何与模型管线

- 负责人：**童昊喆**
- 模块：**A 几何与模型管线**
- 语言/标准：C++17
- 开发环境：Visual Studio 2022（MSVC 19.44 已实测）
- 任务来源：《迷你三维展厅》PBL 任务书、开题计划书第三节

## 1. 模块负责内容

按开题计划书，模块 A 负责：

1. **OBJ 模型解析**：按“面 + 角点属性（位置、法线、UV）”组织。
2. **自由曲面采样生成**：Bezier 及 B 样条，采样密度可调。
3. **几何变换、视点变换、投影变换**。
4. **视景体裁剪**。

模块 A 不做：背面剔除、光栅化、深度缓冲、纹理采样、局部光照、阴影、屏幕映射、漫游路径和 CPU 光追（分别属于 B/C/D，见开题计划书分工表）。

模块 A 的输出 `ClipTriangle` 直接交给 B/C：B 做透视除法、屏幕映射、背面剔除、光栅化、深度和纹理；C 用 `worldPosition`、`worldNormal`、`uv` 做光照和阴影。

## 快速开始：单头文件版本（推荐给 main）

全部声明和实现已经合并成一个自包含头文件：[m3d_module_a.hpp](m3d_module_a.hpp)。把它放到 `main.cpp` 同目录，只写：

```cpp
#include "m3d_module_a.hpp"

int main() {
    m3d::ObjLoadResult obj = m3d::loadObj("assets/exhibit.obj");
    if (!obj.success()) return 1;

    m3d::Mat4 view = m3d::Mat4::lookAt(
        m3d::Vec3(0.0f, 2.0f, 5.0f),
        m3d::Vec3(0.0f, 1.0f, 0.0f),
        m3d::Vec3(0.0f, 1.0f, 0.0f));
    m3d::Mat4 projection = m3d::Mat4::perspective(
        m3d::radians(60.0f), 16.0f / 9.0f, 0.1f, 100.0f);

    std::vector<m3d::ClipEvent> events;
    m3d::GeometryStageResult result = m3d::runGeometryStage(
        obj.mesh, m3d::Mat4::identity(), view, projection, &events);

    // result.triangles 就是模块 A 交给 B/C 的 ClipTriangle 列表。
    return result.triangles.empty() ? 1 : 0;
}
```

要点：

- 单头文件自包含、无第三方依赖；所有实现都带 `inline`，**可被多个 `.cpp` 同时包含**（已额外做过两个翻译单元的编译/链接验证）。
- 使用单头文件时，**不要再编译 `src/*.cpp` 或链接 `m3d_geometry`**，两种用法二选一。
- 语言标准 C++17；MSVC 建议加 `/utf-8`。头文件内部已经避开 `windows.h` 的 `min/max` 宏。
- 可视化示例见 [examples/header_only_main.cpp](examples/header_only_main.cpp)，实测输出见 [docs/module_a_header_only_log.txt](docs/module_a_header_only_log.txt)。
- 单头文件由 [tools/make_single_header.py](tools/make_single_header.py) 从 `include/m3d/*.hpp` 和 `src/*.cpp` 合并生成；改完模块源码后运行 `python tools/make_single_header.py` 重新生成即可。

## 分享材料

- Word 版：[模块A_函数与实现说明.docx](docs/模块A_函数与实现说明.docx)（22 页，可直接编辑）
- PDF 版：[模块A_函数与实现说明.pdf](docs/模块A_函数与实现说明.pdf)（适合直接发送 / 打印）

文档按“数据流 → 数据结构 → 数学与矩阵 → OBJ → 曲面 → 裁剪 → 管线 → 实验 1 → 测试 → 分享答辩”展开，包含逐函数的效果 / 输入输出 / 实现要点、关键公式、两张示意图和常见问题。Word 和 PDF 由 [tools/make_module_a_doc.py](tools/make_module_a_doc.py) 生成；图片由 [tools/make_module_a_figures.py](tools/make_module_a_figures.py) 生成。

## 2. 目录结构

```text
Mini3DHall_ModuleA/
├─ m3d_module_a.hpp         单头文件版（推荐给 main，可直接复制走）
├─ include/m3d/
│  ├─ math.hpp              向量、Mat4、normalMatrix
│  ├─ mesh.hpp              Vertex / Triangle / Mesh
│  ├─ obj_loader.hpp        OBJ 解析接口
│  ├─ surface.hpp           SurfaceGrid 与网格三角化
│  ├─ bezier_surface.hpp    双三次 Bezier 曲面片
│  ├─ bspline_surface.hpp   张量积 B 样条曲面
│  ├─ clipping.hpp          视景体裁剪、ClipVertex / ClipEvent / ClipStats
│  └─ pipeline.hpp          模块 A 主入口
├─ src/                     对应实现
├─ demo/module_a_demo.cpp   演示 + 实验 1 的近平面裁剪日志
├─ examples/header_only_main.cpp  只 include 单头文件的最小示例
├─ tools/make_single_header.py   由源文件重新生成单头文件
├─ tests/module_a_tests.cpp 442 项自测
├─ docs/                    实测日志、分享文档、示意图
├─ CMakeLists.txt
└─ README.md
```

## 3. 编译与运行（VS 2022）

### 3.1 命令行

在 “Developer PowerShell for VS 2022”（或已安装 cmake 的终端）中，进入本目录：

```powershell
cmake -S . -B build -G "Visual Studio 17 2022" -A x64
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure

.\build\bin\Release\module_a_tests.exe
.\build\bin\Release\module_a_demo.exe
.\build\bin\Release\module_a_header_only_example.exe
```

如果 `cmake` 不在 PATH，可用 VS 自带的：

```text
C:\Program Files\Microsoft Visual Studio\2022\Community\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe
```

### 3.2 在 Visual Studio 里打开

- 直接打开本目录（VS 的“打开本地文件夹”会识别 `CMakeLists.txt`），或者
- 打开 `build/Mini3DHall_ModuleA.sln`，启动项目设为 `module_a_demo`。

我已经在本机用 **MSVC 19.44 / Release** 构建并运行：

- 单元测试：**442 checks, 0 failures**，日志见 [docs/module_a_test_log.txt](docs/module_a_test_log.txt)
- demo 输出：见 [docs/module_a_demo_log.txt](docs/module_a_demo_log.txt)
- 单头文件最小示例（不链接 `m3d_geometry`）：见 [docs/module_a_header_only_log.txt](docs/module_a_header_only_log.txt)

### 3.3 合并进小组工程

两种用法二选一：

1. **单头文件（最省事，推荐给 main）**：把 `m3d_module_a.hpp` 复制到 `main.cpp` 同目录，写 `#include "m3d_module_a.hpp"`。不要再编译 `src/*.cpp`，也不要链接 `m3d_geometry`。
2. **模块化工程**：把 `src/*.cpp` 加入工程，把 `include` 目录加入包含目录，链接 `m3d_geometry` 或直接编译这些源文件。

两种方式都要保证：

- C++ 语言标准：C++17
- MSVC：编译选项加 `/utf-8`（本模块源码含中文注释）
- 无第三方库依赖

`CMakeLists.txt` 里已经把库、demo、测试和单头文件示例拆开，可直接参考。

## 4. 数据结构与模块接口

### 4.1 模型网格

```cpp
struct Vertex {
    Vec3 position;   // 模型空间位置
    Vec3 normal;     // 法线（单位向量）
    Vec2 uv;         // 纹理坐标
};

struct Triangle {
    Vertex v[3];         // 三个角点，各自有自己的位置/法线/UV
    int materialIndex;   // usemtl 名称下标；-1 表示未指定
};

struct Mesh {
    std::string name;
    std::vector<Triangle> triangles;
};
```

一个 `Triangle` 保存三个角点属性，而不是只保存三个位置，所以能表达 OBJ 的硬边、UV 接缝和不同面上的不同法线。`materialIndex` 对应 `ObjLoadResult::materialNames` 的下标，B/C 可以据此选纹理或材质参数。

### 4.2 模块 A 主流程

```text
Mesh（模型空间，顶点含 position/normal/uv）
  │  model 矩阵 + normalMatrix(model)
  ▼
世界空间
  │  view 矩阵（lookAt）
  ▼
视图空间
  │  projection 矩阵（perspective / orthographic）
  ▼
齐次裁剪空间
  │  六平面 Sutherland-Hodgman 裁剪
  ▼
std::vector<ClipTriangle>（交给模块 B/C）
```

主入口：

```cpp
m3d::GeometryStageResult result =
    m3d::runGeometryStage(mesh, model, view, projection, &events);
```

`result.triangles` 是裁剪后的三角形，`result.stats` 是统计。`events` 可选，记录每个新生成顶点（实验 1 用）。

也可以分开调用：

```cpp
std::vector<m3d::ClipTriangle> pre =
    m3d::transformMesh(mesh, model, view, projection);   // 只变换到裁剪空间
std::vector<m3d::ClipTriangle> out =
    m3d::clipTriangles(pre, &stats, &events);            // 再做六平面裁剪
```

### 4.3 裁剪顶点

```cpp
struct ClipVertex {
    Vec4 clipPosition;   // 齐次裁剪坐标 (x,y,z,w)
    Vec3 worldPosition;  // 世界空间位置（供光照/阴影使用）
    Vec3 worldNormal;    // 世界空间法线
    Vec2 uv;             // 纹理坐标
};

struct ClipTriangle {
    ClipVertex v[3];
    int materialIndex;
};
```

约定：

- 齐次裁剪空间：`-w <= x <= w`、`-w <= y <= w`、`-w <= z <= w`。
- 屏幕映射、背面剔除、光栅化、深度由 B 完成。
- B 对 `clipPosition` 做透视除法得到 NDC；对 `worldPosition`、`uv` 等属性应做**透视校正插值**（插值 `attr/w` 和 `1/w` 再相除），不是简单的屏幕空间线性插值。
- `worldNormal` 在裁剪生成新顶点时已归一化；经过透视校正插值后建议再归一化一次。
- `materialIndex` 原样传递，不要丢失。

## 5. 坐标与矩阵约定

- 列向量：`p' = M * p`。
- `Mat4` 的 16 个 float 按**列主序**存储：`at(row, col) = m[col * 4 + row]`，与 OpenGL 布局一致。
- 视图空间沿 **-Z** 观察。
- 投影是 OpenGL 风格：近平面映射到 NDC `z=-1`，远平面映射到 `z=+1`。
- 右手坐标系；世界坐标的“上方向”由场景自己定，demo 用 Y 向上。
- OBJ 的 `vt` 的 V 坐标**没有翻转**，保持文件原值；B 采样纹理时按自己纹理约定处理。
- 自由曲面的法线是 `normalize(∂P/∂u × ∂P/∂v)`。若场景 Y 向上，想让曲面法线朝 +Y，可把控制网格安排成 u 沿 +Z、v 沿 +X（`Z × X = Y`），demo 的展台就是这样做的。默认 Bezier 曲面片在 z=0 平面、u 沿 X、v 沿 Y，法线朝 +Z。
- 自由曲面每个格子的三角形绕序与法线一致；OBJ 保留文件原始绕序。背面剔除开关交给 B。

## 6. 关键实现说明

### 6.1 OBJ 解析

- 支持 `v`、`vt`、`vn`、`f`。
- `f` 支持 `v`、`v/vt`、`v//vn`、`v/vt/vn`。
- 支持负索引（相对当前已经读到的元素个数）。
- 多边形按扇形三角化：`(0,1,2), (0,2,3), ...`。
- 支持 UTF-8 BOM、CRLF、注释 `#`。
- `usemtl` 只记录材质名与下标；不解析 `.mtl`。
- 缺少法线时，用该面的几何法线补成逐面平坦法线（`ObjLoadOptions::computeMissingNormals` 可关）。
- 缺少 UV 时补 `(0,0)`。
- 读取失败或索引越界时在 `error` 里给出带行号的说明，不越界访问。
- Windows 下额外提供 `loadObj(const std::wstring&)`，避免中文目录路径问题。

限制：不处理反斜杠续行、`s` 平滑组、`mtllib`/`.mtl` 内容、`vp`/`l`/`p`；凹多边形按扇形三角化可能不合理。课程常用的导出网格（三角形/四边形）没有问题。

### 6.2 Bezier 曲面

控制网格 4x4，索引 `control[iu * 4 + iv]`，u 对应 iu、v 对应 iv。

```text
P(u,v) = Σ_i Σ_j B_i^3(u) B_j^3(v) P_ij
B0=(1-t)^3, B1=3t(1-t)^2, B2=3t^2(1-t), B3=t^3
```

- 采样密度：`segU`、`segV`，每方向至少 1 段；输出的三角形数为 `2 * segU * segV`。
- 偏导用 Bernstein 导数解析计算，法线 = `normalize(∂P/∂u × ∂P/∂v)`。
- `sample()` 返回规则网格，顶点带解析法线和 `uv=(u,v)`。
- `tessellate()` 返回 `Mesh`，可直接与 OBJ 网格走同一套管线。

demo 里同一块展台用 4x4→32 个三角形、8x8→128 个、16x16→512 个，说明细分密度可调。

### 6.3 B 样条曲面

- 支持 `degreeU/degreeV`、`controlU/controlV` 的任意张量积控制网格（次数 >= 1）。
- 节点向量采用 clamped uniform（两端重节点），所以曲面经过四角控制点，u/v ∈ [0,1]。
- 求值用 `findSpan` + Cox-de Boor 递推的 `basisFunctions`。
- 偏导用“降次控制点”公式：对 u 求导时

```text
Q_ij = p * (P_{i+1,j} - P_ij) / (U_{i+p+1} - U_{i+1})
```

次数降为 p-1，节点向量去掉首尾各一个节点，再按同样方式求值。

- 4x4 三次 B 样条与同控制网格的双三次 Bezier 完全等价；demo 打印的最大差为 0.0000，测试里有逐点比对。
- 非法控制网格会让 `valid()` 返回 false，采样结果为空，不会越界。

### 6.4 变换

- `Mat4::translation/scaling/rotationX/Y/Z/rotation(axis, angle)`：模型变换。任意轴旋转用 Rodrigues 公式。
- `Mat4::lookAt(eye, target, up)`：视点变换。
- `Mat4::perspective(fovy, aspect, near, far)`、`Mat4::orthographic(...)`：投影变换。
- `Mat4::inverted()`：高斯-约当求逆（奇异时返回单位矩阵）。
- `normalMatrix(model)`：法线矩阵 = 模型矩阵左上 3x3 的逆转置。非等比缩放时必须用法线矩阵，不能直接用模型矩阵乘 3x3。

### 6.5 视景体裁剪

六个平面（OpenGL 裁剪空间）：

| 平面 | 条件是 | 有符号距离 |
|---|---|---|
| Near | `z >= -w` | `d = z + w` |
| Far | `z <= w` | `d = w - z` |
| Left | `x >= -w` | `d = x + w` |
| Right | `x <= w` | `d = w - x` |
| Bottom | `y >= -w` | `d = y + w` |
| Top | `y <= w` | `d = w - y` |

裁剪顺序：Near、Far、Left、Right、Bottom、Top。对每条边 S→E：

```text
dS = signedDistance(S, plane)
dE = signedDistance(E, plane)
t  = dS / (dS - dE)
新顶点 = lerp(S, E, t)
```

新顶点属性：

```text
clipPosition  = S.clipPosition  + t * (E.clipPosition  - S.clipPosition)
worldPosition = S.worldPosition + t * (E.worldPosition - S.worldPosition)
uv            = S.uv            + t * (E.uv            - S.uv)
worldNormal   = normalize(S.worldNormal + t * (E.worldNormal - S.worldNormal))
```

- 这个 `t` 同时就是三维边上 S→E 的参数：投影变换对像空间是线性的，齐次坐标做同样的线性插值后，交点仍在平面上，属性也按同一条边的比例变化。
- 裁剪完的凸多边形用扇形三角化。
- 交点在端点（t≈0 或 t≈1）时跳过新顶点，避免重复/退化三角形。
- 原始不相邻三角形在公共边上会各生成一次新顶点，不做顶点焊接；属性值一致即可，光栅化不受影响。
- `ClipStats` 统计输入/输出三角形、生成顶点数、各平面生成数、被完全裁掉的数量等。
- `ClipEvent` 记录“哪个平面、新顶点的全部属性”，用于实验 1 的日志。

## 7. 实验 1 支持（几何与纹理）

demo 里的展板是一块在 Z 方向倾斜的带纹理面：

- 下边 `z=0.3`、`y=0.5`、UV 的 v=0；
- 上边 `z=-0.5`、`y=2.5`、UV 的 v=1；
- 相机沿 -Z 观察，只移动相机，模型/纹理/灯不动。

近平面取 2.0，相机近时 `eye=(0,1.5,2.2)`：

- 近平面在世界空间的 `z = eye.z - near = 2.2 - 2.0 = 0.2`。
- 下边 `z=0.3` 在近平面后面，上边 `z=-0.5` 在近平面前面。
- 边上交点参数：
  `t = (z下 - z近) / (z下 - z上) = (0.3 - 0.2) / (0.3 - (-0.5)) = 0.125`。
- 新顶点位置：`y = 0.5 + 0.125 * (2.5-0.5) = 0.75`，`z = 0.2`。
- 新顶点 UV：`v = 0 + 0.125 * (1-0) = 0.125`。

demo 实测：

```text
camera close eye=(0,1.5,2.2)
input=2 output=3 generated=4 fullyClipped=0 trianglesCut=2
event[0] plane=near uv=(1.0000, 0.1250) world=(1.5000, 0.7500, 0.2000)
event[1] plane=near uv=(0.1250, 0.1250) world=(-1.1250, 0.7500, 0.2000)
event[2] plane=near uv=(0.1250, 0.1250) world=(-1.1250, 0.7500, 0.2000)
event[3] plane=near uv=(0.0000, 0.1250) world=(-1.5000, 0.7500, 0.2000)

camera far eye=(0,1.5,4.0)
input=2 output=2 generated=0 fullyClipped=0 trianglesCut=0
```

解释：

- 展板 4 个角点被三角化成 2 个三角形。
- 最近时两个三角形都被近平面切；其中一个“1 个角点在平面内”切成 3 个顶点（1 个三角形），另一个“2 个角点在平面内”切成 4 个顶点（扇形分成 2 个三角形），所以是 `2 -> 3` 个三角形、生成 4 个新顶点。
- 两个三角形共享对角线，因此对角线上同一个新顶点会被各自生成一次，日志里出现一条重复记录 `(-1.125, 0.75, 0.2)`，这是正常的。
- 相机退到 `z=4.0` 后，展板所有点的深度都大于 near，不再裁剪，`generated=0`。

投影后如何在屏幕上恢复纹理坐标（B 模块负责的部分）：

- 新顶点的 UV 已经在上面的插值中生成，并存进 `ClipVertex`。
- 对 `clipPosition` 做透视除法得到 NDC，再经视口变换得到屏幕坐标。
- B 在三角形内做透视校正插值：对每个属性插值 `attr/w` 和 `1/w`，再用前者除以后者。这样屏幕上每个像素恢复出的 UV 与三维表面上的 UV 一致，而不是屏幕空间的错误线性插值。

> 本次 demo 只能提供几何/裁剪数据和日志；最终实验 1 的渲染截图需要 B/C 的纹理与光照画面配合。`docs/module_a_demo_log.txt` 可作为“新顶点 + UV + 前后 camera”的计算证据。

## 8. 模块 A 抽问速记

### 8.1 输入/输出

| 功能 | 输入 | 输出 |
|---|---|---|
| OBJ 解析 | `.obj` 文件/流 | `Mesh`（三角形 + 每角点位置/法线/UV + 材质下标） |
| 曲面采样 | 4x4 控制点数组 / B 样条控制网格 + `segU/segV` | `SurfaceGrid` / `Mesh` |
| 变换 | 模型、`model`、`view`、`projection` | 裁剪空间 `ClipTriangle` |
| 视景体裁剪 | 裁剪空间三角形 | 裁剪后的三角形列表 + 统计/事件 |

### 8.2 最容易被打断重写的地方

1. **Bernstein 基与导数**：`B0=(1-t)^3`、`B1=3t(1-t)^2`、`B2=3t^2(1-t)`、`B3=t^3`；导数逐项对 t 求导。
2. **B 样条基**：`N_{i,0}=1`（在区间内），`N_{i,p}` 用 Cox-de Boor 递推；`findSpan` 找 u 所在节点区间。
3. **投影矩阵**：`f=1/tan(fovy/2)`，`m00=f/aspect`、`m11=f`、`m22=(far+near)/(near-far)`、`m23=-1`、`m32=2*far*near/(near-far)`；列主序存储。
4. **lookAt**：`f=normalize(target-eye)`、`s=normalize(cross(f,up))`、`u=cross(s,f)`，三行分别是 `s,u,-f`，平移是 `-dot(s,eye), -dot(u,eye), dot(f,eye)`。
5. **法线矩阵**：模型矩阵 3x3 求逆再转置；非等比缩放必须这样。
6. **裁剪**：六个平面的 `d` 公式；`t=dS/(dS-dE)`；位置、世界坐标、UV 线性插值，法线插值后归一化；裁剪后凸多边形扇形三角化。
7. **OBJ 负索引**：`idx<0` 时解析为 `count+idx`；`idx>0` 时减 1；越界报错。

### 8.3 数据流一句话

```text
OBJ/曲面 → Mesh（面+角点属性） → 模型/视点/投影变换 → 六平面裁剪 → ClipTriangle → B/C
```

## 9. 已知边界与可以继续扩展的点

- 本模块不处理渲染，所以没有窗口/GL/纹理图片解码；这些是 B/C/D 的职责。
- 自由曲面采用 clamped uniform 节点向量，没有暴露任意自定义节点向量接口；如课程要求自定义节点，可在 `BSplineSurface` 构造后再加一个 `setKnots`。
- Bezier 曲面片固定双三次（4x4）；需要非三次时可改用 `BSplineSurface`。
- OBJ 的凹多边形只做扇形三角化；如需严格处理凹多边形，需要再加耳切三角化。
- 公共边裁剪不做顶点焊接；对 CPU 软渲染没有影响，但会增加少量三角形。
- 大规模网格的 OBJ 解析目前是单遍 `std::istringstream` 解析，课程规模足够；超大型模型可换更快的解析器。

## 10. 实测记录

- 编译器：MSVC 19.44.35215.0（VS 2022 Community），x64，Release
- 单元测试：442 项检查全部通过（见 [docs/module_a_test_log.txt](docs/module_a_test_log.txt)）
- demo：见 [docs/module_a_demo_log.txt](docs/module_a_demo_log.txt)
- CTest：2/2 通过（模块自测 + 单头文件示例）
- 单头文件最小示例：见 [docs/module_a_header_only_log.txt](docs/module_a_header_only_log.txt)
