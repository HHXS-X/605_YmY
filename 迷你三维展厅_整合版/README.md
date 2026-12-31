# 迷你三维展厅 · CPU 软渲染整合版

课程：计算机图形学 PBL  
小组：童昊喆（A）、缪信宇（B）、杨铭远（C）、叶江涛（D）  
主题：**日常设计 · 光影展厅**  
工程位置：本目录（整合版，保留了 A/B/C/D 四个模块的分工）

![展厅 Phong 着色](screenshots/01_hall_phong.png)

## 1. 先跑起来

环境：Windows 10/11 + Visual Studio 2022（C++ 桌面开发工具）。没有使用 freeglut/OpenGL，窗口和像素输出使用 **Windows GDI**，符合任务书“OpenGL/GLUT 或 Windows GDI”。

三种运行方式：

1. 直接运行目录中的 `MiniGallery.exe`。
2. 双击 `build.bat`，它自动查找 Visual Studio 2022 的 MSVC 工具链，重新编译 `MiniGallery.exe`。
3. 用 Visual Studio 2022 打开 `MiniGallery.sln`，选择 `Release|x64` 或 `Debug|x64` 直接生成。
4. 在 x64 Native Tools Command Prompt 中手动编译：

```bat
if not exist build mkdir build
cl /nologo /std:c++17 /O2 /EHsc /utf-8 /D_CRT_SECURE_NO_WARNINGS /I src ^
   src\main.cpp src\A_.cpp src\B_.cpp src\C_.cpp src\D_.cpp ^
   /Fe:MiniGallery.exe /Fo:build\ /link user32.lib gdi32.lib
```

`build.bat` 不需要手工设置 PATH。编译产物和资源目录放在一起，程序按 exe 所在目录向上查找 `assets/`，因此工程放在中文目录下也可以运行（资源读取和截图保存均使用宽字符路径）。

### 自动生成演示图

```bat
MiniGallery.exe --demo
```

会在 `screenshots/` 生成：

| 文件 | 内容 |
|---|---|
| `01_hall_phong.png` | 默认相机位置，Phong 着色，带 HUD |
| `02_hall_flat.png` | Flat 逐面着色 |
| `03_hall_gouraud.png` | Gouraud 逐顶点着色 |
| `04_hall_clean.png` | 不带 HUD 的干净画面 |
| `05_light_depth_map.png` | 从点光源看的深度图（1024×1024） |
| `06_raytrace_direct.png` | 320×240 CPU 光追，只算直接光照 |
| `07_raytrace_indirect.png` | 同样的相机和场景，开启一次镜面反射 |
| `08_hall_rear_view.png` | 沿 Bezier 路线绕到展厅后半圈 |
| `09_blocker_moved.png` | 移动挡光物后的阴影变化 |
| `10_help.png` | 按键帮助面板 |

`--smoke` 用于验证窗口路径，例如：

```bat
MiniGallery.exe --smoke screenshots/window_test.png
```

## 2. 操作

| 按键 | 作用 |
|---|---|
| `SPACE` | 暂停/继续沿 Bezier 观展路线自动漫游 |
| `1` `2` `3` `4` | 回到路线的四个预设相机位置 |
| `F1` / `F2` / `F3` | Flat / Gouraud / Phong 三种着色 |
| `F4` | 阴影计算开/关 |
| `V` | 彩色画面 ↔ 光源深度图 |
| `T` | 从当前漫游帧冻结相机状态，进入 320×240 CPU 光追；再按返回光栅画面 |
| `I` | 光追模式下切换一次镜面反射（间接光） |
| `L` | 循环选择可移动对象：无 → 光源 → 挡光物 |
| 方向键 | 移动所选对象（X/Z 方向） |
| `PgUp` / `PgDn` | 移动所选对象（Y 方向） |
| `[` / `]` | 自由曲面展棚细分密度降低/升高（4×4 到 40×40） |
| `S` | 保存当前最终帧为 PNG（含 HUD）；配合 `O` 可保存干净画面 |
| `O` | 显示/隐藏所有 HUD 和 2D 导航 |
| `H` | 帮助面板 |
| 鼠标左键小地图 | 跳到路线上距离最近的位置（等效于到指定相机位置） |
| `ESC` | 退出 |

控制台会同步输出日志，例如阴影图重建、光源/挡光物坐标、着色模式、光追统计等，可用于实验记录。

## 3. 场景与默认参数

- **三个 OBJ 展品**（均带 MTL，来自 Kenney Furniture Kit，CC0）：
  - 复古电视 `televisionVintage.obj`
  - 现代单椅 `chairModernFrameCushion.obj`
  - 盆栽 `pottedPlant.obj`
- **自由曲面**：一块 4×4 控制点的三次 Bézier 展棚（`m3d::BezierPatch`），双面三角化；默认 12×12 采样，`[`/`]` 可调。它既用到了课程曲面算法，也参与光照、阴影和纹理映射。
- **带纹理的接影面**：11.2m×11.2m 的地板，使用程序生成的 terrazzo 纹理，所有展品、挡光物和展棚的阴影都落在上面。
- **纹理**：三张由 `tools/make_textures.py` 生成的 PNG：
  - `floor_terrazzo.png`
  - `poster_gallery.png`（前后两面墙上的展厅海报）
  - `canopy_lantern.png`（展棚下表面的灯罩式花纹）
- **光源**：点光源，默认位置 `(1.15, 2.35, 0.85)`，可移动；阴影图相机参数为 fov 130°、near 0.15、far 20，阴影图分辨率 1024×1024。
- **挡光物**：悬在灯下的小方板，默认位置 `(0.70, 1.95, 0.55)`，可移动；它会产生可观察的实时阴影。
- **相机路线**：闭合三次 Bézier 环线，半径 3.75m，相机高度 1.55m，42 秒一圈；四个预设点分别在 0、1/4、1/2、3/4 处。目标点 `(0, 1.15, 0)`。
- **墙面**：四面墙 + 顶棚；后墙和前墙各挂一张海报，左墙有一块镜面面板（在 CPU 光追中能产生镜面反射）。

## 4. 代码结构与分工

保留原计划书的四人模块分工，代码位置与接口做了统一：

| 模块 | 负责人 | 文件 | 内容 |
|---|---|---|---|
| A | 童昊喆 | `src/A_.hpp`、`src/A_.cpp` | `A_.hpp` 只放类型与接口声明，`A_.cpp` 放 Mat4、OBJ 解析（面 + 角点属性）、Bezier / B 样条曲面、视景体裁剪和 `ClipTriangle` 输出 |
| B | 缪信宇 | `src/B_.hpp`、`src/B_.cpp` | 帧缓冲、三角形光栅化、深度、背面剔除、透视校正插值、双线性纹理、截图导出 |
| C | 杨铭远 | `src/C_.h`、`src/C_.cpp` | Flat/Gouraud/Phong 光照、阴影图渲染、阴影测试、深度探针 |
| D | 叶江涛 | `src/D_.h`、`src/D_.cpp` | Bézier 相机路线、预设相机、2D 导航面板、CPU 光线追踪 |
| 公共 | 四人共用 | `src/scene.h` | 统一 `scene::Material / Object / Light / Scene` |
| 集成 | main | `src/main.cpp` | 场景搭建、Windows GDI 窗口、按键、把四个模块串起来 |

### 对齐后的接口

```
A  （Mesh, model, view, projection）
        ↓  m3d::runGeometryStage
   ClipTriangle：齐次裁剪坐标 + 世界坐标 + 世界法线 + UV + materialIndex
        ↓  B::projectClipVertex（透视除法、y 翻转、视口）
   ScreenVertex（屏幕坐标、NDC z、1/w、UV/法线/世界位置）
        ↓  B::rasterizeTriangle（深度测试 + 透视校正插值）
   片元回调
        ↓  C::shadeFlat / shadeGouraudVertex / shadePhongPixel
   线性 RGB →（gamma）→ B::packColor 写入帧缓冲
```

- **A → B**：统一使用 `m3d::Vec2 / Vec3 / Mat4`。B 原来的 `cg::Vec2 / Vec3` 已全部替换，不再需要不存在的 `math.h`。
- **B → C**：B 负责覆盖、深度和属性插值，C 只负责“给一个片元算光照”；纹理采样在片元回调里完成，因此 Flat/Gouraud/Phong 切换不会把纹理一起丢掉。
- **C → 场景**：C 的 `ShadowMap` 用 A 的裁剪 + B 的光栅化从光源视角生成；`shadowTest()` 把 NDC z 还原为线性深度再比较 bias（默认 0.05）。
- **D → 全部**：D 的相机路线和光追都读取同一个 `scene::Scene`；按 `T` 时冻结当前相机和场景状态，因此光追图与漫游画面可以按同一相机对照。
- **main → 窗口**：GDI 只负责窗口、消息和把 CPU 帧缓冲 `StretchDIBits` 到屏幕；没有调用任何 OpenGL 三维函数。

### Flat / Gouraud / Phong

- **Flat**：每个三角形用面中心、面法线、固定阴影因子算一次光照；纹理仍在片元里采样。
- **Gouraud**：每个顶点算光照，三角形内对顶点色做透视校正插值，纹理在片元阶段采样。
- **Phong**：法线逐片元插值，逐片元重算法向光照；纹理逐片元采样。

### 阴影图与阴影测试

- 从点光源位置调用 A 的裁剪 + B 的光栅化，得到 1024×1024 的 NDC 深度图。
- 阴影测试映射到光源屏幕坐标，读取最近深度，还原为线性距离，比较 `receiver > stored + 0.05`。
- 光源/挡光物移动、展棚细分变化会把阴影图标记为 dirty，下一次渲染前重建。
- `V` 键显示按线性深度着色的光源深度图；近处亮、远处暗、空像素黑。

### CPU 光追

- 从当前漫游帧冻结 `nav::CameraState`，分辨率 320×240，按同一 fov/aspect/near/far 生成主射线。
- 主射线：AABB 粗筛 + Möller–Trumbore 三角形求交，取最近交点。
- 直接光照：到点光源做阴影射线，再调用与光栅相同的 C 光照函数。
- 间接光：一次镜面反射（对抛光地面/左墙镜面/金属材质按 `reflectivity` 加权），不做多次递归。
- 日志会输出中心像素的命中对象/材质、相机深度（射线参数 t）、反照率、光源空间线性深度，以及 C 的阴影图探针结果（u/v、NDC 深度、线性深度、bias、是否被遮挡）。
- 左右对比：`06_raytrace_direct.png` 与 `07_raytrace_indirect.png`，可以看到地面开始出现展品、海报和展棚的反射。

### 2D 导航

`D_.cpp` 中自己实现了：
- 线段 DDA 绘制、圆（扫描线填充）、多边形扫描线填充；
- 2D 仿射变换（世界 XZ → 小地图，以及挡光物旋转 45° 的菱形标记）；
- Liang–Barsky 线段裁剪、Sutherland–Hodgman 多边形裁剪；
- 小地图上的路线、预设点、观察锥、展品、光源、挡光物和当前相机标记。

## 5. 这个整合版修复了什么

- B 原来写成“被 include 的 .cpp”，而且没有纹理加载、没有 `math.h`。现在分成 `B_.hpp`（栅格化/纹理接口）和 `B_.cpp`（stb 解码、PNG 导出），接口统一为 `m3d` 类型。
- C 原来只有接口壳：`ShadowMap` 用裸指针、`renderShadowMap` 和 `shadowTest` 为空，且自带一套 `Vec3` 和 `Material`。现在统一到 `scene.h`，并用 A+B 真的生成阴影图、完成阴影测试。
- D 原来只是 `GLUT` 红绿蓝三角形测试。现在实现了 Bézier 路线、小地图、CPU 光追和直接/间接光切换。
- A 的解析器、曲面、裁剪逻辑保持原样。原先约 1900 行的“单头文件版”拆成 `A_.hpp` 声明（约 525 行）和 `A_.cpp` 实现（约 1390 行），少了头内大量 `inline` 重复展开，其他模块包含 A 时也不必再解析一遍 OBJ/曲面/矩阵实现。
- 补充了统一场景、OBJ/MTL 加载、三个 OBJ 展品、三张纹理、灯光/挡光物参数和 `main`。
- 统一了颜色空间：MTL/贴图按 sRGB 解码到线性空间做光照，写帧缓冲前再做显示编码。

## 6. 素材与第三方代码

- OBJ + MTL：Kenney Furniture Kit 2.0（CC0），官网 <https://kenney.nl/assets/furniture-kit>。使用 `televisionVintage`、`chairModernFrameCushion`、`pottedPlant` 三个模型及其 MTL；原始素材包内的 `License.txt` 已复制到 `assets/models/LICENSE_Kenney.txt`。
- 纹理：`tools/make_textures.py` 用 numpy/Pillow 生成，没有外部纹理版权问题。
- 图像读写：`src/stb_image.h`（v2.34）、`src/stb_image_write.h`（v1.19），public domain/MIT，见 <https://github.com/nothings/stb>。
- HUD 字体：`src/font8x8_basic.h`（Daniel Hepper，Public Domain，基本 8×8 ASCII 点阵）。
- 更详细的来源记录见 `docs/素材来源.md`。

## 7. 当前边界

这个版本的目标是先把“同一场景的 CPU 光栅化 + 阴影 + 纹理 + 漫游 + CPU 光追”整条主链跑通，并保留 A/B/C/D 的分工。任务书里的三个对照实验还没有做成三个自动脚本：

- 实验 1 需要的近裁剪相机运动和 `ClipEvent` 逐边记录，A 模块已经提供 `ClipEvent` 数据，但当前交互相机只走 Bezier 环线；实验 1 还需要再加一个“沿视线逼近纹理面”的专用相机。
- 实验 2 可以用 `T` 在当前暂停的相机位置抓取中心点阴影探针，再移动挡光物复测；但还没有做成“固定一个指定像素，前后两次输出 CSV 记录”的自动实验。
- 实验 3 可以直接用 `T` → `I` 的 06/07 图与日志，已经有直接光/一次镜面反射的对照和反射射线记录。

这些边界不影响展厅主程序的编译与运行；后续补实验脚本时，不需要改 A/B/C/D 的接口，只需要在 main 或一个实验专用入口里驱动场景状态。
