// ============================================================================
// 《迷你三维展厅》PBL —— 模块 D：漫游、二维导航与 CPU 光追
// 负责人：叶江涛
//
// 职责：
//   1. 用闭合的三次 Bézier 曲线定义观察路线；能暂停、回到预设相机位置；
//   2. 用线段、圆、区域填充、二维仿射变换和裁剪绘制导航面板；
//   3. 从当前漫游帧冻结场景状态，用同一相机参数做 320x240 CPU 光追：
//      主射线求交 -> 直接光照 -> 可选的一次镜面反射（间接光）。
//
// 与其它模块的接口：
//   A: m3d::Vec3 / Mat4 / Mesh；
//   B: b::FrameBuffer（2D 叠加与光追都写同一个帧缓冲）；
//   C: lighting::computeLighting / lighting::shadowTest；
//   scene.h: CameraPath 之外的全部场景状态。
// ============================================================================

#pragma once
#ifndef MINI_GALLERY_ROAM_RAYTRACE_H
#define MINI_GALLERY_ROAM_RAYTRACE_H

#include "scene.h"

#include <string>
#include <vector>

namespace nav {

struct CameraState {
    m3d::Vec3 eye{0.0f, 1.55f, 4.0f};
    m3d::Vec3 target{0.0f, 1.05f, 0.0f};
    m3d::Vec3 up{0.0f, 1.0f, 0.0f};
    float fovYDegrees = 60.0f;
    float nearPlane = 0.15f;
    float farPlane = 60.0f;
    float aspect = 4.0f / 3.0f;
};

m3d::Mat4 viewMatrix(const CameraState& camera);
m3d::Mat4 projectionMatrix(const CameraState& camera);

// 闭合的三次 Bézier 漫游路线。t ∈ [0, 1) 绕一圈；四段首尾相连。
class CameraPath {
public:
    CameraPath();

    // 以 center 为中心，在 y=height 平面内绕一圈。分段数为 4 时就是四个
    // 四分之一椭圆的 Bézier 段；分段数更多时使用等角拼接。
    void buildClosedLoop(const m3d::Vec3& center,
                         float radiusX, float radiusZ,
                         float height,
                         int segments = 4);

    // 固定观察目标；默认指向展厅中心。
    void setLookTarget(const m3d::Vec3& target) { target_ = target; }
    const m3d::Vec3& lookTarget() const { return target_; }

    m3d::Vec3 eyeAt(float t) const;
    m3d::Vec3 targetAt(float t) const { (void)t; return target_; }

    CameraState cameraAt(float t, float aspect = 4.0f / 3.0f) const;

    // 采样成折线，供 2D 导航面板使用。
    std::vector<m3d::Vec3> samplePolyline(int samples) const;

    // 预设相机位置：1..4 对应 t = 0, 1/4, 1/2, 3/4（由 buildClosedLoop 填写）。
    const std::vector<float>& presets() const { return presets_; }
    void setPresets(std::vector<float> presets) { presets_ = std::move(presets); }

    // 鼠标点击小地图时：按世界 XZ 距离最近的点，返回对应 t。
    float nearestTByXZ(const m3d::Vec3& worldPoint) const;

    bool valid() const { return !segments_.empty(); }

private:
    struct Segment {
        m3d::Vec3 p0;
        m3d::Vec3 p1;
        m3d::Vec3 p2;
        m3d::Vec3 p3;
    };

    std::vector<Segment> segments_;
    m3d::Vec3 target_{0.0f, 1.05f, 0.0f};
    std::vector<float> presets_;
};

} // namespace nav

namespace overlay {

struct OverlayState {
    std::string modeLine;       // 顶栏第二行
    std::string detailLine;     // 顶栏第三行
    std::string hintLine;       // 底部提示
    std::string rayStatsLine;   // 光追模式下的统计
    int moveMode = 0;           // 0 无 / 1 光源 / 2 挡光物
    bool helpVisible = false;
    bool rayTraceMode = false;
    bool shadowMapView = false;
    bool tourPaused = false;
};

// 在最终帧缓冲上叠加 HUD 和小地图。route/相机标记/观察锥等全部由
// D 自己的 2D 线段、圆、区域填充、仿射变换与裁剪代码绘制。
void drawOverlay(b::FrameBuffer& frame,
                 const scene::Scene& scene,
                 const nav::CameraPath& path,
                 const nav::CameraState& camera,
                 float tourT,
                 const OverlayState& state);

// 小地图点击命中测试：屏幕像素 -> 世界 XZ。返回 false 表示点不在小地图内。
bool miniMapPixelToWorld(const scene::Scene& scene,
                         int frameWidth, int frameHeight,
                         int px, int py,
                         float& outX, float& outZ);

} // namespace overlay

namespace raytrace {

struct Options {
    int width = 320;
    int height = 240;
    bool indirect = false;   // 一次镜面反射（间接光）开关
    float epsilon = 1.0e-3f;
    int maxBounces = 1;      // 只允许一次反射；不要再递归
};

struct Stats {
    double seconds = 0.0;
    int width = 0;
    int height = 0;
    bool indirect = false;
    long long triangles = 0;
    long long objects = 0;
    long long primaryRays = 0;
    long long primaryHits = 0;
    long long shadowRays = 0;
    long long reflectionRays = 0;
    long long reflectionHits = 0;

    bool centerHit = false;
    int centerObject = -1;
    int centerMaterial = -1;
    float centerT = 0.0f;
    m3d::Vec3 centerPoint;
    m3d::Vec3 centerAlbedo;
    m3d::Vec3 centerRadiance;

    // 供实验 3 记录“一条发生变化的间接光路”
    bool reflectionSample = false;
    int reflectionObject = -1;
    int reflectionMaterial = -1;
    float reflectionT = 0.0f;
    m3d::Vec3 reflectionOrigin;
    m3d::Vec3 reflectionDirection;
    m3d::Vec3 reflectionPoint;
    m3d::Vec3 reflectionAlbedo;
    m3d::Vec3 reflectionRadiance;
};

// 冻结当前帧的相机与场景状态，渲染一张 width x height 的光追图。
// 输出帧缓冲的颜色已经是显示空间（sRGB），可直接显示/保存。
void render(const scene::Scene& scene,
            const nav::CameraState& camera,
            const Options& options,
            b::FrameBuffer& out,
            Stats* stats = nullptr);

} // namespace raytrace

#endif // MINI_GALLERY_ROAM_RAYTRACE_H
