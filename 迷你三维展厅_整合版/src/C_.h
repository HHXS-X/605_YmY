// ============================================================================
// 《迷你三维展厅》PBL —— 模块 C：交互式光照与阴影
// 负责人：杨铭远
//
// 职责：
//   1. Flat / Gouraud / Phong 三种着色模式（由 B 的光栅化器调用）；
//   2. 局部光照：环境光 + 漫反射 + 高光（Blinn-Phong 思路由原来的 R·V 实现保留）；
//   3. 阴影图：从点光源视角用 A+B 的 CPU 管线渲染深度图；
//   4. 阴影测试：世界坐标 -> 光源空间 -> 阴影图采样 -> 线性深度比较。
//
// 与原 C_.h 的差异：
//   * 原来自己定义的 Vec3 / Material / PointLight 与 A、scene 的 Vec3 冲突，
//     现在统一使用 m3d::Vec3 和 scene::Material / scene::Light；
//   * ShadowMap 改为 std::vector<float>，不再泄漏原始指针；
//   * renderShadowMap() / shadowTest() 补全了真正的实现。
// ============================================================================

#pragma once
#ifndef MINI_GALLERY_LIGHTING_H
#define MINI_GALLERY_LIGHTING_H

#include "A_.hpp"
#include "scene.h"

#include <vector>

namespace lighting {

// 方便组内继续按原头文件的习惯写代码
using PointLight = scene::Light;
using Material = scene::Material;

enum class ShadeMode {
    Flat = 0,
    Gouraud = 1,
    Phong = 2
};

inline const char* shadeModeName(ShadeMode mode) {
    switch (mode) {
        case ShadeMode::Flat: return "FLAT";
        case ShadeMode::Gouraud: return "GOURAUD";
        case ShadeMode::Phong: return "PHONG";
        default: return "?";
    }
}

// ----------------------------------------------------------------------------
// 阴影图
// depth 保存光源视角的 NDC z（-1 近 / +1 远 / +inf 空），与 B 的深度约定一致。
// 阴影测试时把 NDC z 还原为“沿光线方向的线性距离”（单位：世界单位），
// 这样 bias 的物理含义清楚，也方便按任务书示例记录光源空间深度。
// ----------------------------------------------------------------------------
struct ShadowMap {
    int width = 0;
    int height = 0;
    std::vector<float> depth;       // NDC z
    m3d::Mat4 view;                 // 光源视点矩阵
    m3d::Mat4 projection;           // 光源投影矩阵
    m3d::Vec3 lightPosition;
    m3d::Vec3 lightTarget;
    m3d::Vec3 lightUp;
    float nearPlane = 0.1f;
    float farPlane = 20.0f;
    bool valid = false;
    unsigned long long generation = 0;
};

// 构造阴影图相机参数（从点光源看向目标）。
void buildShadowCamera(ShadowMap& shadowMap, const scene::Light& light);

// 初始化/释放。init 只分配缓冲，真正的投影由 buildShadowCamera 设置。
bool initShadowMap(ShadowMap& shadowMap, int width, int height);
void freeShadowMap(ShadowMap& shadowMap);

// 世界坐标 -> 光源空间线性深度（沿光源视线方向的距离）。
float lightSpaceLinearDepth(const m3d::Vec3& positionWorld, const ShadowMap& shadowMap);

// 把光源 NDC z 还原为线性距离。
float linearizeDepth(float ndcDepth, float nearPlane, float farPlane);

// 使用 A（裁剪）+ B（光栅化）从光源视角渲染深度图。
// 只渲染 Object::visible && Object::castShadow && !Object::isLightMarker 的物体。
void renderShadowMap(ShadowMap& shadowMap,
                     const std::vector<scene::Object>& objects,
                     const scene::Light& light);

// 阴影测试：true = 被遮挡；false = 灯光可达。
// bias 是线性深度偏移，默认 0.05（与任务书示例的量级一致）。
bool shadowTest(const m3d::Vec3& positionWorld,
                const ShadowMap& shadowMap,
                float bias = 0.05f);

// 调试/实验 2 用：返回同一个点的采样坐标、接收点深度、阴影图深度、
// 以及按当前 bias 得到的遮挡判定。
struct ShadowProbe {
    bool valid = false;          // 该点在光源视锥和阴影图范围内
    bool shadowed = false;
    float u = 0.0f;
    float v = 0.0f;
    int sampleX = 0;
    int sampleY = 0;
    float receiverNdcDepth = 0.0f;
    float storedNdcDepth = 0.0f;
    float receiverLinearDepth = 0.0f;
    float storedLinearDepth = 0.0f;
    float bias = 0.05f;
};

bool probeShadowMap(const m3d::Vec3& positionWorld,
                    const ShadowMap& shadowMap,
                    ShadowProbe& probe,
                    float bias = 0.05f);

// ----------------------------------------------------------------------------
// 光照
// albedo 已由调用者乘好纹理（scene::Material::albedo(uv)），color 均为线性光。
// viewDirection 是表面点指向相机的向量（不要求预先归一化）。
// shadowFactor：0 = 完全阴影，1 = 灯光可达。
// ----------------------------------------------------------------------------
m3d::Vec3 computeLighting(const m3d::Vec3& positionWorld,
                          const m3d::Vec3& normalWorld,
                          const m3d::Vec3& viewDirection,
                          const scene::Material& material,
                          const scene::Light& light,
                          float shadowFactor);

// 三种着色入口。Flat/Gouraud/Phong 的差别真正体现在“在哪里求光照”。
m3d::Vec3 shadeFlat(const m3d::Vec3& triangleCenterPosition,
                    const m3d::Vec3& triangleNormal,
                    const m3d::Vec3& viewDirection,
                    const scene::Material& material,
                    const scene::Light& light,
                    float shadowFactor);

m3d::Vec3 shadeGouraudVertex(const m3d::Vec3& vertexPosition,
                             const m3d::Vec3& vertexNormal,
                             const m3d::Vec3& viewDirection,
                             const scene::Material& material,
                             const scene::Light& light,
                             float shadowFactor);

m3d::Vec3 shadePhongPixel(const m3d::Vec3& pixelPositionWorld,
                          const m3d::Vec3& interpolatedNormal,
                          const m3d::Vec3& viewDirection,
                          const scene::Material& material,
                          const scene::Light& light,
                          float shadowFactor);

} // namespace lighting

#endif // MINI_GALLERY_LIGHTING_H
