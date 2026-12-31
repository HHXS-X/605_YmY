// ============================================================================
// 公共场景数据结构（A/B/C/D 四个模块共同使用）
//
// 本文件不属于任何一位同学的个人模块，它把四个人原先各自的：
//   m3d::Mesh / m3d::Mat4（A）
//   b::Texture2D / b::FrameBuffer（B）
//   lighting::PointLight / Material（C）
//   D 的相机与场景状态
// 统一到一个 Scene 里。模块间不再猜彼此的结构：
//   A: Mesh + 模型矩阵  -> ClipTriangle
//   B: ClipTriangle     -> ScreenVertex -> 帧缓冲
//   C: 光照/阴影        -> 线性 RGB + ShadowMap
//   D: 相机路径、2D 界面、CPU 光追 -> 共用 Scene
// ============================================================================

#pragma once
#ifndef MINI_GALLERY_SCENE_H
#define MINI_GALLERY_SCENE_H

#include "A_.hpp"
#include "B_.hpp"

#include <memory>
#include <string>
#include <vector>

namespace scene {

// 线性空间与显示空间（sRGB）互转。算术光照在线性空间完成，写帧缓冲前再编码。
inline float srgbChannelToLinear(float c) {
    if (c <= 0.04045f) return c / 12.92f;
    return std::pow((c + 0.055f) / 1.055f, 2.4f);
}

inline float linearChannelToSrgb(float c) {
    c = m3d::clampf(c, 0.0f, 1.0f);
    if (c <= 0.0031308f) return c * 12.92f;
    return 1.055f * std::pow(c, 1.0f / 2.4f) - 0.055f;
}

inline m3d::Vec3 srgbToLinear(const m3d::Vec3& c) {
    return m3d::Vec3(srgbChannelToLinear(c.x),
                     srgbChannelToLinear(c.y),
                     srgbChannelToLinear(c.z));
}

inline m3d::Vec3 linearToSrgb(const m3d::Vec3& c) {
    return m3d::Vec3(linearChannelToSrgb(c.x),
                     linearChannelToSrgb(c.y),
                     linearChannelToSrgb(c.z));
}

inline m3d::Vec3 multiply(const m3d::Vec3& a, const m3d::Vec3& b) {
    return m3d::Vec3(a.x * b.x, a.y * b.y, a.z * b.z);
}

// ----------------------------------------------------------------------------
// 材质：颜色均为线性光。纹理的 Kd 会在采样时再乘上去。
// ----------------------------------------------------------------------------
struct Material {
    m3d::Vec3 diffuse{0.75f, 0.75f, 0.75f};
    m3d::Vec3 specular{0.20f, 0.20f, 0.20f};
    float shininess = 32.0f;
    float reflectivity = 0.0f;          // CPU 光追的一次镜面反射权重
    m3d::Vec3 emissive{0.0f, 0.0f, 0.0f};
    std::shared_ptr<b::Texture2D> texture;
    float uvScaleU = 1.0f;
    float uvScaleV = 1.0f;

    // 返回片元/顶点的线性反照率（Kd * 纹理）。
    m3d::Vec3 albedo(const m3d::Vec2& uv) const {
        if (!texture || !texture->valid()) return diffuse;
        return multiply(diffuse, texture->sampleLinear(uv.x * uvScaleU, uv.y * uvScaleV));
    }
};

// ----------------------------------------------------------------------------
// 场景物体：一个 Mesh + 一个模型矩阵 + 一组按 OBJ materialIndex 索引的材质。
// ----------------------------------------------------------------------------
struct Object {
    std::string name;
    m3d::Mesh mesh;
    m3d::Mat4 model;
    std::vector<Material> materials;
    std::vector<std::string> materialNames; // 与 materials 一一对应，便于日志/实验记录

    bool visible = true;
    bool castShadow = true;     // 是否进入光源深度图
    bool isLightMarker = false; // 发光小球：不进阴影图，也不参与阴影射线遮挡
    bool doubleSided = false;   // 若为 true，绘制时关闭背面剔除

    const Material& materialFor(int index) const {
        if (materials.empty()) {
            static const Material fallback;
            return fallback;
        }
        if (index < 0 || index >= static_cast<int>(materials.size())) return materials[0];
        return materials[static_cast<std::size_t>(index)];
    }
};

struct Light {
    m3d::Vec3 position{1.15f, 2.35f, 0.85f};
    m3d::Vec3 target{0.0f, 0.75f, 0.0f};
    m3d::Vec3 up{0.0f, 1.0f, 0.0f};

    // 线性光；环境项也放在这里，避免再引入第二套全局光参数。
    m3d::Vec3 ambient{0.17f, 0.19f, 0.22f};
    m3d::Vec3 diffuse{1.0f, 0.94f, 0.84f};
    m3d::Vec3 specular{1.0f, 0.95f, 0.87f};
    float intensity = 1.0f;

    // 点光源视角的透视阴影图相机参数
    float shadowFovDegrees = 100.0f;
    float shadowNear = 0.15f;
    float shadowFar = 20.0f;
};

struct Scene {
    std::vector<Object> objects;
    Light light;

    int floorIndex = -1;
    int canopyIndex = -1;
    int blockerIndex = -1;
    int lightMarkerIndex = -1;
    int posterIndex = -1;
    std::vector<int> exhibitIndices;

    float roomHalfWidth = 5.2f;
    float roomHalfDepth = 5.2f;
};

} // namespace scene

#endif // MINI_GALLERY_SCENE_H
