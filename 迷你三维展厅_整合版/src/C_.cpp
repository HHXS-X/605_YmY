// 模块 C：交互式光照与阴影实现
// 负责人：杨铭远

#include "C_.h"
#include "B_.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace lighting {
namespace {

m3d::Vec3 clampColor(const m3d::Vec3& c) {
    return m3d::Vec3(m3d::clampf(c.x, 0.0f, 1.0f),
                     m3d::clampf(c.y, 0.0f, 1.0f),
                     m3d::clampf(c.z, 0.0f, 1.0f));
}

} // namespace

void buildShadowCamera(ShadowMap& shadowMap, const scene::Light& light) {
    shadowMap.view = m3d::Mat4::lookAt(light.position, light.target, light.up);
    const float aspect = (shadowMap.height > 0)
                             ? static_cast<float>(shadowMap.width) /
                                   static_cast<float>(shadowMap.height)
                             : 1.0f;
    shadowMap.projection = m3d::Mat4::perspective(
        m3d::radians(light.shadowFovDegrees), aspect,
        light.shadowNear, light.shadowFar);
    shadowMap.lightPosition = light.position;
    shadowMap.lightTarget = light.target;
    shadowMap.lightUp = light.up;
    shadowMap.nearPlane = light.shadowNear;
    shadowMap.farPlane = light.shadowFar;
}

bool initShadowMap(ShadowMap& shadowMap, int width, int height) {
    if (width <= 0 || height <= 0) return false;
    shadowMap.width = width;
    shadowMap.height = height;
    shadowMap.depth.assign(static_cast<std::size_t>(width) * height,
                           std::numeric_limits<float>::infinity());
    shadowMap.valid = false;
    shadowMap.generation = 0;
    return true;
}

void freeShadowMap(ShadowMap& shadowMap) {
    shadowMap.depth.clear();
    shadowMap.width = 0;
    shadowMap.height = 0;
    shadowMap.valid = false;
}

float linearizeDepth(float ndcDepth, float nearPlane, float farPlane) {
    // 透视矩阵：ndcZ = (f+n)/(f-n) - 2fn/((f-n)*d)，d 为沿视线方向的线性距离。
    // 反解得 d = 2fn / ((f+n) - ndcZ*(f-n))。n、f 为正。
    const float denom = (farPlane + nearPlane) - ndcDepth * (farPlane - nearPlane);
    if (std::fabs(denom) < 1.0e-12f) return farPlane;
    const float d = (2.0f * farPlane * nearPlane) / denom;
    return (d > 0.0f) ? d : 0.0f;
}

float lightSpaceLinearDepth(const m3d::Vec3& positionWorld, const ShadowMap& shadowMap) {
    const m3d::Vec3 p = shadowMap.view.transformPoint(positionWorld);
    return -p.z; // 相机看向 -Z
}

bool probeShadowMap(const m3d::Vec3& positionWorld,
                    const ShadowMap& shadowMap,
                    ShadowProbe& probe,
                    float bias) {
    probe = ShadowProbe{};
    probe.bias = bias;

    if (!shadowMap.valid || shadowMap.width <= 0 || shadowMap.height <= 0 ||
        shadowMap.depth.empty()) {
        return false;
    }

    const m3d::Vec4 clip = shadowMap.projection *
                           (shadowMap.view * m3d::Vec4(positionWorld.x, positionWorld.y,
                                                       positionWorld.z, 1.0f));
    if (clip.w <= 1.0e-8f) return false;

    const m3d::Vec3 ndc(clip.x / clip.w, clip.y / clip.w, clip.z / clip.w);
    if (ndc.x < -1.0f || ndc.x > 1.0f ||
        ndc.y < -1.0f || ndc.y > 1.0f ||
        ndc.z < -1.0f || ndc.z > 1.0f) {
        return false;
    }

    probe.u = ndc.x * 0.5f + 0.5f;
    probe.v = ndc.y * 0.5f + 0.5f;

    const int sx = std::clamp(static_cast<int>(probe.u * shadowMap.width),
                              0, shadowMap.width - 1);
    const int sy = std::clamp(static_cast<int>((1.0f - probe.v) * shadowMap.height),
                              0, shadowMap.height - 1);
    probe.sampleX = sx;
    probe.sampleY = sy;
    probe.receiverNdcDepth = ndc.z;
    probe.storedNdcDepth = shadowMap.depth[static_cast<std::size_t>(sy) * shadowMap.width + sx];
    probe.receiverLinearDepth = linearizeDepth(probe.receiverNdcDepth,
                                               shadowMap.nearPlane, shadowMap.farPlane);
    probe.storedLinearDepth = std::isfinite(probe.storedNdcDepth)
                                  ? linearizeDepth(probe.storedNdcDepth,
                                                   shadowMap.nearPlane, shadowMap.farPlane)
                                  : std::numeric_limits<float>::infinity();

    probe.valid = true;
    probe.shadowed = std::isfinite(probe.storedNdcDepth) &&
                     probe.receiverLinearDepth > probe.storedLinearDepth + bias;
    return true;
}

bool shadowTest(const m3d::Vec3& positionWorld,
                const ShadowMap& shadowMap,
                float bias) {
    ShadowProbe probe;
    if (!probeShadowMap(positionWorld, shadowMap, probe, bias)) return false;
    return probe.shadowed;
}

void renderShadowMap(ShadowMap& shadowMap,
                     const std::vector<scene::Object>& objects,
                     const scene::Light& light) {
    if (shadowMap.width <= 0 || shadowMap.height <= 0) return;

    buildShadowCamera(shadowMap, light);

    b::FrameBuffer depthTarget;
    depthTarget.resize(shadowMap.width, shadowMap.height);
    depthTarget.clear(0xFF000000u, std::numeric_limits<float>::infinity());

    b::RasterOptions options;
    options.cullMode = b::CullMode::None; // 阴影图只需要最近深度，closed mesh 两面都写也可
    options.depthTest = true;

    const auto depthOnlyShader = [](const b::Fragment&) {
        return m3d::Vec3(0.0f, 0.0f, 0.0f);
    };

    for (const scene::Object& object : objects) {
        if (!object.visible || !object.castShadow || object.isLightMarker) continue;
        if (object.mesh.empty()) continue;

        const m3d::GeometryStageResult stage =
            m3d::runGeometryStage(object.mesh, object.model,
                                  shadowMap.view, shadowMap.projection);
        for (const m3d::ClipTriangle& tri : stage.triangles) {
            const b::ScreenVertex v0 =
                b::projectClipVertex(tri.v[0], shadowMap.width, shadowMap.height);
            const b::ScreenVertex v1 =
                b::projectClipVertex(tri.v[1], shadowMap.width, shadowMap.height);
            const b::ScreenVertex v2 =
                b::projectClipVertex(tri.v[2], shadowMap.width, shadowMap.height);
            b::rasterizeTriangle(depthTarget, v0, v1, v2, depthOnlyShader, options);
        }
    }

    shadowMap.depth = std::move(depthTarget.depth);
    shadowMap.valid = true;
    ++shadowMap.generation;
}

m3d::Vec3 computeLighting(const m3d::Vec3& positionWorld,
                          const m3d::Vec3& normalWorld,
                          const m3d::Vec3& viewDirection,
                          const scene::Material& material,
                          const scene::Light& light,
                          float shadowFactor) {
    // 1) 灯光方向（表面点 -> 光源）与观察方向
    const m3d::Vec3 lightDir = m3d::normalized(light.position - positionWorld);
    const m3d::Vec3 normal = m3d::normalized(normalWorld);
    const m3d::Vec3 viewDir = m3d::normalized(viewDirection);
    const float shadow = m3d::clampf(shadowFactor, 0.0f, 1.0f);

    // 2) 环境光（不受阴影影响）
    m3d::Vec3 color = scene::multiply(material.diffuse, light.ambient);

    // 3) 漫反射：只有朝向光源的一面有贡献
    const float ndotl = m3d::dot(normal, lightDir);
    const float diffuseFactor = (ndotl > 0.0f) ? ndotl : 0.0f;
    color += scene::multiply(material.diffuse, light.diffuse) *
             (diffuseFactor * light.intensity * shadow);

    // 4) 镜面高光：R = 2(N·L)N - L
    if (diffuseFactor > 0.0f) {
        const m3d::Vec3 reflectDir =
            m3d::normalized(normal * (2.0f * ndotl) - lightDir);
        const float rdotv = std::max(0.0f, m3d::dot(reflectDir, viewDir));
        const float shininess = std::max(1.0f, material.shininess);
        const float specFactor = std::pow(rdotv, shininess);
        color += scene::multiply(material.specular, light.specular) *
                 (specFactor * light.intensity * shadow);
    }

    // 5) 自发光（灯泡、指示灯等）
    color += material.emissive;

    return clampColor(color);
}

m3d::Vec3 shadeFlat(const m3d::Vec3& triangleCenterPosition,
                    const m3d::Vec3& triangleNormal,
                    const m3d::Vec3& viewDirection,
                    const scene::Material& material,
                    const scene::Light& light,
                    float shadowFactor) {
    return computeLighting(triangleCenterPosition, triangleNormal, viewDirection,
                           material, light, shadowFactor);
}

m3d::Vec3 shadeGouraudVertex(const m3d::Vec3& vertexPosition,
                             const m3d::Vec3& vertexNormal,
                             const m3d::Vec3& viewDirection,
                             const scene::Material& material,
                             const scene::Light& light,
                             float shadowFactor) {
    return computeLighting(vertexPosition, vertexNormal, viewDirection,
                           material, light, shadowFactor);
}

m3d::Vec3 shadePhongPixel(const m3d::Vec3& pixelPositionWorld,
                          const m3d::Vec3& interpolatedNormal,
                          const m3d::Vec3& viewDirection,
                          const scene::Material& material,
                          const scene::Light& light,
                          float shadowFactor) {
    return computeLighting(pixelPositionWorld, interpolatedNormal, viewDirection,
                           material, light, shadowFactor);
}

} // namespace lighting
