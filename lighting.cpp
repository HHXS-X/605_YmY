// lighting.cpp
// @杨：C 光照与阴影模块实现
// 对应头文件：lighting.h

#include "lighting.h"

#include <algorithm>
#include <limits>

// ========== 向量工具函数实现 ==========

Vec3 vec3Add(const Vec3& a, const Vec3& b)
{
    Vec3 result;
    result.x = a.x + b.x;
    result.y = a.y + b.y;
    result.z = a.z + b.z;
    return result;
}

Vec3 vec3Sub(const Vec3& a, const Vec3& b)
{
    Vec3 result;
    result.x = a.x - b.x;
    result.y = a.y - b.y;
    result.z = a.z - b.z;
    return result;
}

Vec3 vec3MulScalar(const Vec3& v, float s)
{
    Vec3 result;
    result.x = v.x * s;
    result.y = v.y * s;
    result.z = v.z * s;
    return result;
}

float vec3Dot(const Vec3& a, const Vec3& b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

Vec3 vec3Cross(const Vec3& a, const Vec3& b)
{
    Vec3 result;
    result.x = a.y * b.z - a.z * b.y;
    result.y = a.z * b.x - a.x * b.z;
    result.z = a.x * b.y - a.y * b.x;
    return result;
}

Vec3 vec3Normalize(const Vec3& v)
{
    float length = std::sqrt(vec3Dot(v, v));
    if (length < 1e-8f)
    {
        // 零向量直接返回，避免除零
        Vec3 zero = { 0.0f, 0.0f, 0.0f };
        return zero;
    }
    return vec3MulScalar(v, 1.0f / length);
}

Vec3 vec3Clamp01(const Vec3& v)
{
    Vec3 result;
    result.x = std::max(0.0f, std::min(1.0f, v.x));
    result.y = std::max(0.0f, std::min(1.0f, v.y));
    result.z = std::max(0.0f, std::min(1.0f, v.z));
    return result;
}

// ========== 基础光照计算 ==========
// 标准 Phong 光照模型：环境光 + 漫反射(Lambert) + 镜面高光(Blinn-Phong 思路)

Vec3 computePhongLighting(const Vec3& positionWorld,
    const Vec3& normalWorld,
    const Vec3& viewDirection,
    const PointLight& light,
    const Material& mat)
{
    // 1. 光线方向：从片元指向光源
    Vec3 lightDir = vec3Sub(light.position, positionWorld);
    lightDir = vec3Normalize(lightDir);

    Vec3 normal = vec3Normalize(normalWorld);
    Vec3 viewDir = vec3Normalize(viewDirection);

    // 2. 环境光
    Vec3 ambient;
    ambient.x = mat.diffuseColor.x * light.ambientColor.x;
    ambient.y = mat.diffuseColor.y * light.ambientColor.y;
    ambient.z = mat.diffuseColor.z * light.ambientColor.z;

    // 3. 漫反射：N·L，点积为负说明背光，漫反射取 0
    float NdotL = vec3Dot(normal, lightDir);
    float diffuseFactor = std::max(0.0f, NdotL);

    Vec3 diffuse;
    diffuse.x = mat.diffuseColor.x * light.diffuseColor.x * diffuseFactor;
    diffuse.y = mat.diffuseColor.y * light.diffuseColor.y * diffuseFactor;
    diffuse.z = mat.diffuseColor.z * light.diffuseColor.z * diffuseFactor;

    // 4. 镜面高光：反射方向 R，R·V 取正后做 shininess 次幂
    // R = 2(N·L)N - L
    Vec3 reflectDir = vec3Sub(vec3MulScalar(normal, 2.0f * NdotL), lightDir);
    reflectDir = vec3Normalize(reflectDir);

    float RdotV = std::max(0.0f, vec3Dot(reflectDir, viewDir));
    float specularFactor = std::pow(RdotV, mat.shininess);

    Vec3 specular;
    specular.x = mat.specularColor.x * light.specularColor.x * specularFactor;
    specular.y = mat.specularColor.y * light.specularColor.y * specularFactor;
    specular.z = mat.specularColor.z * light.specularColor.z * specularFactor;

    // 5. 合成：环境 + 漫反射 + 高光，截断到 [0,1]
    Vec3 color;
    color.x = ambient.x + diffuse.x + specular.x;
    color.y = ambient.y + diffuse.y + specular.y;
    color.z = ambient.z + diffuse.z + specular.z;
    return vec3Clamp01(color);
}

// ========== 三种着色模式入口 ==========

Vec3 shadeFlat(const Vec3& triangleCenterPos,
    const Vec3& triangleNormal,
    const Vec3& viewDirection,
    const PointLight& light,
    const Material& mat)
{
    // Flat：整个三角形用中心位置 + 统一法向算一次颜色
    return computePhongLighting(triangleCenterPos, triangleNormal,
        viewDirection, light, mat);
}

Vec3 shadeGouraudVertex(const Vec3& vertexPos,
    const Vec3& vertexNormal,
    const Vec3& viewDirection,
    const PointLight& light,
    const Material& mat)
{
    // Gouraud：每个顶点独立算一次光照颜色，片元颜色由光栅做线性插值
    return computePhongLighting(vertexPos, vertexNormal,
        viewDirection, light, mat);
}

Vec3 shadePhongPixel(const Vec3& pixelPosWorld,
    const Vec3& interpolatedNormal,
    const Vec3& viewDirection,
    const PointLight& light,
    const Material& mat)
{
    // Phong：法向量已插值到当前像素，逐像素重新算光照
    return computePhongLighting(pixelPosWorld, interpolatedNormal,
        viewDirection, light, mat);
}

// ========== 阴影相关 ==========

void initShadowMap(ShadowMap& shadowMap, int width, int height)
{
    shadowMap.shadowWidth = width;
    shadowMap.shadowHeight = height;
    shadowMap.isValid = false;

    // 深度缓冲初始化为无穷大（最远）
    shadowMap.depthBuffer = new float[width * height];
    for (int i = 0; i < width * height; i++)
    {
        shadowMap.depthBuffer[i] = std::numeric_limits<float>::max();
    }
}

void renderShadowMap(ShadowMap& shadowMap, const PointLight& light)
{
    // 接口预留：后续接入几何/光栅模块后，
    // 从光源位置构建光源视图矩阵 + 投影矩阵，遍历场景中所有可投影物体，
    // 把每个片元在光源空间的深度写入 shadowMap.depthBuffer。
    // 完成后置 shadowMap.isValid = true。
    (void)shadowMap;
    (void)light;
}

bool shadowTest(const Vec3& positionWorld,
    const PointLight& light,
    const ShadowMap& shadowMap)
{
    // 接口预留：完整流程
    // 1. 世界坐标 → 光源空间坐标（光源视角视图/投影变换）
    // 2. 换算成阴影图上的像素采样坐标 (u, v) 和光源空间深度 lightDepth
    // 3. 采样阴影图存储的最近深度 storedDepth
    // 4. 若 lightDepth > storedDepth + 偏移(bias)，说明中间有遮挡 → 返回 true（在阴影）
    //    否则返回 false（被照亮）

    if (!shadowMap.isValid || shadowMap.depthBuffer == nullptr)
    {
        // 阴影图未生成时，默认不投阴影，全部照亮
        return false;
    }

    (void)positionWorld;
    (void)light;
    return false;
}

void freeShadowMap(ShadowMap& shadowMap)
{
    if (shadowMap.depthBuffer != nullptr)
    {
        delete[] shadowMap.depthBuffer;
        shadowMap.depthBuffer = nullptr;
    }
    shadowMap.shadowWidth = 0;
    shadowMap.shadowHeight = 0;
    shadowMap.isValid = false;
}