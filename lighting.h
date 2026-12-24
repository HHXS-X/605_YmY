// lighting.h
// @杨：C 光照与阴影模块
// 职责：Flat/Gouraud/Phong 三种着色、局部光照（环境光+漫反射+高光）、阴影图
// 说明：本文件只放声明，具体实现见 lighting.cpp
// 约定：所有颜色分量范围 0.0 ~ 1.0；向量均为世界空间

#ifndef LIGHTING_H
#define LIGHTING_H

#include <cmath>

// 三维向量：可表示位置、法向量、光线方向、颜色(RGB)
struct Vec3
{
    float x;
    float y;
    float z;
};

// 材质参数
struct Material
{
    Vec3 diffuseColor;   // 漫反射颜色 RGB
    Vec3 specularColor;  // 高光颜色 RGB
    float shininess;     // 高光幂次（越大高光越集中）
};

// 点光源
struct PointLight
{
    Vec3 position;       // 光源世界坐标
    Vec3 ambientColor;   // 环境光强度 RGB
    Vec3 diffuseColor;   // 漫反射光强度 RGB
    Vec3 specularColor;  // 高光强度 RGB
};

// 着色模式枚举
enum ShadeMode
{
    SHADE_FLAT = 0,      // 平面着色：一个三角形用一个统一颜色
    SHADE_GOURAUD,       // 高氏着色：顶点算光照，颜色在三角形内插值
    SHADE_PHONG          // 冯氏着色：法向量在三角形内插值，逐像素重新算光照
};

// 阴影图：从光源视角渲染得到的深度缓冲（光源空间 z 深度）
struct ShadowMap
{
    int shadowWidth;       // 阴影图宽度（像素）
    int shadowHeight;      // 阴影图高度（像素）
    float* depthBuffer;    // 光源视角深度值数组，大小 = width * height
    bool isValid;          // 阴影图是否已生成有效数据
};

// ========== 向量工具函数声明 ==========
Vec3 vec3Add(const Vec3& a, const Vec3& b);
Vec3 vec3Sub(const Vec3& a, const Vec3& b);
Vec3 vec3MulScalar(const Vec3& v, float s);
float vec3Dot(const Vec3& a, const Vec3& b);
Vec3 vec3Cross(const Vec3& a, const Vec3& b);
Vec3 vec3Normalize(const Vec3& v);
Vec3 vec3Clamp01(const Vec3& v);

// ========== 基础光照计算 ==========
// 输入：世界空间片元位置、世界空间法向量、视线方向（指向相机，已归一化）、光源、材质
// 返回：片元 RGB 颜色（0.0 ~ 1.0），含环境光 + 漫反射 + 高光
Vec3 computePhongLighting(const Vec3& positionWorld,
    const Vec3& normalWorld,
    const Vec3& viewDirection,
    const PointLight& light,
    const Material& mat);

// ========== 三种着色模式入口 ==========
// Flat 着色：传入三角形统一法向 + 三角形中心位置
Vec3 shadeFlat(const Vec3& triangleCenterPos,
    const Vec3& triangleNormal,
    const Vec3& viewDirection,
    const PointLight& light,
    const Material& mat);

// Gouraud 顶点光照：在每个顶点上计算一次颜色，三角形内由光栅模块做颜色插值
Vec3 shadeGouraudVertex(const Vec3& vertexPos,
    const Vec3& vertexNormal,
    const Vec3& viewDirection,
    const PointLight& light,
    const Material& mat);

// Phong 像素光照：法向量已由光栅插值到当前像素，逐像素计算
Vec3 shadePhongPixel(const Vec3& pixelPosWorld,
    const Vec3& interpolatedNormal,
    const Vec3& viewDirection,
    const PointLight& light,
    const Material& mat);

// ========== 阴影相关 ==========
// 初始化阴影图：分配指定宽高的深度缓冲
void initShadowMap(ShadowMap& shadowMap, int width, int height);

// 渲染阴影图：从光源视角把场景里所有可投影物体的深度写入 depthBuffer
// （后续由几何/光栅模块在光源视角跑一遍 CPU 管线填充，这里只留接口）
void renderShadowMap(ShadowMap& shadowMap, const PointLight& light);

// 阴影测试：判断世界空间某点是否处于阴影中
// 返回 true = 该点被遮挡，处于阴影；false = 该点被光源直接照亮
// 内部完成：世界坐标 → 光源空间坐标 → 采样阴影图深度 → 深度比较
bool shadowTest(const Vec3& positionWorld,
    const PointLight& light,
    const ShadowMap& shadowMap);

// 释放阴影图内存
void freeShadowMap(ShadowMap& shadowMap);

#endif // LIGHTING_H
#pragma once
