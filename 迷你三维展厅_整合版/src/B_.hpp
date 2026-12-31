// ============================================================================
// 《迷你三维展厅》PBL —— 模块 B：光栅化与纹理
// 负责人：缪信宇
//
// 本文件由组内原 B_.cpp（原本写成“可被 include 的头文件”）整理而来，
// 统一改用模块 A 的 m3d::Vec2 / m3d::Vec3 / m3d::Mat4，避免出现两套
// 互不相通的向量和矩阵类型。
//
// 与 A 的接口：
//   A 的 runGeometryStage() 输出 ClipTriangle（齐次裁剪坐标 + 世界坐标 +
//   世界法线 + UV）。B 的 projectClipVertex() 做透视除法、y 翻转和视口变换，
//   得到 ScreenVertex，然后交给光栅化。
//
// 与 C 的接口：
//   C 传入一个片元回调 FragmentShader（B 完成深度测试、属性透视校正插值后
//   调用），回调返回“显示空间 RGB”；B 负责打包写入帧缓冲。
//
// 本模块还负责：
//   * 纹理解码（stb_image，仅在 B_.cpp 中实现）、双线性采样和 sRGB→线性；
//   * 帧缓冲截图导出（stb_image_write，仅在 B_.cpp 中实现）。
// ============================================================================

#pragma once
#ifndef M3D_MODULE_B_HPP
#define M3D_MODULE_B_HPP

#include "A_.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace b {

// ----------------------------------------------------------------------------
// 颜色打包约定：0xRRGGBBAA
// 直接把 fb.color.data() 传给 Windows GDI 时，需要再转一次 BGRA（见 main）。
// ----------------------------------------------------------------------------
inline uint32_t packColor(float r, float g, float b, float a = 1.0f) {
    const auto to8 = [](float v) -> uint32_t {
        if (!std::isfinite(v)) return 0u;
        v = std::clamp(v, 0.0f, 1.0f);
        return static_cast<uint32_t>(v * 255.0f + 0.5f);
    };
    return (to8(r) << 24) | (to8(g) << 16) | (to8(b) << 8) | to8(a);
}

inline m3d::Vec3 unpackColor(uint32_t color) {
    constexpr float inv = 1.0f / 255.0f;
    return m3d::Vec3(static_cast<float>((color >> 24) & 0xFFu) * inv,
                     static_cast<float>((color >> 16) & 0xFFu) * inv,
                     static_cast<float>((color >> 8) & 0xFFu) * inv);
}

// ----------------------------------------------------------------------------
// 帧缓冲：颜色 0xRRGGBBAA + 深度（NDC z，越小越近）
// 屏幕原点在左上角，x 向右，y 向下。
// ----------------------------------------------------------------------------
struct FrameBuffer {
    int width = 0;
    int height = 0;
    std::vector<uint32_t> color;
    std::vector<float> depth;

    bool empty() const {
        return width <= 0 || height <= 0 || color.empty() || depth.empty();
    }

    void resize(int w, int h) {
        width = std::max(0, w);
        height = std::max(0, h);
        color.assign(static_cast<std::size_t>(width) * height, 0xFF000000u);
        depth.assign(static_cast<std::size_t>(width) * height,
                     std::numeric_limits<float>::infinity());
    }

    void clear(uint32_t clearColor = 0xFF000000u,
               float clearDepth = std::numeric_limits<float>::infinity()) {
        std::fill(color.begin(), color.end(), clearColor);
        std::fill(depth.begin(), depth.end(), clearDepth);
    }

    bool contains(int x, int y) const {
        return x >= 0 && y >= 0 && x < width && y < height;
    }

    std::size_t indexOf(int x, int y) const {
        return static_cast<std::size_t>(y) * width + x;
    }

    bool writePixel(int x, int y, uint32_t packed) {
        if (!contains(x, y)) return false;
        color[indexOf(x, y)] = packed;
        return true;
    }

    bool writePixelRaw(int x, int y, float z, uint32_t packed) {
        if (!contains(x, y) || !std::isfinite(z)) return false;
        const std::size_t index = indexOf(x, y);
        color[index] = packed;
        depth[index] = z;
        return true;
    }

    bool writePixelWithDepth(int x, int y, float z, uint32_t packed) {
        if (!contains(x, y) || !std::isfinite(z)) return false;
        const std::size_t index = indexOf(x, y);
        if (!(z < depth[index])) return false;
        color[index] = packed;
        depth[index] = z;
        return true;
    }
};

// ----------------------------------------------------------------------------
// 纹理：解码由 B_.cpp 完成，这里保存线性的 RGB 浮点像素。
// sampleLinear() 使用双线性采样 + repeat，并返回线性光颜色。
// ----------------------------------------------------------------------------
class Texture2D {
public:
    Texture2D() = default;

    // 从文件加载（支持 png / jpg / bmp ...）。srgb=true 时执行 sRGB→线性转换。
    bool load(const std::string& path, bool srgb = true);
    // 宽字符路径版本；工程放在中文目录时也不会因 fopen 编码失败。
    bool loadWide(const std::wstring& path, bool srgb = true);
    bool loadFromMemory(const unsigned char* data, int byteCount, bool srgb = true);

    static Texture2D makeChecker(int size, const m3d::Vec3& a, const m3d::Vec3& b, int cells);

    bool valid() const { return width_ > 0 && height_ > 0 && !pixels_.empty(); }
    int width() const { return width_; }
    int height() const { return height_; }

    // (u, v) 采用 OpenGL 习惯：v=0 是图像底部。返回线性 RGB。
    m3d::Vec3 sampleLinear(float u, float v) const {
        if (!valid()) return m3d::Vec3(1.0f, 1.0f, 1.0f);

        u = u - std::floor(u);
        v = v - std::floor(v);

        const float fx = u * static_cast<float>(width_) - 0.5f;
        // 文本解码后第 0 行是图像顶部，所以 v=0（底部）对应较大的行号。
        const float fy = (1.0f - v) * static_cast<float>(height_) - 0.5f;
        int x0 = static_cast<int>(std::floor(fx));
        int y0 = static_cast<int>(std::floor(fy));
        const float tx = fx - std::floor(fx);
        const float ty = fy - std::floor(fy);

        const int x1 = x0 + 1;
        const int y1 = y0 + 1;
        x0 = wrap(x0, width_);
        y0 = wrap(y0, height_);
        const int xa = wrap(x1, width_);
        const int ya = wrap(y1, height_);

        const auto at = [&](int x, int y) -> m3d::Vec3 {
            const std::size_t i = (static_cast<std::size_t>(y) * width_ + x) * 3u;
            return m3d::Vec3(pixels_[i], pixels_[i + 1], pixels_[i + 2]);
        };
        const m3d::Vec3 c00 = at(x0, y0);
        const m3d::Vec3 c10 = at(xa, y0);
        const m3d::Vec3 c01 = at(x0, ya);
        const m3d::Vec3 c11 = at(xa, ya);
        const m3d::Vec3 top = c00 * (1.0f - tx) + c10 * tx;
        const m3d::Vec3 bottom = c01 * (1.0f - tx) + c11 * tx;
        return top * (1.0f - ty) + bottom * ty;
    }

    // 最近邻采样，阴影图等无 mipmap 的用途可用。
    m3d::Vec3 sampleNearestLinear(float u, float v) const {
        if (!valid()) return m3d::Vec3(1.0f, 1.0f, 1.0f);
        u = u - std::floor(u);
        v = v - std::floor(v);
        int x = std::clamp(static_cast<int>(u * width_), 0, width_ - 1);
        int y = std::clamp(static_cast<int>((1.0f - v) * height_), 0, height_ - 1);
        const std::size_t i = (static_cast<std::size_t>(y) * width_ + x) * 3u;
        return m3d::Vec3(pixels_[i], pixels_[i + 1], pixels_[i + 2]);
    }

private:
    static int wrap(int value, int n) {
        const int r = value % n;
        return r < 0 ? r + n : r;
    }

    int width_ = 0;
    int height_ = 0;
    std::vector<float> pixels_;  // 线性 RGB，行优先，第 0 行是图像顶部
};

// ----------------------------------------------------------------------------
// 顶点与片元
// projectClipVertex() 负责 A→B 的接口：透视除法 / y 翻转 / 视口变换。
// ----------------------------------------------------------------------------
struct ScreenVertex {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float invW = 1.0f;

    m3d::Vec2 uv;
    m3d::Vec3 color = m3d::Vec3(1.0f, 1.0f, 1.0f);
    m3d::Vec3 normal = m3d::Vec3(0.0f, 1.0f, 0.0f);
    m3d::Vec3 worldPos;
};

inline ScreenVertex projectClipVertex(const m3d::ClipVertex& c, int width, int height) {
    ScreenVertex s;
    const float w = c.clipPosition.w;
    const float invW = (std::fabs(w) > 1.0e-20f) ? (1.0f / w) : 0.0f;
    const float nx = c.clipPosition.x * invW;
    const float ny = c.clipPosition.y * invW;
    const float nz = c.clipPosition.z * invW;
    s.x = (nx * 0.5f + 0.5f) * static_cast<float>(width);
    s.y = (0.5f - ny * 0.5f) * static_cast<float>(height);
    s.z = nz;
    s.invW = invW;
    s.uv = c.uv;
    s.color = m3d::Vec3(1.0f, 1.0f, 1.0f);
    s.normal = c.worldNormal;
    s.worldPos = c.worldPosition;
    return s;
}

struct Fragment {
    int x = 0;
    int y = 0;
    float z = 0.0f;
    float invW = 1.0f;
    float w0 = 0.0f;
    float w1 = 0.0f;
    float w2 = 0.0f;

    m3d::Vec2 uv;
    m3d::Vec3 color = m3d::Vec3(1.0f, 1.0f, 1.0f);
    m3d::Vec3 normal = m3d::Vec3(0.0f, 1.0f, 0.0f);
    m3d::Vec3 worldPos;
};

enum class CullMode {
    None,
    Back,
    Front
};

enum class FrontFace {
    NDC_CCW,
    NDC_CW
};

struct RasterOptions {
    CullMode cullMode = CullMode::Back;
    FrontFace frontFace = FrontFace::NDC_CCW;
    bool depthTest = true;
};

struct RasterStats {
    long long triangles = 0;
    long long culled = 0;
    long long degenerate = 0;
    long long covered = 0;
    long long fragments = 0;

    RasterStats& operator+=(const RasterStats& other) {
        triangles += other.triangles;
        culled += other.culled;
        degenerate += other.degenerate;
        covered += other.covered;
        fragments += other.fragments;
        return *this;
    }
};

// ----------------------------------------------------------------------------
// 边函数 / top-left 规则
// ----------------------------------------------------------------------------
inline double edgeFunction(double ax, double ay,
                           double bx, double by,
                           double px, double py) {
    return (bx - ax) * (py - ay) - (by - ay) * (px - ax);
}

inline double triangleSignedArea(const ScreenVertex& a,
                                 const ScreenVertex& b,
                                 const ScreenVertex& c) {
    return edgeFunction(a.x, a.y, b.x, b.y, c.x, c.y);
}

inline bool isTopLeftEdge(const ScreenVertex& a, const ScreenVertex& b) {
    return (b.y < a.y) || (b.y == a.y && b.x > a.x);
}

// ----------------------------------------------------------------------------
// 三角形光栅化
// FragmentShader 原型：m3d::Vec3 shader(const Fragment&);
// 返回值是显示空间 RGB（0..1）。B 负责写入帧缓冲。
// ----------------------------------------------------------------------------
template <typename FragmentShader>
RasterStats rasterizeTriangle(FrameBuffer& fb,
                              ScreenVertex v0,
                              ScreenVertex v1,
                              ScreenVertex v2,
                              FragmentShader&& shader,
                              const RasterOptions& options = RasterOptions()) {
    RasterStats stats;
    ++stats.triangles;

    if (fb.empty()) return stats;

    if (!std::isfinite(v0.x) || !std::isfinite(v0.y) ||
        !std::isfinite(v1.x) || !std::isfinite(v1.y) ||
        !std::isfinite(v2.x) || !std::isfinite(v2.y)) {
        ++stats.degenerate;
        return stats;
    }

    double signedArea = triangleSignedArea(v0, v1, v2);
    if (std::fabs(signedArea) <= 1e-12) {
        ++stats.degenerate;
        return stats;
    }

    // 背面剔除必须在交换顶点、统一面积符号之前进行。
    if (options.cullMode != CullMode::None) {
        const bool isFront = (options.frontFace == FrontFace::NDC_CCW)
                                 ? (signedArea < 0.0)
                                 : (signedArea > 0.0);
        const bool cull = (options.cullMode == CullMode::Back) ? !isFront : isFront;
        if (cull) {
            ++stats.culled;
            return stats;
        }
    }

    if (signedArea < 0.0) {
        std::swap(v1, v2);
        signedArea = -signedArea;
    }

    const double minXf = std::min({static_cast<double>(v0.x),
                                   static_cast<double>(v1.x),
                                   static_cast<double>(v2.x)});
    const double maxXf = std::max({static_cast<double>(v0.x),
                                   static_cast<double>(v1.x),
                                   static_cast<double>(v2.x)});
    const double minYf = std::min({static_cast<double>(v0.y),
                                   static_cast<double>(v1.y),
                                   static_cast<double>(v2.y)});
    const double maxYf = std::max({static_cast<double>(v0.y),
                                   static_cast<double>(v1.y),
                                   static_cast<double>(v2.y)});

    if (maxXf < 0.0 || maxYf < 0.0 ||
        minXf >= static_cast<double>(fb.width) ||
        minYf >= static_cast<double>(fb.height)) {
        return stats;
    }

    const double bx0 = std::clamp(minXf, 0.0, static_cast<double>(fb.width));
    const double bx1 = std::clamp(maxXf, 0.0, static_cast<double>(fb.width));
    const double by0 = std::clamp(minYf, 0.0, static_cast<double>(fb.height));
    const double by1 = std::clamp(maxYf, 0.0, static_cast<double>(fb.height));

    const int minX = static_cast<int>(std::floor(bx0));
    const int maxX = std::min(fb.width - 1, static_cast<int>(std::ceil(bx1)));
    const int minY = static_cast<int>(std::floor(by0));
    const int maxY = std::min(fb.height - 1, static_cast<int>(std::ceil(by1)));

    if (minX > maxX || minY > maxY) return stats;

    const bool topLeft0 = isTopLeftEdge(v1, v2);
    const bool topLeft1 = isTopLeftEdge(v2, v0);
    const bool topLeft2 = isTopLeftEdge(v0, v1);

    for (int py = minY; py <= maxY; ++py) {
        const double sy = static_cast<double>(py) + 0.5;
        for (int px = minX; px <= maxX; ++px) {
            const double sx = static_cast<double>(px) + 0.5;

            const double e0 = edgeFunction(v1.x, v1.y, v2.x, v2.y, sx, sy);
            const double e1 = edgeFunction(v2.x, v2.y, v0.x, v0.y, sx, sy);
            const double e2 = edgeFunction(v0.x, v0.y, v1.x, v1.y, sx, sy);

            if (e0 < 0.0 || e1 < 0.0 || e2 < 0.0) continue;

            if ((e0 == 0.0 && !topLeft0) ||
                (e1 == 0.0 && !topLeft1) ||
                (e2 == 0.0 && !topLeft2)) {
                continue;
            }

            ++stats.covered;

            const double w0 = e0 / signedArea;
            const double w1 = e1 / signedArea;
            const double w2 = e2 / signedArea;

            const float z = static_cast<float>(w0 * v0.z + w1 * v1.z + w2 * v2.z);
            if (!std::isfinite(z)) continue;

            const std::size_t index = fb.indexOf(px, py);
            if (options.depthTest && !(z < fb.depth[index])) continue;

            const double invW = w0 * v0.invW + w1 * v1.invW + w2 * v2.invW;
            if (!(invW > 1e-12)) continue;

            Fragment rec;
            rec.x = px;
            rec.y = py;
            rec.z = z;
            rec.invW = static_cast<float>(invW);
            rec.w0 = static_cast<float>(w0);
            rec.w1 = static_cast<float>(w1);
            rec.w2 = static_cast<float>(w2);

            const auto interp2 = [&](const m3d::Vec2& a, const m3d::Vec2& b,
                                     const m3d::Vec2& c) -> m3d::Vec2 {
                return m3d::Vec2(
                    static_cast<float>((w0 * a.x * v0.invW +
                                        w1 * b.x * v1.invW +
                                        w2 * c.x * v2.invW) / invW),
                    static_cast<float>((w0 * a.y * v0.invW +
                                        w1 * b.y * v1.invW +
                                        w2 * c.y * v2.invW) / invW));
            };
            const auto interp3 = [&](const m3d::Vec3& a, const m3d::Vec3& b,
                                     const m3d::Vec3& c) -> m3d::Vec3 {
                return m3d::Vec3(
                    static_cast<float>((w0 * a.x * v0.invW +
                                        w1 * b.x * v1.invW +
                                        w2 * c.x * v2.invW) / invW),
                    static_cast<float>((w0 * a.y * v0.invW +
                                        w1 * b.y * v1.invW +
                                        w2 * c.y * v2.invW) / invW),
                    static_cast<float>((w0 * a.z * v0.invW +
                                        w1 * b.z * v1.invW +
                                        w2 * c.z * v2.invW) / invW));
            };

            rec.uv = interp2(v0.uv, v1.uv, v2.uv);
            rec.color = interp3(v0.color, v1.color, v2.color);
            rec.normal = interp3(v0.normal, v1.normal, v2.normal);
            rec.worldPos = interp3(v0.worldPos, v1.worldPos, v2.worldPos);

            const m3d::Vec3 shaded = shader(rec);
            const uint32_t packed = packColor(shaded.x, shaded.y, shaded.z, 1.0f);
            if (fb.writePixelRaw(px, py, z, packed)) {
                ++stats.fragments;
            }
        }
    }

    return stats;
}

inline RasterStats fillTriangle(FrameBuffer& fb,
                                const ScreenVertex& v0,
                                const ScreenVertex& v1,
                                const ScreenVertex& v2,
                                uint32_t packedColor,
                                const RasterOptions& options = RasterOptions()) {
    const m3d::Vec3 color = unpackColor(packedColor);
    return rasterizeTriangle(
        fb, v0, v1, v2,
        [color](const Fragment&) { return color; },
        options);
}

template <typename FragmentShader>
RasterStats drawTriangleList(FrameBuffer& fb,
                             const std::vector<ScreenVertex>& vertices,
                             FragmentShader&& shader,
                             const RasterOptions& options = RasterOptions()) {
    RasterStats total;
    for (std::size_t i = 0; i + 2 < vertices.size(); i += 3) {
        total += rasterizeTriangle(fb,
                                   vertices[i],
                                   vertices[i + 1],
                                   vertices[i + 2],
                                   shader,
                                   options);
    }
    return total;
}

// ----------------------------------------------------------------------------
// 图片导出（.png）。以宽字符路径打开文件，兼容中文工程目录。
// ----------------------------------------------------------------------------
bool savePngWide(const std::wstring& path, const FrameBuffer& fb);

} // namespace b

#endif // M3D_MODULE_B_HPP
