// 模块 D：漫游、二维导航与 CPU 光追实现
// 负责人：叶江涛

#include "D_.h"
#include "C_.h"
#pragma warning(push)
#pragma warning(disable : 4838)
#pragma warning(disable : 4309)
#include "font8x8_basic.h"
#pragma warning(pop)

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <string>
#include <vector>

namespace nav {

namespace {

inline m3d::Vec3 bezier(const m3d::Vec3& p0, const m3d::Vec3& p1,
                        const m3d::Vec3& p2, const m3d::Vec3& p3, float t) {
    const float u = 1.0f - t;
    return p0 * (u * u * u) +
           p1 * (3.0f * u * u * t) +
           p2 * (3.0f * u * t * t) +
           p3 * (t * t * t);
}

} // namespace

m3d::Mat4 viewMatrix(const CameraState& camera) {
    return m3d::Mat4::lookAt(camera.eye, camera.target, camera.up);
}

m3d::Mat4 projectionMatrix(const CameraState& camera) {
    return m3d::Mat4::perspective(m3d::radians(camera.fovYDegrees),
                                  camera.aspect,
                                  camera.nearPlane,
                                  camera.farPlane);
}

CameraPath::CameraPath() {
    buildClosedLoop(m3d::Vec3(0.0f, 0.0f, 0.0f), 4.0f, 4.0f, 1.55f, 4);
    target_ = m3d::Vec3(0.0f, 1.05f, 0.0f);
}

void CameraPath::buildClosedLoop(const m3d::Vec3& center,
                                 float radiusX, float radiusZ,
                                 float height,
                                 int segments) {
    segments_.clear();
    presets_.clear();
    segments = std::max(4, segments);

    // 每段的圆心角固定为 2π/segments。用三次 Bézier 近似每段椭圆弧，
    // 控制点沿端点切线方向放置，系数 k = 4/3 * tan(Δθ/4)。
    const float delta = (2.0f * m3d::kPi) / static_cast<float>(segments);
    const float k = (4.0f / 3.0f) * std::tan(delta * 0.25f);
    const float startAngle = m3d::kPi * 0.5f; // 从展厅正前方开始，顺时针绕行

    const auto pointAt = [&](float angle) {
        return m3d::Vec3(center.x + radiusX * std::cos(angle),
                         height,
                         center.z + radiusZ * std::sin(angle));
    };
    // 对 θ 减小方向的切线：d/d(-θ) (Rx cosθ, 0, Rz sinθ)
    const auto tangentAt = [&](float angle) {
        return m3d::Vec3(radiusX * std::sin(angle), 0.0f, -radiusZ * std::cos(angle));
    };

    for (int i = 0; i < segments; ++i) {
        const float a = startAngle - delta * static_cast<float>(i);
        const float b = a - delta;
        const m3d::Vec3 p0 = pointAt(a);
        const m3d::Vec3 p3 = pointAt(b);
        const m3d::Vec3 c0 = p0 + tangentAt(a) * k;
        const m3d::Vec3 c1 = p3 - tangentAt(b) * k;
        segments_.push_back(Segment{p0, c0, c1, p3});
    }

    target_ = m3d::Vec3(center.x, 1.05f, center.z);
    presets_ = {0.0f, 0.25f, 0.5f, 0.75f};
}

m3d::Vec3 CameraPath::eyeAt(float t) const {
    if (segments_.empty()) return m3d::Vec3(0.0f, 1.55f, 4.0f);
    t = t - std::floor(t);
    const float scaled = t * static_cast<float>(segments_.size());
    int index = static_cast<int>(std::floor(scaled));
    if (index >= static_cast<int>(segments_.size())) index = 0;
    if (index < 0) index = 0;
    const float local = scaled - static_cast<float>(index);
    const Segment& s = segments_[static_cast<std::size_t>(index)];
    return bezier(s.p0, s.p1, s.p2, s.p3, local);
}

CameraState CameraPath::cameraAt(float t, float aspect) const {
    CameraState camera;
    camera.eye = eyeAt(t);
    camera.target = target_;
    camera.up = m3d::Vec3(0.0f, 1.0f, 0.0f);
    camera.fovYDegrees = 64.0f;
    camera.nearPlane = 0.15f;
    camera.farPlane = 60.0f;
    camera.aspect = aspect;
    return camera;
}

std::vector<m3d::Vec3> CameraPath::samplePolyline(int samples) const {
    samples = std::max(2, samples);
    std::vector<m3d::Vec3> points;
    points.reserve(static_cast<std::size_t>(samples) + 1u);
    for (int i = 0; i <= samples; ++i) {
        points.push_back(eyeAt(static_cast<float>(i) / static_cast<float>(samples)));
    }
    return points;
}

float CameraPath::nearestTByXZ(const m3d::Vec3& worldPoint) const {
    const int samples = 512;
    float bestT = 0.0f;
    float bestDistance = std::numeric_limits<float>::infinity();
    for (int i = 0; i < samples; ++i) {
        const float t = static_cast<float>(i) / static_cast<float>(samples);
        const m3d::Vec3 p = eyeAt(t);
        const float dx = p.x - worldPoint.x;
        const float dz = p.z - worldPoint.z;
        const float d = dx * dx + dz * dz;
        if (d < bestDistance) {
            bestDistance = d;
            bestT = t;
        }
    }
    return bestT;
}

} // namespace nav

// ============================================================================
// 2D 绘图工具（只在本实现文件内可见）：全部是 CPU 像素操作
// ============================================================================
namespace overlay {
namespace {

struct Color {
    float r = 1.0f;
    float g = 1.0f;
    float b = 1.0f;
    float a = 1.0f;
};

struct Rect {
    float x = 0.0f;
    float y = 0.0f;
    float w = 0.0f;
    float h = 0.0f;

    float right() const { return x + w; }
    float bottom() const { return y + h; }
};

const Color kInk{0.01f, 0.015f, 0.022f, 0.74f};
const Color kWhite{0.93f, 0.96f, 0.98f, 1.0f};
const Color kDim{0.62f, 0.72f, 0.78f, 1.0f};
const Color kCyan{0.31f, 0.84f, 0.92f, 1.0f};
const Color kGold{1.0f, 0.72f, 0.32f, 1.0f};
const Color kRoute{1.0f, 0.82f, 0.38f, 0.98f};
const Color kPanelBorder{0.22f, 0.68f, 0.74f, 0.82f};
const Color kExhibit{0.92f, 0.93f, 0.97f, 0.95f};

void blendPixel(b::FrameBuffer& fb, int x, int y, const Color& c) {
    if (!fb.contains(x, y) || c.a <= 0.0f) return;
    const std::size_t index = fb.indexOf(x, y);
    const float a = std::clamp(c.a, 0.0f, 1.0f);
    if (a >= 0.999f) {
        fb.color[index] = b::packColor(c.r, c.g, c.b, 1.0f);
        return;
    }
    const m3d::Vec3 dst = b::unpackColor(fb.color[index]);
    const float r = c.r * a + dst.x * (1.0f - a);
    const float g = c.g * a + dst.y * (1.0f - a);
    const float bl = c.b * a + dst.z * (1.0f - a);
    fb.color[index] = b::packColor(r, g, bl, 1.0f);
}

void fillRect(b::FrameBuffer& fb, float x, float y, float w, float h, const Color& c) {
    const int x0 = std::max(0, static_cast<int>(std::floor(x)));
    const int y0 = std::max(0, static_cast<int>(std::floor(y)));
    const int x1 = std::min(fb.width, static_cast<int>(std::ceil(x + w)));
    const int y1 = std::min(fb.height, static_cast<int>(std::ceil(y + h)));
    for (int py = y0; py < y1; ++py) {
        for (int px = x0; px < x1; ++px) blendPixel(fb, px, py, c);
    }
}

void fillCircle(b::FrameBuffer& fb, float cx, float cy, float radius,
                const Color& c, const Rect* clip = nullptr) {
    if (radius <= 0.0f) return;
    const int y0 = static_cast<int>(std::floor(cy - radius));
    const int y1 = static_cast<int>(std::ceil(cy + radius));
    for (int py = y0; py <= y1; ++py) {
        const float dy = (static_cast<float>(py) + 0.5f) - cy;
        const float remain = radius * radius - dy * dy;
        if (remain <= 0.0f) continue;
        const float half = std::sqrt(remain);
        int px0 = static_cast<int>(std::floor(cx - half));
        int px1 = static_cast<int>(std::ceil(cx + half));
        if (clip != nullptr) {
            px0 = std::max(px0, static_cast<int>(clip->x));
            px1 = std::min(px1, static_cast<int>(clip->right()));
            if (py < clip->y || py > clip->bottom()) continue;
        }
        for (int px = px0; px < px1; ++px) blendPixel(fb, px, py, c);
    }
}

void drawLine(b::FrameBuffer& fb, float x0, float y0, float x1, float y1,
              const Color& c, int thickness = 1) {
    const float dx = x1 - x0;
    const float dy = y1 - y0;
    const int steps = std::max(1, static_cast<int>(std::ceil(std::max(std::fabs(dx), std::fabs(dy)))));
    const int radius = std::max(0, thickness / 2);
    for (int i = 0; i <= steps; ++i) {
        const float t = static_cast<float>(i) / static_cast<float>(steps);
        const int px = static_cast<int>(std::floor(x0 + dx * t + 0.5f));
        const int py = static_cast<int>(std::floor(y0 + dy * t + 0.5f));
        for (int oy = -radius; oy <= radius; ++oy) {
            for (int ox = -radius; ox <= radius; ++ox) {
                blendPixel(fb, px + ox, py + oy, c);
            }
        }
    }
}

void drawRectOutline(b::FrameBuffer& fb, float x, float y, float w, float h,
                     const Color& c, int thickness = 1) {
    drawLine(fb, x, y, x + w, y, c, thickness);
    drawLine(fb, x + w, y, x + w, y + h, c, thickness);
    drawLine(fb, x + w, y + h, x, y + h, c, thickness);
    drawLine(fb, x, y + h, x, y, c, thickness);
}

// Liang-Barsky：把线段裁剪到矩形内，返回是否仍有可见部分。
bool clipSegmentToRect(float& x0, float& y0, float& x1, float& y1, const Rect& rect) {
    const float dx = x1 - x0;
    const float dy = y1 - y0;
    float t0 = 0.0f;
    float t1 = 1.0f;

    const auto clipTest = [&](float p, float q) -> bool {
        if (std::fabs(p) < 1.0e-12f) return q >= 0.0f;
        const float r = q / p;
        if (p < 0.0f) {
            if (r > t1) return false;
            if (r > t0) t0 = r;
        } else {
            if (r < t0) return false;
            if (r < t1) t1 = r;
        }
        return true;
    };

    if (!clipTest(-dx, x0 - rect.x)) return false;
    if (!clipTest(dx, rect.right() - x0)) return false;
    if (!clipTest(-dy, y0 - rect.y)) return false;
    if (!clipTest(dy, rect.bottom() - y0)) return false;

    const float nx0 = x0 + t0 * dx;
    const float ny0 = y0 + t0 * dy;
    const float nx1 = x0 + t1 * dx;
    const float ny1 = y0 + t1 * dy;
    x0 = nx0;
    y0 = ny0;
    x1 = nx1;
    y1 = ny1;
    return true;
}

void drawClippedLine(b::FrameBuffer& fb, float x0, float y0, float x1, float y1,
                     const Color& c, int thickness, const Rect& clip) {
    if (!clipSegmentToRect(x0, y0, x1, y1, clip)) return;
    drawLine(fb, x0, y0, x1, y1, c, thickness);
}

using Polygon = std::vector<m3d::Vec2>;

Polygon clipPolygonEdge(const Polygon& input, const Rect& rect, int edge) {
    Polygon output;
    if (input.empty()) return output;

    const auto inside = [&](const m3d::Vec2& p) -> bool {
        switch (edge) {
            case 0: return p.x >= rect.x;
            case 1: return p.x <= rect.right();
            case 2: return p.y >= rect.y;
            default: return p.y <= rect.bottom();
        }
    };
    const auto intersect = [&](const m3d::Vec2& a, const m3d::Vec2& b) -> m3d::Vec2 {
        if (edge == 0 || edge == 1) {
            const float x = (edge == 0) ? rect.x : rect.right();
            const float t = (b.x - a.x != 0.0f) ? (x - a.x) / (b.x - a.x) : 0.0f;
            return m3d::Vec2(x, a.y + (b.y - a.y) * t);
        }
        const float y = (edge == 2) ? rect.y : rect.bottom();
        const float t = (b.y - a.y != 0.0f) ? (y - a.y) / (b.y - a.y) : 0.0f;
        return m3d::Vec2(a.x + (b.x - a.x) * t, y);
    };

    for (std::size_t i = 0; i < input.size(); ++i) {
        const m3d::Vec2& s = input[i];
        const m3d::Vec2& e = input[(i + 1) % input.size()];
        const bool inS = inside(s);
        const bool inE = inside(e);
        if (inS && inE) {
            output.push_back(e);
        } else if (inS && !inE) {
            output.push_back(intersect(s, e));
        } else if (!inS && inE) {
            output.push_back(intersect(s, e));
            output.push_back(e);
        }
    }
    return output;
}

Polygon clipPolygonToRect(const Polygon& input, const Rect& rect) {
    Polygon poly = input;
    for (int edge = 0; edge < 4 && !poly.empty(); ++edge) {
        poly = clipPolygonEdge(poly, rect, edge);
    }
    return poly;
}

// 区域填充（扫描线，奇偶规则）。输入通常已裁剪。
void fillPolygon(b::FrameBuffer& fb, const Polygon& polygon, const Color& c) {
    if (polygon.size() < 3) return;
    float minY = std::numeric_limits<float>::infinity();
    float maxY = -std::numeric_limits<float>::infinity();
    for (const m3d::Vec2& p : polygon) {
        minY = std::min(minY, p.y);
        maxY = std::max(maxY, p.y);
    }
    const int y0 = std::max(0, static_cast<int>(std::floor(minY)));
    const int y1 = std::min(fb.height - 1, static_cast<int>(std::ceil(maxY)));
    std::vector<float> crossings;
    for (int py = y0; py <= y1; ++py) {
        const float y = static_cast<float>(py) + 0.5f;
        crossings.clear();
        for (std::size_t i = 0; i < polygon.size(); ++i) {
            const m3d::Vec2& a = polygon[i];
            const m3d::Vec2& b = polygon[(i + 1) % polygon.size()];
            if ((a.y <= y && b.y > y) || (b.y <= y && a.y > y)) {
                const float t = (y - a.y) / (b.y - a.y);
                crossings.push_back(a.x + (b.x - a.x) * t);
            }
        }
        std::sort(crossings.begin(), crossings.end());
        for (std::size_t i = 0; i + 1 < crossings.size(); i += 2) {
            int px0 = static_cast<int>(std::ceil(crossings[i] - 0.5f));
            int px1 = static_cast<int>(std::floor(crossings[i + 1] - 0.5f));
            px0 = std::max(px0, 0);
            px1 = std::min(px1, fb.width - 1);
            for (int px = px0; px <= px1; ++px) blendPixel(fb, px, py, c);
        }
    }
}

// 二维仿射矩阵：x' = a*x + c*y + e, y' = b*x + d*y + f。
struct Affine2 {
    float a = 1.0f;
    float b = 0.0f;
    float c = 0.0f;
    float d = 1.0f;
    float e = 0.0f;
    float f = 0.0f;

    static Affine2 translation(float tx, float ty) {
        Affine2 m;
        m.e = tx;
        m.f = ty;
        return m;
    }
    static Affine2 scaling(float sx, float sy) {
        Affine2 m;
        m.a = sx;
        m.d = sy;
        return m;
    }
    static Affine2 rotation(float radians) {
        Affine2 m;
        const float c = std::cos(radians);
        const float s = std::sin(radians);
        m.a = c;
        m.b = s;
        m.c = -s;
        m.d = c;
        return m;
    }
    m3d::Vec2 apply(const m3d::Vec2& p) const {
        return m3d::Vec2(a * p.x + c * p.y + e, b * p.x + d * p.y + f);
    }
    Affine2 operator*(const Affine2& o) const {
        Affine2 r;
        r.a = a * o.a + c * o.b;
        r.b = b * o.a + d * o.b;
        r.c = a * o.c + c * o.d;
        r.d = b * o.c + d * o.d;
        r.e = a * o.e + c * o.f + e;
        r.f = b * o.e + d * o.f + f;
        return r;
    }
};

int textWidth(const std::string& text, int scale = 1) {
    return static_cast<int>(text.size()) * 8 * scale;
}

void drawText(b::FrameBuffer& fb, int x, int y, const std::string& text,
              const Color& c, int scale = 1, bool shadow = false) {
    const auto drawOne = [&](int ox, int oy, const Color& color) {
        int cursor = ox;
        for (unsigned char ch : text) {
            if (ch >= 128) ch = '?';
            const char* glyph = font8x8_basic[ch];
            for (int row = 0; row < 8; ++row) {
                const unsigned int bits = static_cast<unsigned char>(glyph[row]);
                for (int col = 0; col < 8; ++col) {
                    if ((bits >> col) & 1u) {
                        fillRect(fb, static_cast<float>(cursor + col * scale),
                                 static_cast<float>(oy + row * scale),
                                 static_cast<float>(scale),
                                 static_cast<float>(scale), color);
                    }
                }
            }
            cursor += 8 * scale;
        }
    };

    if (shadow) {
        drawOne(x + scale, y + scale, Color{0.0f, 0.0f, 0.0f, 0.55f});
    }
    drawOne(x, y, c);
}

// 小地图：面板 + 内容区 + 世界 XZ -> 像素的二维仿射变换。
struct MapLayout {
    Rect panel;
    Rect content;
    float scale = 1.0f;
    float centerX = 0.0f;
    float centerY = 0.0f;
    Affine2 worldToMap;
};

MapLayout computeMapLayout(const scene::Scene& scene, int frameWidth, int frameHeight) {
    (void)frameWidth;
    MapLayout layout;
    layout.panel = Rect{14.0f, static_cast<float>(frameHeight) - 26.0f - 8.0f - 214.0f,
                        286.0f, 214.0f};
    layout.content = Rect{layout.panel.x + 12.0f, layout.panel.y + 26.0f,
                          layout.panel.w - 24.0f, layout.panel.h - 38.0f};

    const float worldW = std::max(0.01f, scene.roomHalfWidth * 2.0f);
    const float worldD = std::max(0.01f, scene.roomHalfDepth * 2.0f);
    layout.scale = std::min(layout.content.w / worldW, layout.content.h / worldD);
    layout.centerX = layout.content.x + layout.content.w * 0.5f;
    layout.centerY = layout.content.y + layout.content.h * 0.5f;
    layout.worldToMap = Affine2::translation(layout.centerX, layout.centerY) *
                        Affine2::scaling(layout.scale, layout.scale);
    return layout;
}

m3d::Vec2 worldXZtoMap(const MapLayout& layout, float x, float z) {
    return layout.worldToMap.apply(m3d::Vec2(x, z));
}

m3d::Vec3 worldCenterOf(const scene::Object& object) {
    const m3d::Bounds bounds = m3d::computeBounds(object.mesh);
    if (!bounds.valid) return m3d::Vec3(0.0f, 0.0f, 0.0f);
    return object.model.transformPoint(bounds.center());
}

void drawMiniMap(b::FrameBuffer& fb,
                 const scene::Scene& scene,
                 const nav::CameraPath& path,
                 const nav::CameraState& camera,
                 float tourT,
                 const OverlayState& state) {
    const MapLayout layout = computeMapLayout(scene, fb.width, fb.height);

    // 区域填充：面板底色
    fillRect(fb, layout.panel.x, layout.panel.y, layout.panel.w, layout.panel.h,
             Color{0.008f, 0.018f, 0.028f, 0.66f});
    drawRectOutline(fb, layout.panel.x, layout.panel.y, layout.panel.w, layout.panel.h,
                    kPanelBorder, 1);
    fillRect(fb, layout.content.x, layout.content.y, layout.content.w, layout.content.h,
             Color{0.01f, 0.03f, 0.04f, 0.38f});

    drawText(fb, static_cast<int>(layout.panel.x) + 10,
             static_cast<int>(layout.panel.y) + 8,
             "NAV MAP  [1-4] PRESET  [LMB] JUMP", Color{0.76f, 0.89f, 0.93f, 1.0f}, 1, false);

    const Rect clip = layout.content;

    // 展厅边界
    const float halfW = scene.roomHalfWidth;
    const float halfD = scene.roomHalfDepth;
    const m3d::Vec2 c0 = worldXZtoMap(layout, -halfW, -halfD);
    const m3d::Vec2 c1 = worldXZtoMap(layout, halfW, -halfD);
    const m3d::Vec2 c2 = worldXZtoMap(layout, halfW, halfD);
    const m3d::Vec2 c3 = worldXZtoMap(layout, -halfW, halfD);
    drawClippedLine(fb, c0.x, c0.y, c1.x, c1.y, Color{0.34f, 0.42f, 0.46f, 0.85f}, 1, clip);
    drawClippedLine(fb, c1.x, c1.y, c2.x, c2.y, Color{0.34f, 0.42f, 0.46f, 0.85f}, 1, clip);
    drawClippedLine(fb, c2.x, c2.y, c3.x, c3.y, Color{0.34f, 0.42f, 0.46f, 0.85f}, 1, clip);
    drawClippedLine(fb, c3.x, c3.y, c0.x, c0.y, Color{0.34f, 0.42f, 0.46f, 0.85f}, 1, clip);

    // 观察锥：水平视场角决定左右两条视线，区域填充 + 多边形裁剪
    const m3d::Vec3 forward3 = camera.target - camera.eye;
    float fx = forward3.x;
    float fz = forward3.z;
    const float fLen = std::sqrt(fx * fx + fz * fz);
    if (fLen > 1.0e-6f) {
        fx /= fLen;
        fz /= fLen;
        const float halfH = std::atan(std::tan(m3d::radians(camera.fovYDegrees) * 0.5f) *
                                      camera.aspect);
        const float distance = 2.4f;
        const float lx = fx * std::cos(halfH) - fz * std::sin(halfH);
        const float lz = fx * std::sin(halfH) + fz * std::cos(halfH);
        const float rx = fx * std::cos(-halfH) - fz * std::sin(-halfH);
        const float rz = fx * std::sin(-halfH) + fz * std::cos(-halfH);
        Polygon cone;
        cone.push_back(worldXZtoMap(layout, camera.eye.x, camera.eye.z));
        cone.push_back(worldXZtoMap(layout, camera.eye.x + lx * distance,
                                    camera.eye.z + lz * distance));
        cone.push_back(worldXZtoMap(layout, camera.eye.x + rx * distance,
                                    camera.eye.z + rz * distance));
        const Polygon clippedCone = clipPolygonToRect(cone, clip);
        fillPolygon(fb, clippedCone, Color{0.28f, 0.88f, 0.96f, 0.16f});
    }

    // 路线：黑色描边 + 金色线
    const std::vector<m3d::Vec3> route = path.samplePolyline(200);
    for (std::size_t i = 0; i + 1 < route.size(); ++i) {
        const m3d::Vec2 a = worldXZtoMap(layout, route[i].x, route[i].z);
        const m3d::Vec2 b = worldXZtoMap(layout, route[i + 1].x, route[i + 1].z);
        drawClippedLine(fb, a.x, a.y, b.x, b.y, Color{0.0f, 0.0f, 0.0f, 0.55f}, 3, clip);
    }
    for (std::size_t i = 0; i + 1 < route.size(); ++i) {
        const m3d::Vec2 a = worldXZtoMap(layout, route[i].x, route[i].z);
        const m3d::Vec2 b = worldXZtoMap(layout, route[i + 1].x, route[i + 1].z);
        drawClippedLine(fb, a.x, a.y, b.x, b.y, kRoute, 2, clip);
    }

    // 预设相机位置：圆点
    for (float presetT : path.presets()) {
        const m3d::Vec3 p = path.eyeAt(presetT);
        const m3d::Vec2 m = worldXZtoMap(layout, p.x, p.z);
        fillCircle(fb, m.x, m.y, 4.0f, Color{0.10f, 0.08f, 0.02f, 0.7f}, &clip);
        fillCircle(fb, m.x, m.y, 3.0f, Color{1.0f, 0.90f, 0.56f, 0.92f}, &clip);
    }

    // 三个展品：小方块
    for (int index : scene.exhibitIndices) {
        if (index < 0 || index >= static_cast<int>(scene.objects.size())) continue;
        const m3d::Vec3 c = worldCenterOf(scene.objects[static_cast<std::size_t>(index)]);
        const m3d::Vec2 m = worldXZtoMap(layout, c.x, c.z);
        fillRect(fb, m.x - 3.5f, m.y - 3.5f, 7.0f, 7.0f,
                 Color{0.0f, 0.0f, 0.0f, 0.55f});
        fillRect(fb, m.x - 2.5f, m.y -2.5f, 5.0f, 5.0f, kExhibit);
    }

    // 光源：发光圆点
    {
        const m3d::Vec2 m = worldXZtoMap(layout, scene.light.position.x, scene.light.position.z);
        fillCircle(fb, m.x, m.y, 11.0f, Color{1.0f, 0.82f, 0.35f, 0.10f}, &clip);
        fillCircle(fb, m.x, m.y, 7.0f, Color{1.0f, 0.82f, 0.35f, 0.24f}, &clip);
        fillCircle(fb, m.x, m.y, 4.5f, Color{1.0f, 0.88f, 0.45f, 0.98f}, &clip);
        if (state.moveMode == 1) {
            fillCircle(fb, m.x, m.y, 12.0f, Color{1.0f, 1.0f, 1.0f, 0.10f}, &clip);
        }
    }

    // 挡光物：旋转 45 度的方块（二维仿射变换）
    if (scene.blockerIndex >= 0 &&
        scene.blockerIndex < static_cast<int>(scene.objects.size())) {
        const m3d::Vec3 c =
            worldCenterOf(scene.objects[static_cast<std::size_t>(scene.blockerIndex)]);
        const m3d::Vec2 m = worldXZtoMap(layout, c.x, c.z);
        const Affine2 local = Affine2::translation(m.x, m.y) *
                              Affine2::rotation(m3d::radians(45.0f));
        Polygon diamond;
        diamond.push_back(local.apply(m3d::Vec2(-4.0f, -4.0f)));
        diamond.push_back(local.apply(m3d::Vec2(4.0f, -4.0f)));
        diamond.push_back(local.apply(m3d::Vec2(4.0f, 4.0f)));
        diamond.push_back(local.apply(m3d::Vec2(-4.0f, 4.0f)));
        fillPolygon(fb, clipPolygonToRect(diamond, clip),
                    Color{1.0f, 0.42f, 0.22f, 0.95f});
        if (state.moveMode == 2) {
            fillCircle(fb, m.x, m.y, 12.0f, Color{1.0f, 1.0f, 1.0f, 0.10f}, &clip);
        }
    }

    // 当前相机位置：白点
    {
        const m3d::Vec2 m = worldXZtoMap(layout, camera.eye.x, camera.eye.z);
        fillCircle(fb, m.x, m.y, 7.0f, Color{0.0f, 0.0f, 0.0f, 0.65f}, &clip);
        fillCircle(fb, m.x, m.y, 4.5f, Color{1.0f, 1.0f, 1.0f, 0.98f}, &clip);
        // 朝观察目标画一条细线
        const m3d::Vec2 tgt = worldXZtoMap(layout, camera.target.x, camera.target.z);
        drawClippedLine(fb, m.x, m.y, tgt.x, tgt.y,
                        Color{0.82f, 0.94f, 0.98f, 0.42f}, 1, clip);
    }

    // 当前 t 的小标签
    const int labelX = static_cast<int>(layout.panel.x) + 10;
    const int labelY = static_cast<int>(layout.panel.bottom()) - 13;
    drawText(fb, labelX, labelY, "CAM T=", Color{0.62f, 0.72f, 0.78f, 1.0f}, 1, false);
    char buffer[16];
    std::snprintf(buffer, sizeof(buffer), "%.3f", tourT);
    drawText(fb, labelX + textWidth("CAM T="), labelY, buffer, kRoute, 1, false);
}

void drawHelp(b::FrameBuffer& fb) {
    const int w = 620;
    const int h = 380;
    const int x = (fb.width - w) / 2;
    const int y = 96;
    fillRect(fb, static_cast<float>(x), static_cast<float>(y),
             static_cast<float>(w), static_cast<float>(h),
             Color{0.006f, 0.014f, 0.022f, 0.92f});
    drawRectOutline(fb, static_cast<float>(x), static_cast<float>(y),
                    static_cast<float>(w), static_cast<float>(h), kPanelBorder, 1);
    drawText(fb, x + 18, y + 14, "CONTROLS", kWhite, 2, false);
    drawText(fb, x + 18, y + 34, "A/B/C/D  CPU SOFTWARE GALLERY", kDim, 1, false);

    static const char* lines[14] = {
        "SPACE        PAUSE / RESUME TOUR",
        "1..4         PRESET CAMERA POSITIONS",
        "F1 F2 F3     FLAT / GOURAUD / PHONG",
        "F4           SHADOWS ON / OFF",
        "V            COLOUR <-> LIGHT DEPTH MAP",
        "T            RASTER <-> CPU RAY TRACE",
        "I            INDIRECT MIRROR BOUNCE (RT)",
        "L            SELECT MOVE TARGET: LIGHT/BLOCKER",
        "ARROWS       MOVE TARGET IN X/Z",
        "PGUP/PGDN    MOVE TARGET IN Y",
        "[ / ]        CANOPY SUBDIVISION LOW/HIGH",
        "S / O        SAVE SHOT / SHOW-HIDE OVERLAY",
        "LMB MINI-MAP JUMP TO NEAREST ROUTE POINT",
        "ESC          QUIT"
    };
    for (int i = 0; i < 14; ++i) {
        const int ly = y + 60 + i * 21;
        drawText(fb, x + 22, ly, lines[i], (i == 13) ? kGold : Color{0.86f, 0.91f, 0.94f, 1.0f},
                 1, false);
    }
    drawText(fb, x + w - 150, y + h - 24, "H: CLOSE HELP", kCyan, 1, false);
}

} // namespace

void drawOverlay(b::FrameBuffer& frame,
                 const scene::Scene& scene,
                 const nav::CameraPath& path,
                 const nav::CameraState& camera,
                 float tourT,
                 const OverlayState& state) {
    if (frame.empty()) return;

    // 顶栏
    fillRect(frame, 0.0f, 0.0f, static_cast<float>(frame.width), 34.0f, kInk);
    drawText(frame, 12, 8, "MINI 3D GALLERY", kWhite, 2, false);
    drawText(frame, frame.width - 204, 12, "CPU RENDERER", kCyan, 1, false);

    // 状态栏
    const int statusHeight = state.rayStatsLine.empty() ? 38 : 52;
    fillRect(frame, 0.0f, 34.0f, static_cast<float>(frame.width),
             static_cast<float>(statusHeight), Color{0.008f, 0.018f, 0.028f, 0.62f});
    drawText(frame, 12, 39, state.modeLine, kWhite, 1, true);
    drawText(frame, 12, 51, state.detailLine, kDim, 1, true);
    if (!state.rayStatsLine.empty()) {
        drawText(frame, 12, 63, state.rayStatsLine, kGold, 1, true);
    }

    // 底部提示栏
    const float hintY = static_cast<float>(frame.height) - 26.0f;
    fillRect(frame, 0.0f, hintY, static_cast<float>(frame.width), 26.0f,
             Color{0.008f, 0.018f, 0.028f, 0.66f});
    drawText(frame, 12, static_cast<int>(hintY) + 8, state.hintLine, kDim, 1, false);

    if (state.helpVisible) {
        drawHelp(frame);
    } else {
        drawMiniMap(frame, scene, path, camera, tourT, state);
    }
}

bool miniMapPixelToWorld(const scene::Scene& scene,
                         int frameWidth, int frameHeight,
                         int px, int py,
                         float& outX, float& outZ) {
    const MapLayout layout = computeMapLayout(scene, frameWidth, frameHeight);
    const Rect r = layout.content;
    const float fpx = static_cast<float>(px);
    const float fpy = static_cast<float>(py);
    if (fpx < r.x || fpx >= r.right() || fpy < r.y || fpy >= r.bottom()) return false;
    outX = (fpx - layout.centerX) / layout.scale;
    outZ = (fpy - layout.centerY) / layout.scale;
    return true;
}

} // namespace overlay

// ============================================================================
// CPU 光线追踪
// ============================================================================
namespace raytrace {
namespace {

struct Ray {
    m3d::Vec3 origin;
    m3d::Vec3 direction;
};

struct HitTriangle {
    m3d::Vec3 p0, p1, p2;
    m3d::Vec3 n0, n1, n2;
    m3d::Vec2 uv0, uv1, uv2;
    int material = -1;
    int object = -1;
};

struct GeometryObject {
    int objectIndex = -1;
    std::size_t begin = 0;
    std::size_t end = 0;
    m3d::Vec3 bmin;
    m3d::Vec3 bmax;
};

struct Geometry {
    std::vector<HitTriangle> triangles;
    std::vector<GeometryObject> objects;
};

struct Hit {
    float t = 0.0f;
    int object = -1;
    int material = -1;
    m3d::Vec3 point;
    m3d::Vec3 normal;
    m3d::Vec2 uv;
};

m3d::Vec3 background(const m3d::Vec3& dir) {
    // 展厅外壳的暗色环境；只给主射线和镜面射线未命中的方向用。
    const float h = m3d::clampf(dir.y * 0.5f + 0.5f, 0.0f, 1.0f);
    const m3d::Vec3 low(0.004f, 0.006f, 0.010f);
    const m3d::Vec3 high(0.020f, 0.034f, 0.050f);
    return low * (1.0f - h) + high * h;
}

bool intersectAABB(const m3d::Vec3& origin, const m3d::Vec3& dir,
                   const m3d::Vec3& bmin, const m3d::Vec3& bmax,
                   float tMin, float tMax) {
    const float o[3] = {origin.x, origin.y, origin.z};
    const float d[3] = {dir.x, dir.y, dir.z};
    const float lo[3] = {bmin.x, bmin.y, bmin.z};
    const float hi[3] = {bmax.x, bmax.y, bmax.z};
    float t0 = tMin;
    float t1 = tMax;
    for (int axis = 0; axis < 3; ++axis) {
        if (std::fabs(d[axis]) < 1.0e-12f) {
            if (o[axis] < lo[axis] || o[axis] > hi[axis]) return false;
            continue;
        }
        const float inv = 1.0f / d[axis];
        float a = (lo[axis] - o[axis]) * inv;
        float b = (hi[axis] - o[axis]) * inv;
        if (a > b) std::swap(a, b);
        if (a > t0) t0 = a;
        if (b < t1) t1 = b;
        if (t0 > t1) return false;
    }
    return true;
}

bool intersectTriangle(const Ray& ray, const HitTriangle& tri,
                       float tMin, float tMax,
                       float& outT, float& outU, float& outV) {
    const m3d::Vec3 e1 = tri.p1 - tri.p0;
    const m3d::Vec3 e2 = tri.p2 - tri.p0;
    const m3d::Vec3 pvec = m3d::cross(ray.direction, e2);
    const float det = m3d::dot(e1, pvec);
    if (std::fabs(det) < 1.0e-10f) return false;
    const float invDet = 1.0f / det;
    const m3d::Vec3 tvec = ray.origin - tri.p0;
    const float u = m3d::dot(tvec, pvec) * invDet;
    if (u < 0.0f || u > 1.0f) return false;
    const m3d::Vec3 qvec = m3d::cross(tvec, e1);
    const float v = m3d::dot(ray.direction, qvec) * invDet;
    if (v < 0.0f || u + v > 1.0f) return false;
    const float t = m3d::dot(e2, qvec) * invDet;
    if (t < tMin || t > tMax) return false;
    outT = t;
    outU = u;
    outV = v;
    return true;
}

Geometry buildGeometry(const scene::Scene& scene) {
    Geometry geometry;
    for (std::size_t oi = 0; oi < scene.objects.size(); ++oi) {
        const scene::Object& object = scene.objects[oi];
        if (!object.visible || object.mesh.empty()) continue;

        GeometryObject g;
        g.objectIndex = static_cast<int>(oi);
        g.begin = geometry.triangles.size();
        g.bmin = m3d::Vec3(std::numeric_limits<float>::infinity(),
                           std::numeric_limits<float>::infinity(),
                           std::numeric_limits<float>::infinity());
        g.bmax = m3d::Vec3(-std::numeric_limits<float>::infinity(),
                           -std::numeric_limits<float>::infinity(),
                           -std::numeric_limits<float>::infinity());

        const m3d::Mat4 normalMat = m3d::normalMatrix(object.model);
        for (const m3d::Triangle& source : object.mesh.triangles) {
            HitTriangle tri;
            tri.material = source.materialIndex;
            tri.object = static_cast<int>(oi);
            m3d::Vec3 positions[3];
            for (int k = 0; k < 3; ++k) {
                positions[k] = object.model.transformPoint(source.v[k].position);
                m3d::Vec3 n = normalMat.transformDirection(source.v[k].normal);
                n = (m3d::lengthSquared(n) > 1.0e-20f) ? m3d::normalized(n)
                                                       : m3d::Vec3(0.0f, 1.0f, 0.0f);
                if (k == 0) tri.n0 = n;
                else if (k == 1) tri.n1 = n;
                else tri.n2 = n;
                if (k == 0) tri.uv0 = source.v[k].uv;
                else if (k == 1) tri.uv1 = source.v[k].uv;
                else tri.uv2 = source.v[k].uv;

                g.bmin.x = std::min(g.bmin.x, positions[k].x);
                g.bmin.y = std::min(g.bmin.y, positions[k].y);
                g.bmin.z = std::min(g.bmin.z, positions[k].z);
                g.bmax.x = std::max(g.bmax.x, positions[k].x);
                g.bmax.y = std::max(g.bmax.y, positions[k].y);
                g.bmax.z = std::max(g.bmax.z, positions[k].z);
            }
            tri.p0 = positions[0];
            tri.p1 = positions[1];
            tri.p2 = positions[2];
            geometry.triangles.push_back(tri);
        }
        g.end = geometry.triangles.size();
        if (g.end > g.begin) geometry.objects.push_back(g);
    }
    return geometry;
}

bool closestHit(const Geometry& geometry, const scene::Scene& scene,
                const Ray& ray, float tMin, float tMax,
                bool ignoreLightMarkers, Hit& hit) {
    bool found = false;
    float bestT = tMax;
    for (const GeometryObject& go : geometry.objects) {
        if (ignoreLightMarkers && scene.objects[static_cast<std::size_t>(go.objectIndex)].isLightMarker) {
            continue;
        }
        if (!intersectAABB(ray.origin, ray.direction, go.bmin, go.bmax, tMin, bestT)) continue;
        for (std::size_t i = go.begin; i < go.end; ++i) {
            const HitTriangle& tri = geometry.triangles[i];
            float t = 0.0f, u = 0.0f, v = 0.0f;
            if (!intersectTriangle(ray, tri, tMin, bestT, t, u, v)) continue;
            bestT = t;
            found = true;
            hit.t = t;
            hit.object = tri.object;
            hit.material = tri.material;
            hit.point = ray.origin + ray.direction * t;
            const float w = 1.0f - u - v;
            m3d::Vec3 n = tri.n0 * w + tri.n1 * u + tri.n2 * v;
            if (m3d::lengthSquared(n) < 1.0e-16f) {
                n = m3d::cross(tri.p1 - tri.p0, tri.p2 - tri.p0);
            }
            hit.normal = m3d::normalized(n);
            hit.uv = tri.uv0 * w + tri.uv1 * u + tri.uv2 * v;
        }
    }
    return found;
}

bool anyHit(const Geometry& geometry, const scene::Scene& scene, const Ray& ray,
            float tMin, float tMax) {
    for (const GeometryObject& go : geometry.objects) {
        if (scene.objects[static_cast<std::size_t>(go.objectIndex)].isLightMarker) continue;
        if (!intersectAABB(ray.origin, ray.direction, go.bmin, go.bmax, tMin, tMax)) continue;
        for (std::size_t i = go.begin; i < go.end; ++i) {
            float t = 0.0f, u = 0.0f, v = 0.0f;
            if (intersectTriangle(ray, geometry.triangles[i], tMin, tMax, t, u, v)) return true;
        }
    }
    return false;
}

m3d::Vec3 shadeSurface(const Geometry& geometry, const scene::Scene& scene,
                       const Ray& ray, const Hit& hit, float epsilon, Stats& stats) {
    const scene::Object& object = scene.objects[static_cast<std::size_t>(hit.object)];
    const scene::Material& material = object.materialFor(hit.material);

    m3d::Vec3 normal = m3d::normalized(hit.normal);
    if (m3d::lengthSquared(normal) < 1.0e-20f) {
        normal = m3d::Vec3(0.0f, 1.0f, 0.0f);
    }
    // 双面材质：让法线朝向入射线一侧。
    if (m3d::dot(normal, ray.direction) > 0.0f) normal = -normal;

    const m3d::Vec3 viewDir = m3d::normalized(ray.origin - hit.point);
    const m3d::Vec3 albedo = material.albedo(hit.uv);

    float shadowFactor = 1.0f;
    if (!object.isLightMarker) {
        m3d::Vec3 toLight = scene.light.position - hit.point;
        const float distance = m3d::length(toLight);
        if (distance > 1.0e-6f) {
            toLight = toLight * (1.0f / distance);
            const Ray shadowRay{hit.point + normal * epsilon, toLight};
            ++stats.shadowRays;
            if (anyHit(geometry, scene, shadowRay, epsilon, distance - epsilon)) {
                shadowFactor = 0.0f;
            }
        }
    }

    scene::Material lit = material;
    lit.diffuse = albedo;
    return lighting::computeLighting(hit.point, normal, viewDir, lit, scene.light, shadowFactor);
}

m3d::Vec3 tracePrimary(const Geometry& geometry, const scene::Scene& scene,
                       const Ray& ray, const Options& options, float epsilon,
                       Stats& stats, bool& didHit, Hit& primaryHit) {
    didHit = false;
    ++stats.primaryRays;

    if (!closestHit(geometry, scene, ray, epsilon, 1.0e9f, false, primaryHit)) {
        return background(ray.direction);
    }
    didHit = true;
    ++stats.primaryHits;

    const scene::Object& object = scene.objects[static_cast<std::size_t>(primaryHit.object)];
    const scene::Material& material = object.materialFor(primaryHit.material);
    const m3d::Vec3 direct = shadeSurface(geometry, scene, ray, primaryHit, epsilon, stats);
    m3d::Vec3 radiance = direct;

    if (options.indirect && material.reflectivity > 0.001f && options.maxBounces >= 1) {
        m3d::Vec3 normal = m3d::normalized(primaryHit.normal);
        if (m3d::dot(normal, ray.direction) > 0.0f) normal = -normal;
        const m3d::Vec3 rdir = m3d::normalized(ray.direction -
                                               normal * (2.0f * m3d::dot(ray.direction, normal)));
        const Ray reflectionRay{primaryHit.point + normal * epsilon, rdir};

        // 实验 3 的记录样本优先取一个真正有镜面强度的表面（抛光地面/镜面），
        // 避免只记到反射率很低的天花板/织物。
        ++stats.reflectionRays;
        Hit reflectedHit;
        if (closestHit(geometry, scene, reflectionRay, epsilon, 1.0e9f, false, reflectedHit)) {
            ++stats.reflectionHits;
            const m3d::Vec3 reflected =
                shadeSurface(geometry, scene, reflectionRay, reflectedHit, epsilon, stats);
            radiance += reflected * material.reflectivity;

            // 实验 3 的记录样本优先取一个真正有镜面强度的表面（抛光地面/镜面），
            // 避免只记到反射率很低的天花板/织物。只有反射射线真正命中才记录。
            if (!stats.reflectionSample && material.reflectivity >= 0.10f) {
                const scene::Object& ro =
                    scene.objects[static_cast<std::size_t>(reflectedHit.object)];
                stats.reflectionSample = true;
                stats.reflectionOrigin = reflectionRay.origin;
                stats.reflectionDirection = rdir;
                stats.reflectionObject = reflectedHit.object;
                stats.reflectionMaterial = reflectedHit.material;
                stats.reflectionT = reflectedHit.t;
                stats.reflectionPoint = reflectedHit.point;
                stats.reflectionAlbedo = ro.materialFor(reflectedHit.material).albedo(reflectedHit.uv);
                stats.reflectionRadiance = reflected;
            }
        } else {
            radiance += background(rdir) * material.reflectivity;
        }
    }

    return radiance;
}

Ray makeCameraRay(const nav::CameraState& camera, float aspect,
                  int px, int py, int width, int height) {
    const m3d::Vec3 forward = m3d::normalized(camera.target - camera.eye);
    m3d::Vec3 right = m3d::cross(forward, camera.up);
    if (m3d::lengthSquared(right) < 1.0e-12f) {
        right = m3d::cross(forward, m3d::Vec3(0.0f, 0.0f, 1.0f));
    }
    right = m3d::normalized(right);
    const m3d::Vec3 up = m3d::cross(right, forward);

    const float ndcX = ((static_cast<float>(px) + 0.5f) / static_cast<float>(width)) * 2.0f - 1.0f;
    const float ndcY = 1.0f - ((static_cast<float>(py) + 0.5f) / static_cast<float>(height)) * 2.0f;
    const float tanHalf = std::tan(m3d::radians(camera.fovYDegrees) * 0.5f);
    const m3d::Vec3 dir = m3d::normalized(forward +
                                          right * (ndcX * tanHalf * aspect) +
                                          up * (ndcY * tanHalf));
    return Ray{camera.eye, dir};
}

} // namespace

void render(const scene::Scene& scene,
            const nav::CameraState& camera,
            const Options& options,
            b::FrameBuffer& out,
            Stats* statsOut) {
    Stats stats;
    stats.width = options.width;
    stats.height = options.height;
    stats.indirect = options.indirect;
    stats.objects = 0;

    const auto start = std::chrono::steady_clock::now();

    out.resize(options.width, options.height);
    out.clear(b::packColor(0.02f, 0.025f, 0.035f, 1.0f));

    if (options.width > 0 && options.height > 0) {
        const Geometry geometry = buildGeometry(scene);
        stats.triangles = static_cast<long long>(geometry.triangles.size());
        stats.objects = static_cast<long long>(geometry.objects.size());

        const float aspect = camera.aspect;
        const float epsilon = std::max(1.0e-5f, options.epsilon);

        for (int y = 0; y < options.height; ++y) {
            for (int x = 0; x < options.width; ++x) {
                const Ray ray = makeCameraRay(camera, aspect, x, y,
                                              options.width, options.height);
                bool hit = false;
                Hit hitInfo;
                const m3d::Vec3 radiance =
                    tracePrimary(geometry, scene, ray, options, epsilon, stats, hit, hitInfo);
                const m3d::Vec3 display = scene::linearToSrgb(radiance);
                out.color[static_cast<std::size_t>(y) * options.width + x] =
                    b::packColor(display.x, display.y, display.z, 1.0f);

                if (x == options.width / 2 && y == options.height / 2) {
                    stats.centerHit = hit;
                    if (hit) {
                        stats.centerObject = hitInfo.object;
                        stats.centerMaterial = hitInfo.material;
                        stats.centerT = hitInfo.t;
                        stats.centerPoint = hitInfo.point;
                        const scene::Object& object =
                            scene.objects[static_cast<std::size_t>(hitInfo.object)];
                        stats.centerAlbedo =
                            object.materialFor(hitInfo.material).albedo(hitInfo.uv);
                        stats.centerRadiance = radiance;
                    }
                }
            }
        }
    }

    const auto end = std::chrono::steady_clock::now();
    stats.seconds = std::chrono::duration<double>(end - start).count();
    if (statsOut) *statsOut = stats;
}

} // namespace raytrace
