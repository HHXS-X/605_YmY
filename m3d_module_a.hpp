// ============================================================================
// 《迷你三维展厅》PBL  —— 模块 A：几何与模型管线（单头文件版）
// 负责人：童昊喆
//
// 用法：把本文件放到 main.cpp 旁边，然后：
//     #include "m3d_module_a.hpp"
// 即可直接调用 OBJ 解析、Bezier/B 样条曲面、矩阵变换、视景体裁剪。
//
// 注意：
//   1. 本文件是自包含的，所有实现都带 inline，可被多个 .cpp 包含。
//   2. 使用本文件时，不要再把 src/*.cpp 一起编译，否则会重复定义。
//   3. 本文件由 tools/make_single_header.py 从 include/m3d/*.hpp 和
//      src/*.cpp 合并生成；修改模块 A 时请改源文件后重新生成。
// ============================================================================
#pragma once
#ifndef M3D_MODULE_A_HPP
#define M3D_MODULE_A_HPP

#include <algorithm>
#include <array>
#include <cctype>
#include <cerrno>
#include <climits>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <fstream>
#include <istream>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>
#ifdef _WIN32
#include <filesystem>
#endif

// ============================================================================
// 声明部分
// ============================================================================

// ---------------------------------------------------------------------------
// include/m3d/math.hpp
// ---------------------------------------------------------------------------
namespace m3d {

constexpr float kPi = 3.14159265358979323846f;

inline float radians(float degrees) { return degrees * (kPi / 180.0f); }
inline float degrees(float radiansValue) { return radiansValue * (180.0f / kPi); }

inline float clampf(float value, float low, float high) {
    return value < low ? low : (value > high ? high : value);
}

// ---------------------------------------------------------------------------
// Vec2
// ---------------------------------------------------------------------------
struct Vec2 {
    float x = 0.0f;
    float y = 0.0f;

    Vec2() = default;
    Vec2(float x_, float y_) : x(x_), y(y_) {}

    Vec2 operator+(const Vec2& rhs) const { return Vec2(x + rhs.x, y + rhs.y); }
    Vec2 operator-(const Vec2& rhs) const { return Vec2(x - rhs.x, y - rhs.y); }
    Vec2 operator*(float s) const { return Vec2(x * s, y * s); }
    Vec2 operator/(float s) const { return Vec2(x / s, y / s); }
    Vec2 operator-() const { return Vec2(-x, -y); }

    Vec2& operator+=(const Vec2& rhs) {
        x += rhs.x;
        y += rhs.y;
        return *this;
    }
    Vec2& operator-=(const Vec2& rhs) {
        x -= rhs.x;
        y -= rhs.y;
        return *this;
    }
    Vec2& operator*=(float s) {
        x *= s;
        y *= s;
        return *this;
    }
};

inline Vec2 operator*(float s, const Vec2& v) { return v * s; }
inline float dot(const Vec2& a, const Vec2& b) { return a.x * b.x + a.y * b.y; }
inline float lengthSquared(const Vec2& v) { return dot(v, v); }
inline float length(const Vec2& v) { return std::sqrt(lengthSquared(v)); }
inline Vec2 normalized(const Vec2& v) {
    const float len = length(v);
    return len > 1.0e-8f ? v / len : Vec2(0.0f, 0.0f);
}

// ---------------------------------------------------------------------------
// Vec3
// ---------------------------------------------------------------------------
struct Vec3 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;

    Vec3() = default;
    Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}

    Vec3 operator+(const Vec3& rhs) const { return Vec3(x + rhs.x, y + rhs.y, z + rhs.z); }
    Vec3 operator-(const Vec3& rhs) const { return Vec3(x - rhs.x, y - rhs.y, z - rhs.z); }
    Vec3 operator*(float s) const { return Vec3(x * s, y * s, z * s); }
    Vec3 operator/(float s) const { return Vec3(x / s, y / s, z / s); }
    Vec3 operator-() const { return Vec3(-x, -y, -z); }

    Vec3& operator+=(const Vec3& rhs) {
        x += rhs.x;
        y += rhs.y;
        z += rhs.z;
        return *this;
    }
    Vec3& operator-=(const Vec3& rhs) {
        x -= rhs.x;
        y -= rhs.y;
        z -= rhs.z;
        return *this;
    }
    Vec3& operator*=(float s) {
        x *= s;
        y *= s;
        z *= s;
        return *this;
    }
};

inline Vec3 operator*(float s, const Vec3& v) { return v * s; }
inline float dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 cross(const Vec3& a, const Vec3& b) {
    return Vec3(a.y * b.z - a.z * b.y,
                a.z * b.x - a.x * b.z,
                a.x * b.y - a.y * b.x);
}
inline float lengthSquared(const Vec3& v) { return dot(v, v); }
inline float length(const Vec3& v) { return std::sqrt(lengthSquared(v)); }
inline Vec3 normalized(const Vec3& v) {
    const float len = length(v);
    return len > 1.0e-8f ? v / len : Vec3(0.0f, 0.0f, 0.0f);
}

// ---------------------------------------------------------------------------
// Vec4（齐次坐标）
// ---------------------------------------------------------------------------
struct Vec4 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float w = 1.0f;

    Vec4() = default;
    Vec4(float x_, float y_, float z_, float w_) : x(x_), y(y_), z(z_), w(w_) {}

    Vec4 operator+(const Vec4& rhs) const {
        return Vec4(x + rhs.x, y + rhs.y, z + rhs.z, w + rhs.w);
    }
    Vec4 operator-(const Vec4& rhs) const {
        return Vec4(x - rhs.x, y - rhs.y, z - rhs.z, w - rhs.w);
    }
    Vec4 operator*(float s) const { return Vec4(x * s, y * s, z * s, w * s); }
    Vec4 operator/(float s) const { return Vec4(x / s, y / s, z / s, w / s); }
    Vec4 operator-() const { return Vec4(-x, -y, -z, -w); }
};

inline Vec4 operator*(float s, const Vec4& v) { return v * s; }
inline float dot(const Vec4& a, const Vec4& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
}

// ---------------------------------------------------------------------------
// Mat4
// ---------------------------------------------------------------------------
struct Mat4 {
    // 列主序：m[col * 4 + row]
    float m[16];

    // 默认构造为单位矩阵（与常用数学库习惯一致）。
    Mat4();

    static Mat4 identity();
    static Mat4 zero();

    static Mat4 translation(const Vec3& t);
    static Mat4 scaling(const Vec3& s);
    static Mat4 scaling(float s);
    static Mat4 rotationX(float angleRadians);
    static Mat4 rotationY(float angleRadians);
    static Mat4 rotationZ(float angleRadians);
    // 绕过原点的任意轴旋转（Rodrigues 公式），axis 不必预先归一化。
    static Mat4 rotation(const Vec3& axis, float angleRadians);

    // 视点变换：右手系，相机位于 eye，朝 target 观察，up 仅用于确定上方向。
    static Mat4 lookAt(const Vec3& eye, const Vec3& target, const Vec3& up);
    // 投影变换：fovyRadians 为垂直视场角，aspect = 宽 / 高，near/far 为相机前方距离。
    static Mat4 perspective(float fovyRadians, float aspect, float nearPlane, float farPlane);
    // 正交投影（同样以相机前方距离给出 near/far）。
    static Mat4 orthographic(float left, float right, float bottom, float top,
                             float nearPlane, float farPlane);

    Mat4 operator*(const Mat4& rhs) const;
    Vec4 operator*(const Vec4& rhs) const;

    // 对点做齐次变换并除以 w；对方向（法线）只乘 3x3 部分、不平移。
    Vec3 transformPoint(const Vec3& p) const;
    Vec3 transformDirection(const Vec3& d) const;

    Mat4 transposed() const;
    // 高斯-约当求逆；矩阵奇异时返回单位矩阵。
    Mat4 inverted() const;

    float& at(int row, int col) { return m[col * 4 + row]; }
    float at(int row, int col) const { return m[col * 4 + row]; }
};

inline Vec4 operator*(const Vec4& v, const Mat4& m) { return m * v; }

// 法线矩阵 = (模型矩阵左上角 3x3 的逆矩阵)^T。
// 非等比缩放时不能直接乘以模型矩阵的 3x3 部分，否则法线不再垂直于表面。
Mat4 normalMatrix(const Mat4& model);

} // namespace m3d

// ---------------------------------------------------------------------------
// include/m3d/mesh.hpp
// ---------------------------------------------------------------------------
namespace m3d {

// 一个角点（顶点属性）。法线应为单位向量；解析器会对缺失/过短的法线做处理。
struct Vertex {
    Vec3 position;
    Vec3 normal;
    Vec2 uv;

    Vertex() = default;
    Vertex(const Vec3& position_, const Vec3& normal_, const Vec2& uv_)
        : position(position_), normal(normal_), uv(uv_) {}
};

// 一个三角面。materialIndex 对应 ObjLoadResult::materialNames 的下标，
// -1 表示该面没有指定 usemtl。
struct Triangle {
    Vertex v[3];
    int materialIndex = -1;
};

// 一个网格（可来自 OBJ，也可由自由曲面采样得到）。
struct Mesh {
    std::string name;
    std::vector<Triangle> triangles;

    bool empty() const { return triangles.empty(); }
    std::size_t triangleCount() const { return triangles.size(); }
};

// 轴对齐包围盒，方便后续相机取景或做粗裁剪。
struct Bounds {
    bool valid = false;
    Vec3 min;
    Vec3 max;

    Vec3 center() const { return (min + max) * 0.5f; }
    Vec3 size() const { return max - min; }
};

Bounds computeBounds(const Mesh& mesh);

} // namespace m3d

// ---------------------------------------------------------------------------
// include/m3d/surface.hpp
// ---------------------------------------------------------------------------
namespace m3d {

// 自由曲面采样得到的规则网格：
//   vertices 按行优先存储，下标 = iv * (segU + 1) + iu，
//   iu ∈ [0, segU]，iv ∈ [0, segV]。
// 每个顶点已包含位置、解析法线和参数 (u, v)。
struct SurfaceGrid {
    int segU = 0;
    int segV = 0;
    std::vector<Vertex> vertices;

    int index(int iu, int iv) const { return iv * (segU + 1) + iu; }
    int columns() const { return segU + 1; }
    int rows() const { return segV + 1; }
    bool valid() const {
        return segU >= 1 && segV >= 1 &&
               vertices.size() ==
                   static_cast<std::size_t>(segU + 1) * static_cast<std::size_t>(segV + 1);
    }

    Vertex& at(int iu, int iv) { return vertices[static_cast<std::size_t>(index(iu, iv))]; }
    const Vertex& at(int iu, int iv) const {
        return vertices[static_cast<std::size_t>(index(iu, iv))];
    }
};

// 把规则网格转成三角形网格。
// 每个格子分成两个三角形：(a,b,c) 与 (b,d,c)，绕序与 +法线方向一致。
// doubleSided=true 时会再追加一套反向绕序，并把法线取反，便于从背面观察。
Mesh surfaceGridToMesh(const SurfaceGrid& grid,
                       bool doubleSided = false,
                       const std::string& name = "surface");

} // namespace m3d

// ---------------------------------------------------------------------------
// include/m3d/obj_loader.hpp
// ---------------------------------------------------------------------------
namespace m3d {

struct ObjLoadOptions {
    // 角点没有 vn 时，是否用所在面的几何法线补上。
    // 关掉后缺失法线保持 (0,0,0)，由后续着色模块自行决定。
    bool computeMissingNormals = true;
};

struct ObjLoadResult {
    Mesh mesh;
    std::vector<std::string> materialNames; // usemtl 名称 -> 下标

    std::vector<std::string> warnings;      // 跳过的小面等非致命问题
    std::string error;                      // 非空表示解析失败

    std::size_t faceCount = 0;              // 读到的 f 行数量（多边形）
    std::size_t skippedFaces = 0;           // 顶点数不足 3 等被跳过的面

    bool success() const { return error.empty(); }
};

// 从流/字符串解析。sourceName 仅用于错误信息与网格名称。
ObjLoadResult parseObj(std::istream& input,
                       const std::string& sourceName = "<stream>",
                       const ObjLoadOptions& options = {});

// 从文件解析。失败时 error 会有说明，成功时 mesh 可用。
ObjLoadResult loadObj(const std::string& path, const ObjLoadOptions& options = {});
#ifdef _WIN32
ObjLoadResult loadObj(const std::wstring& path, const ObjLoadOptions& options = {});
#endif

} // namespace m3d

// ---------------------------------------------------------------------------
// include/m3d/bezier_surface.hpp
// ---------------------------------------------------------------------------
namespace m3d {

class BezierPatch {
public:
    // 默认是一块 z=0 平面上的 1x1 方片，便于直接观察采样网格。
    BezierPatch();
    explicit BezierPatch(const std::array<Vec3, 16>& controlPoints);

    void setControlPoint(int iu, int iv, const Vec3& point);
    const Vec3& controlPoint(int iu, int iv) const;

    // Bernstein 基函数求值：P(u,v) = Σ_i Σ_j B_i^3(u) B_j^3(v) P_ij。
    Vec3 evaluate(float u, float v) const;

    // 解析偏导与法线。法线 = normalize(∂P/∂u × ∂P/∂v)。
    Vec3 tangentU(float u, float v) const;
    Vec3 tangentV(float u, float v) const;
    Vec3 normal(float u, float v) const;

    // 采样成 (segU+1) x (segV+1) 的顶点网格。
    SurfaceGrid sample(int segU, int segV) const;

    // 采样后三角化，可直接交给后续光栅化模块。
    Mesh tessellate(int segU, int segV,
                    bool doubleSided = false,
                    const std::string& name = "bezier") const;

private:
    std::array<Vec3, 16> control_;
};

} // namespace m3d

// ---------------------------------------------------------------------------
// include/m3d/bspline_surface.hpp
// ---------------------------------------------------------------------------
namespace m3d {

class BSplineSurface {
public:
    // 默认是一块 4x4 三次、z=0 平面上的 1x1 方片。
    BSplineSurface();
    BSplineSurface(int degreeU, int degreeV,
                   int controlU, int controlV,
                   const std::vector<Vec3>& controlPoints);

    bool valid() const { return valid_; }
    int degreeU() const { return degreeU_; }
    int degreeV() const { return degreeV_; }
    int controlU() const { return controlU_; }
    int controlV() const { return controlV_; }

    // 两端重节点的均匀节点向量。controlCount 是控制点个数，degree 是次数。
    // 对于次数 p、控制点数 n，返回 n+p+1 个节点。
    static std::vector<float> makeClampedUniformKnots(int controlCount, int degree);

    void setControlPoint(int iu, int iv, const Vec3& point);
    const Vec3& controlPoint(int iu, int iv) const;

    // Cox-de Boor / de Boor 求值：P(u,v) = Σ_i Σ_j N_i^p(u) N_j^q(v) P_ij。
    Vec3 evaluate(float u, float v) const;

    // 解析偏导：对 u 方向求导后，控制点变为
    //   Q_ij = p * (P_{i+1,j} - P_ij) / (U_{i+p+1} - U_{i+1})，
    // 次数降为 p-1，节点向量去掉首尾各一个节点。
    Vec3 tangentU(float u, float v) const;
    Vec3 tangentV(float u, float v) const;
    Vec3 normal(float u, float v) const;

    SurfaceGrid sample(int segU, int segV) const;
    Mesh tessellate(int segU, int segV,
                    bool doubleSided = false,
                    const std::string& name = "bspline") const;

private:
    Vec3 evaluateGrid(const std::vector<Vec3>& control,
                      int controlU, int controlV,
                      int degreeU, int degreeV,
                      const std::vector<float>& knotsU,
                      const std::vector<float>& knotsV,
                      float u, float v) const;

    int degreeU_ = 3;
    int degreeV_ = 3;
    int controlU_ = 4;
    int controlV_ = 4;
    bool valid_ = false;

    std::vector<Vec3> control_;
    std::vector<float> knotsU_;
    std::vector<float> knotsV_;
};

} // namespace m3d

// ---------------------------------------------------------------------------
// include/m3d/clipping.hpp
// ---------------------------------------------------------------------------
namespace m3d {

enum class ClipPlane : int {
    Near = 0,
    Far,
    Left,
    Right,
    Bottom,
    Top,
    Count
};

constexpr int kClipPlaneCount = static_cast<int>(ClipPlane::Count);

// 进入裁剪的顶点：齐次裁剪坐标 + 后续着色需要的属性。
struct ClipVertex {
    Vec4 clipPosition;
    Vec3 worldPosition;
    Vec3 worldNormal;
    Vec2 uv;
};

struct ClipTriangle {
    ClipVertex v[3];
    int materialIndex = -1;
};

// 记录“某个平面切出某个新顶点”，可用于实验 1 的日志/证据。
struct ClipEvent {
    ClipPlane plane;
    ClipVertex vertex;
};

struct ClipStats {
    int inputTriangles = 0;
    int outputTriangles = 0;
    int trianglesWithNewVertices = 0;
    int fullyClippedTriangles = 0;
    int generatedVertices = 0;
    std::array<int, kClipPlaneCount> generatedByPlane{};
};

const char* clipPlaneName(ClipPlane plane);
float signedDistance(const ClipVertex& vertex, ClipPlane plane);

// 沿 S->E 线性插值全部属性（法线插值后重新归一化）。
ClipVertex interpolateClipVertex(const ClipVertex& s, const ClipVertex& e, float t);

// 裁剪一个三角形。stats 若不为空，会按本次调用清零后再统计；events 追加。
std::vector<ClipTriangle> clipTriangle(const ClipTriangle& triangle,
                                       ClipStats* stats = nullptr,
                                       std::vector<ClipEvent>* events = nullptr);

// 裁剪一组三角形。stats 若不为空，会按本次调用清零后汇总；events 追加。
std::vector<ClipTriangle> clipTriangles(const std::vector<ClipTriangle>& triangles,
                                        ClipStats* stats = nullptr,
                                        std::vector<ClipEvent>* events = nullptr);

} // namespace m3d

// ---------------------------------------------------------------------------
// include/m3d/pipeline.hpp
// ---------------------------------------------------------------------------
namespace m3d {

// 只做“模型 -> 世界 -> 视图 -> 裁剪空间”的变换，不做视景体裁剪。
std::vector<ClipTriangle> transformMesh(const Mesh& mesh,
                                        const Mat4& model,
                                        const Mat4& view,
                                        const Mat4& projection);

struct GeometryStageResult {
    std::vector<ClipTriangle> triangles;
    ClipStats stats;
};

// 变换 + 六平面裁剪。clipEvents 若不为空，会追加每个被平面切出的新顶点，
// 可用于实验 1（几何与纹理）记录新顶点及其 UV。
GeometryStageResult runGeometryStage(const Mesh& mesh,
                                     const Mat4& model,
                                     const Mat4& view,
                                     const Mat4& projection,
                                     std::vector<ClipEvent>* clipEvents = nullptr);

} // namespace m3d

// ============================================================================
// 实现部分（所有函数均为 inline）
// ============================================================================

// ---------------------------------------------------------------------------
// src/matrix.cpp
// ---------------------------------------------------------------------------
namespace m3d {

inline Mat4::Mat4() {
    for (float& value : m) value = 0.0f;
    m[0] = m[5] = m[10] = m[15] = 1.0f;
}

inline Mat4 Mat4::identity() { return Mat4(); }

inline Mat4 Mat4::zero() {
    Mat4 r;
    for (float& value : r.m) value = 0.0f;
    return r;
}

inline Mat4 Mat4::translation(const Vec3& t) {
    Mat4 r;
    r.m[12] = t.x;
    r.m[13] = t.y;
    r.m[14] = t.z;
    return r;
}

inline Mat4 Mat4::scaling(const Vec3& s) {
    Mat4 r;
    r.m[0] = s.x;
    r.m[5] = s.y;
    r.m[10] = s.z;
    return r;
}

inline Mat4 Mat4::scaling(float s) { return scaling(Vec3(s, s, s)); }

inline Mat4 Mat4::rotationX(float angleRadians) {
    const float c = std::cos(angleRadians);
    const float s = std::sin(angleRadians);
    Mat4 r;
    // [1  0  0]
    // [0  c -s]
    // [0  s  c]
    r.m[5] = c;
    r.m[6] = s;
    r.m[9] = -s;
    r.m[10] = c;
    return r;
}

inline Mat4 Mat4::rotationY(float angleRadians) {
    const float c = std::cos(angleRadians);
    const float s = std::sin(angleRadians);
    Mat4 r;
    // [ c 0 s]
    // [ 0 1 0]
    // [-s 0 c]
    r.m[0] = c;
    r.m[2] = -s;
    r.m[8] = s;
    r.m[10] = c;
    return r;
}

inline Mat4 Mat4::rotationZ(float angleRadians) {
    const float c = std::cos(angleRadians);
    const float s = std::sin(angleRadians);
    Mat4 r;
    // [c -s 0]
    // [s  c 0]
    // [0  0 1]
    r.m[0] = c;
    r.m[1] = s;
    r.m[4] = -s;
    r.m[5] = c;
    return r;
}

inline Mat4 Mat4::rotation(const Vec3& axis, float angleRadians) {
    const Vec3 a = normalized(axis);
    if (lengthSquared(a) < 1.0e-16f) return Mat4::identity();

    const float x = a.x;
    const float y = a.y;
    const float z = a.z;
    const float c = std::cos(angleRadians);
    const float s = std::sin(angleRadians);
    const float t = 1.0f - c;

    // Rodrigues：R = c*I + s*[a]_x + (1-c)*a*a^T
    Mat4 r;
    r.m[0] = t * x * x + c;
    r.m[1] = t * x * y + s * z;
    r.m[2] = t * x * z - s * y;

    r.m[4] = t * x * y - s * z;
    r.m[5] = t * y * y + c;
    r.m[6] = t * y * z + s * x;

    r.m[8] = t * x * z + s * y;
    r.m[9] = t * y * z - s * x;
    r.m[10] = t * z * z + c;
    return r;
}

inline Mat4 Mat4::lookAt(const Vec3& eye, const Vec3& target, const Vec3& up) {
    // 相机观察方向 f（指向场景），右方向 s，上方向 u。
    const Vec3 f = normalized(target - eye);
    Vec3 s = cross(f, up);
    if (lengthSquared(s) < 1.0e-12f) {
        // up 与视线平行时换一个参考方向上向，避免矩阵退化。
        const Vec3 fallbackUp = std::fabs(f.y) < 0.9f ? Vec3(0.0f, 1.0f, 0.0f) : Vec3(0.0f, 0.0f, 1.0f);
        s = cross(f, fallbackUp);
    }
    s = normalized(s);
    const Vec3 u = cross(s, f);

    // 视图矩阵的三行分别是 s、u、-f，最后一列是平移量。
    Mat4 r;
    r.m[0] = s.x;
    r.m[1] = u.x;
    r.m[2] = -f.x;
    r.m[3] = 0.0f;

    r.m[4] = s.y;
    r.m[5] = u.y;
    r.m[6] = -f.y;
    r.m[7] = 0.0f;

    r.m[8] = s.z;
    r.m[9] = u.z;
    r.m[10] = -f.z;
    r.m[11] = 0.0f;

    r.m[12] = -dot(s, eye);
    r.m[13] = -dot(u, eye);
    r.m[14] = dot(f, eye);
    r.m[15] = 1.0f;
    return r;
}

inline Mat4 Mat4::perspective(float fovyRadians, float aspect, float nearPlane, float farPlane) {
    // 标准 OpenGL 透视矩阵：相机看向 -Z。
    Mat4 r = Mat4::zero();
    const float f = 1.0f / std::tan(fovyRadians * 0.5f);
    r.m[0] = f / aspect;
    r.m[5] = f;
    r.m[10] = (farPlane + nearPlane) / (nearPlane - farPlane);
    r.m[11] = -1.0f;
    r.m[14] = (2.0f * farPlane * nearPlane) / (nearPlane - farPlane);
    return r;
}

inline Mat4 Mat4::orthographic(float left, float right, float bottom, float top,
                        float nearPlane, float farPlane) {
    Mat4 r = Mat4::zero();
    r.m[0] = 2.0f / (right - left);
    r.m[5] = 2.0f / (top - bottom);
    r.m[10] = -2.0f / (farPlane - nearPlane);
    r.m[12] = -(right + left) / (right - left);
    r.m[13] = -(top + bottom) / (top - bottom);
    r.m[14] = -(farPlane + nearPlane) / (farPlane - nearPlane);
    r.m[15] = 1.0f;
    return r;
}

inline Mat4 Mat4::operator*(const Mat4& rhs) const {
    Mat4 r = Mat4::zero();
    for (int col = 0; col < 4; ++col) {
        for (int row = 0; row < 4; ++row) {
            float sum = 0.0f;
            for (int k = 0; k < 4; ++k) {
                sum += m[k * 4 + row] * rhs.m[col * 4 + k];
            }
            r.m[col * 4 + row] = sum;
        }
    }
    return r;
}

inline Vec4 Mat4::operator*(const Vec4& v) const {
    return Vec4(
        m[0] * v.x + m[4] * v.y + m[8] * v.z + m[12] * v.w,
        m[1] * v.x + m[5] * v.y + m[9] * v.z + m[13] * v.w,
        m[2] * v.x + m[6] * v.y + m[10] * v.z + m[14] * v.w,
        m[3] * v.x + m[7] * v.y + m[11] * v.z + m[15] * v.w);
}

inline Vec3 Mat4::transformPoint(const Vec3& p) const {
    const Vec4 r = *this * Vec4(p.x, p.y, p.z, 1.0f);
    if (std::fabs(r.w) > 1.0e-8f) {
        return Vec3(r.x / r.w, r.y / r.w, r.z / r.w);
    }
    return Vec3(r.x, r.y, r.z);
}

inline Vec3 Mat4::transformDirection(const Vec3& d) const {
    return Vec3(m[0] * d.x + m[4] * d.y + m[8] * d.z,
                m[1] * d.x + m[5] * d.y + m[9] * d.z,
                m[2] * d.x + m[6] * d.y + m[10] * d.z);
}

inline Mat4 Mat4::transposed() const {
    Mat4 r = Mat4::zero();
    for (int row = 0; row < 4; ++row) {
        for (int col = 0; col < 4; ++col) {
            r.at(row, col) = at(col, row);
        }
    }
    return r;
}

inline Mat4 Mat4::inverted() const {
    double a[4][4];
    double inv[4][4];

    for (int row = 0; row < 4; ++row) {
        for (int col = 0; col < 4; ++col) {
            a[row][col] = static_cast<double>(at(row, col));
            inv[row][col] = (row == col) ? 1.0 : 0.0;
        }
    }

    for (int col = 0; col < 4; ++col) {
        int pivotRow = col;
        double best = std::fabs(a[col][col]);
        for (int row = col + 1; row < 4; ++row) {
            const double candidate = std::fabs(a[row][col]);
            if (candidate > best) {
                best = candidate;
                pivotRow = row;
            }
        }
        if (best < 1.0e-12) return Mat4::identity();

        if (pivotRow != col) {
            for (int j = 0; j < 4; ++j) {
                std::swap(a[col][j], a[pivotRow][j]);
                std::swap(inv[col][j], inv[pivotRow][j]);
            }
        }

        const double pivot = a[col][col];
        for (int j = 0; j < 4; ++j) {
            a[col][j] /= pivot;
            inv[col][j] /= pivot;
        }

        for (int row = 0; row < 4; ++row) {
            if (row == col) continue;
            const double factor = a[row][col];
            if (std::fabs(factor) < 1.0e-30) continue;
            for (int j = 0; j < 4; ++j) {
                a[row][j] -= factor * a[col][j];
                inv[row][j] -= factor * inv[col][j];
            }
        }
    }

    Mat4 r = Mat4::zero();
    for (int row = 0; row < 4; ++row) {
        for (int col = 0; col < 4; ++col) {
            r.at(row, col) = static_cast<float>(inv[row][col]);
        }
    }
    return r;
}

inline Mat4 normalMatrix(const Mat4& model) {
    // 取出模型矩阵左上角 3x3。按行主序书写，便于套用伴随矩阵公式。
    const double a00 = model.m[0];
    const double a01 = model.m[4];
    const double a02 = model.m[8];
    const double a10 = model.m[1];
    const double a11 = model.m[5];
    const double a12 = model.m[9];
    const double a20 = model.m[2];
    const double a21 = model.m[6];
    const double a22 = model.m[10];

    const double det = a00 * (a11 * a22 - a12 * a21)
                     - a01 * (a10 * a22 - a12 * a20)
                     + a02 * (a10 * a21 - a11 * a20);
    if (std::fabs(det) < 1.0e-12) return Mat4::identity();

    // 逆矩阵 = 伴随矩阵 / det。先写逆矩阵 A^{-1} 的各元素。
    const double inv00 = (a11 * a22 - a12 * a21) / det;
    const double inv01 = (a02 * a21 - a01 * a22) / det;
    const double inv02 = (a01 * a12 - a02 * a11) / det;
    const double inv10 = (a12 * a20 - a10 * a22) / det;
    const double inv11 = (a00 * a22 - a02 * a20) / det;
    const double inv12 = (a02 * a10 - a00 * a12) / det;
    const double inv20 = (a10 * a21 - a11 * a20) / det;
    const double inv21 = (a01 * a20 - a00 * a21) / det;
    const double inv22 = (a00 * a11 - a01 * a10) / det;

    // 法线矩阵 = (A^{-1})^T。
    Mat4 r = Mat4::identity();
    r.m[0] = static_cast<float>(inv00);
    r.m[4] = static_cast<float>(inv10);
    r.m[8] = static_cast<float>(inv20);
    r.m[1] = static_cast<float>(inv01);
    r.m[5] = static_cast<float>(inv11);
    r.m[9] = static_cast<float>(inv21);
    r.m[2] = static_cast<float>(inv02);
    r.m[6] = static_cast<float>(inv12);
    r.m[10] = static_cast<float>(inv22);
    return r;
}

} // namespace m3d

// ---------------------------------------------------------------------------
// src/mesh.cpp
// ---------------------------------------------------------------------------
namespace m3d {

inline Bounds computeBounds(const Mesh& mesh) {
    Bounds bounds;
    for (const Triangle& tri : mesh.triangles) {
        for (const Vertex& corner : tri.v) {
            if (!bounds.valid) {
                bounds.valid = true;
                bounds.min = corner.position;
                bounds.max = corner.position;
            } else {
                bounds.min.x = std::fmin(bounds.min.x, corner.position.x);
                bounds.min.y = std::fmin(bounds.min.y, corner.position.y);
                bounds.min.z = std::fmin(bounds.min.z, corner.position.z);
                bounds.max.x = std::fmax(bounds.max.x, corner.position.x);
                bounds.max.y = std::fmax(bounds.max.y, corner.position.y);
                bounds.max.z = std::fmax(bounds.max.z, corner.position.z);
            }
        }
    }
    return bounds;
}

} // namespace m3d

// ---------------------------------------------------------------------------
// src/surface.cpp
// ---------------------------------------------------------------------------
namespace m3d {

inline Mesh surfaceGridToMesh(const SurfaceGrid& grid,
                       bool doubleSided,
                       const std::string& name) {
    Mesh mesh;
    mesh.name = name;
    if (!grid.valid()) return mesh;

    const std::size_t perCell = doubleSided ? 4u : 2u;
    mesh.triangles.reserve(static_cast<std::size_t>(grid.segU) *
                           static_cast<std::size_t>(grid.segV) * perCell);

    for (int iv = 0; iv < grid.segV; ++iv) {
        for (int iu = 0; iu < grid.segU; ++iu) {
            const Vertex& a = grid.at(iu, iv);
            const Vertex& b = grid.at(iu + 1, iv);
            const Vertex& c = grid.at(iu, iv + 1);
            const Vertex& d = grid.at(iu + 1, iv + 1);

            Triangle t1;
            t1.v[0] = a;
            t1.v[1] = b;
            t1.v[2] = c;
            mesh.triangles.push_back(t1);

            Triangle t2;
            t2.v[0] = b;
            t2.v[1] = d;
            t2.v[2] = c;
            mesh.triangles.push_back(t2);

            if (doubleSided) {
                Vertex aBack = a;
                Vertex bBack = b;
                Vertex cBack = c;
                Vertex dBack = d;
                aBack.normal = -a.normal;
                bBack.normal = -b.normal;
                cBack.normal = -c.normal;
                dBack.normal = -d.normal;

                Triangle t3;
                t3.v[0] = aBack;
                t3.v[1] = cBack;
                t3.v[2] = bBack;
                mesh.triangles.push_back(t3);

                Triangle t4;
                t4.v[0] = dBack;
                t4.v[1] = bBack;
                t4.v[2] = cBack;
                mesh.triangles.push_back(t4);
            }
        }
    }
    return mesh;
}

} // namespace m3d

// ---------------------------------------------------------------------------
// src/obj_loader.cpp
// ---------------------------------------------------------------------------
namespace m3d {
namespace {

inline std::string trim(const std::string& text) {
    std::size_t begin = 0;
    while (begin < text.size() &&
           std::isspace(static_cast<unsigned char>(text[begin])) != 0) {
        ++begin;
    }
    std::size_t end = text.size();
    while (end > begin &&
           std::isspace(static_cast<unsigned char>(text[end - 1])) != 0) {
        --end;
    }
    return text.substr(begin, end - begin);
}

inline bool parseInt(const std::string& token, int& value) {
    if (token.empty()) return false;
    errno = 0;
    char* end = nullptr;
    const long parsed = std::strtol(token.c_str(), &end, 10);
    if (end == token.c_str() || *end != '\0') return false;
    if (errno == ERANGE || parsed < INT_MIN || parsed > INT_MAX) return false;
    value = static_cast<int>(parsed);
    return true;
}

// 把一个角点标记（v、v/vt、v//vn 或 v/vt/vn）拆成三个 1 起始的原始索引。
// 0 表示该属性没有写（例如 v//vn 的 vt 或缺省的 vn）。
inline bool parseCornerToken(const std::string& token,
                      int& positionIndex,
                      int& texcoordIndex,
                      int& normalIndex,
                      bool& hasTexcoord,
                      bool& hasNormal) {
    positionIndex = texcoordIndex = normalIndex = 0;
    hasTexcoord = hasNormal = false;

    const std::size_t firstSlash = token.find('/');
    const std::string positionPart =
        (firstSlash == std::string::npos) ? token : token.substr(0, firstSlash);
    if (!parseInt(positionPart, positionIndex)) return false;

    if (firstSlash == std::string::npos) return true;

    const std::size_t secondSlash = token.find('/', firstSlash + 1);
    const std::string texcoordPart =
        (secondSlash == std::string::npos)
            ? token.substr(firstSlash + 1)
            : token.substr(firstSlash + 1, secondSlash - firstSlash - 1);
    if (!texcoordPart.empty()) {
        if (!parseInt(texcoordPart, texcoordIndex)) return false;
        hasTexcoord = true;
    }

    if (secondSlash == std::string::npos) return true;
    if (token.find('/', secondSlash + 1) != std::string::npos) return false;

    const std::string normalPart = token.substr(secondSlash + 1);
    if (!normalPart.empty()) {
        if (!parseInt(normalPart, normalIndex)) return false;
        hasNormal = true;
    }
    return true;
}

// 把 OBJ 的 1 起始/负索引转成 0 起始数组下标；越界返回 -1。
inline int resolveIndex(int rawIndex, std::size_t count) {
    if (rawIndex == 0) return -1;
    int resolved = -1;
    if (rawIndex > 0) {
        resolved = rawIndex - 1;
    } else {
        resolved = static_cast<int>(count) + rawIndex;
    }
    if (resolved < 0 || static_cast<std::size_t>(resolved) >= count) return -1;
    return resolved;
}

struct CornerRef {
    int position = -1;
    int texcoord = -1;
    int normal = -1;
};

// 用 Newell 方法求多边形法线：即使面不完全共面，也比只取前三个点稳定。
inline Vec3 polygonNormal(const std::vector<Vec3>& points,
                   const std::vector<std::size_t>& indices) {
    Vec3 n(0.0f, 0.0f, 0.0f);
    const std::size_t count = indices.size();
    for (std::size_t i = 0; i < count; ++i) {
        const Vec3& p = points[indices[i]];
        const Vec3& q = points[indices[(i + 1) % count]];
        n.x += (p.y - q.y) * (p.z + q.z);
        n.y += (p.z - q.z) * (p.x + q.x);
        n.z += (p.x - q.x) * (p.y + q.y);
    }
    if (lengthSquared(n) > 1.0e-20f) return normalized(n);

    // 退化多边形再退回到前三个点做叉积。
    if (count >= 3) {
        const Vec3 e1 = points[indices[1]] - points[indices[0]];
        const Vec3 e2 = points[indices[2]] - points[indices[0]];
        const Vec3 fallback = cross(e1, e2);
        if (lengthSquared(fallback) > 1.0e-20f) return normalized(fallback);
    }
    return Vec3(0.0f, 0.0f, 1.0f);
}

} // namespace

inline ObjLoadResult parseObj(std::istream& input,
                       const std::string& sourceName,
                       const ObjLoadOptions& options) {
    ObjLoadResult result;

    std::vector<Vec3> positions;
    std::vector<Vec2> texcoords;
    std::vector<Vec3> normals;
    std::unordered_map<std::string, int> materialLookup;
    int currentMaterial = -1;

    std::string line;
    int lineNumber = 0;

    while (std::getline(input, line)) {
        ++lineNumber;

        // 去掉 CR，以及文件开头的 UTF-8 BOM。
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (lineNumber == 1 && line.size() >= 3 &&
            static_cast<unsigned char>(line[0]) == 0xEF &&
            static_cast<unsigned char>(line[1]) == 0xBB &&
            static_cast<unsigned char>(line[2]) == 0xBF) {
            line.erase(0, 3);
        }

        // '#' 之后是注释。
        const std::size_t comment = line.find('#');
        if (comment != std::string::npos) line.erase(comment);
        line = trim(line);
        if (line.empty()) continue;

        std::istringstream stream(line);
        std::string keyword;
        stream >> keyword;

        if (keyword == "v") {
            float x = 0.0f, y = 0.0f, z = 0.0f;
            if (!(stream >> x >> y >> z)) {
                result.error = "line " + std::to_string(lineNumber) +
                               ": 'v' needs three numbers";
                return result;
            }
            positions.emplace_back(x, y, z);
        } else if (keyword == "vt") {
            float u = 0.0f, v = 0.0f;
            if (!(stream >> u)) {
                result.error = "line " + std::to_string(lineNumber) +
                               ": 'vt' needs at least one number";
                return result;
            }
            if (!(stream >> v)) v = 0.0f;
            texcoords.emplace_back(u, v);
        } else if (keyword == "vn") {
            float x = 0.0f, y = 0.0f, z = 0.0f;
            if (!(stream >> x >> y >> z)) {
                result.error = "line " + std::to_string(lineNumber) +
                               ": 'vn' needs three numbers";
                return result;
            }
            normals.emplace_back(x, y, z);
        } else if (keyword == "usemtl") {
            std::string name;
            std::getline(stream, name);
            name = trim(name);
            if (name.empty()) {
                currentMaterial = -1;
            } else {
                auto found = materialLookup.find(name);
                if (found == materialLookup.end()) {
                    const int newIndex = static_cast<int>(result.materialNames.size());
                    result.materialNames.push_back(name);
                    materialLookup.emplace(name, newIndex);
                    currentMaterial = newIndex;
                } else {
                    currentMaterial = found->second;
                }
            }
        } else if (keyword == "o") {
            std::string objectName;
            std::getline(stream, objectName);
            objectName = trim(objectName);
            if (!objectName.empty() && result.mesh.name.empty()) {
                result.mesh.name = objectName;
            }
        } else if (keyword == "f") {
            ++result.faceCount;

            std::vector<std::string> tokens;
            std::string token;
            while (stream >> token) tokens.push_back(token);

            if (tokens.size() < 3) {
                ++result.skippedFaces;
                result.warnings.push_back("line " + std::to_string(lineNumber) +
                                          ": face with fewer than 3 corners was skipped");
                continue;
            }

            std::vector<CornerRef> corners;
            corners.reserve(tokens.size());
            bool cornerOk = true;
            int badPosition = 0, badTexcoord = 0, badNormal = 0;

            for (const std::string& faceToken : tokens) {
                int rawPosition = 0, rawTexcoord = 0, rawNormal = 0;
                bool hasTexcoord = false, hasNormal = false;
                if (!parseCornerToken(faceToken, rawPosition, rawTexcoord, rawNormal,
                                      hasTexcoord, hasNormal)) {
                    cornerOk = false;
                    break;
                }

                CornerRef corner;
                corner.position = resolveIndex(rawPosition, positions.size());
                if (corner.position < 0) {
                    badPosition = rawPosition;
                    cornerOk = false;
                    break;
                }
                if (hasTexcoord) {
                    corner.texcoord = resolveIndex(rawTexcoord, texcoords.size());
                    if (corner.texcoord < 0) {
                        badTexcoord = rawTexcoord;
                        cornerOk = false;
                        break;
                    }
                }
                if (hasNormal) {
                    corner.normal = resolveIndex(rawNormal, normals.size());
                    if (corner.normal < 0) {
                        badNormal = rawNormal;
                        cornerOk = false;
                        break;
                    }
                }
                corners.push_back(corner);
            }

            if (!cornerOk) {
                result.error = "line " + std::to_string(lineNumber) + ": ";
                if (badPosition != 0) {
                    result.error += "position index " + std::to_string(badPosition) +
                                    " is out of range";
                } else if (badTexcoord != 0) {
                    result.error += "texcoord index " + std::to_string(badTexcoord) +
                                    " is out of range";
                } else if (badNormal != 0) {
                    result.error += "normal index " + std::to_string(badNormal) +
                                    " is out of range";
                } else {
                    result.error += "malformed face corner";
                }
                return result;
            }

            // 该面需要逐面补法线时才计算，节省一点开销。
            bool needFaceNormal = false;
            for (const CornerRef& corner : corners) {
                if (corner.normal < 0 ||
                    lengthSquared(normals[static_cast<std::size_t>(corner.normal)]) < 1.0e-20f) {
                    needFaceNormal = true;
                    break;
                }
            }

            Vec3 faceNormal(0.0f, 0.0f, 1.0f);
            if (needFaceNormal) {
                std::vector<std::size_t> positionIndices;
                positionIndices.reserve(corners.size());
                for (const CornerRef& corner : corners) {
                    positionIndices.push_back(static_cast<std::size_t>(corner.position));
                }
                faceNormal = polygonNormal(positions, positionIndices);
            }

            // 先把每个角点的最终属性备好，再扇形三角化。
            std::vector<Vertex> faceVertices;
            faceVertices.reserve(corners.size());
            for (const CornerRef& corner : corners) {
                Vertex vertex;
                vertex.position = positions[static_cast<std::size_t>(corner.position)];
                vertex.uv = (corner.texcoord >= 0)
                                ? texcoords[static_cast<std::size_t>(corner.texcoord)]
                                : Vec2(0.0f, 0.0f);

                Vec3 normal(0.0f, 0.0f, 0.0f);
                if (corner.normal >= 0) {
                    normal = normalized(normals[static_cast<std::size_t>(corner.normal)]);
                }
                if (lengthSquared(normal) < 1.0e-20f && options.computeMissingNormals) {
                    normal = faceNormal;
                }
                vertex.normal = normal;
                faceVertices.push_back(vertex);
            }

            for (std::size_t i = 1; i + 1 < faceVertices.size(); ++i) {
                Triangle triangle;
                triangle.v[0] = faceVertices[0];
                triangle.v[1] = faceVertices[i];
                triangle.v[2] = faceVertices[i + 1];
                triangle.materialIndex = currentMaterial;
                result.mesh.triangles.push_back(triangle);
            }
        }
        // 其它关键字（mtllib、g、s、l、p、vp 等）本模块不需要，直接忽略。
    }

    if (result.mesh.name.empty()) result.mesh.name = sourceName;
    return result;
}

inline ObjLoadResult loadObj(const std::string& path, const ObjLoadOptions& options) {
    std::ifstream file(path, std::ios::binary);
    if (!file) {
        ObjLoadResult failed;
        failed.error = "cannot open OBJ file: " + path;
        return failed;
    }
    return parseObj(file, path, options);
}

#ifdef _WIN32
inline ObjLoadResult loadObj(const std::wstring& path, const ObjLoadOptions& options) {
    // 用 filesystem::path 接收宽字符路径，避免中文目录在 MSVC 下变成乱码。
    const std::filesystem::path widePath(path);
    std::ifstream file(widePath, std::ios::binary);
    if (!file) {
        ObjLoadResult failed;
        failed.error = "cannot open OBJ file";
        return failed;
    }
    return parseObj(file, widePath.filename().u8string(), options);
}
#endif

} // namespace m3d

// ---------------------------------------------------------------------------
// src/bezier_surface.cpp
// ---------------------------------------------------------------------------
namespace m3d {
namespace {

inline void bernstein3(float t, float b[4]) {
    const float oneMinusT = 1.0f - t;
    b[0] = oneMinusT * oneMinusT * oneMinusT;
    b[1] = 3.0f * t * oneMinusT * oneMinusT;
    b[2] = 3.0f * t * t * oneMinusT;
    b[3] = t * t * t;
}

// Bernstein 基函数的导数，供解析偏导使用。
inline void derivativeBernstein3(float t, float d[4]) {
    const float oneMinusT = 1.0f - t;
    d[0] = -3.0f * oneMinusT * oneMinusT;
    d[1] = 3.0f * oneMinusT * oneMinusT - 6.0f * t * oneMinusT;
    d[2] = 6.0f * t * oneMinusT - 3.0f * t * t;
    d[3] = 3.0f * t * t;
}

} // namespace

inline BezierPatch::BezierPatch() {
    // 默认平面方片：x、y 方向各 1，z = 0。
    for (int iu = 0; iu < 4; ++iu) {
        for (int iv = 0; iv < 4; ++iv) {
            control_[static_cast<std::size_t>(iu * 4 + iv)] =
                Vec3(static_cast<float>(iu) / 3.0f, static_cast<float>(iv) / 3.0f, 0.0f);
        }
    }
}

inline BezierPatch::BezierPatch(const std::array<Vec3, 16>& controlPoints)
    : control_(controlPoints) {}

inline void BezierPatch::setControlPoint(int iu, int iv, const Vec3& point) {
    if (iu < 0 || iu > 3 || iv < 0 || iv > 3) return;
    control_[static_cast<std::size_t>(iu * 4 + iv)] = point;
}

inline const Vec3& BezierPatch::controlPoint(int iu, int iv) const {
    return control_[static_cast<std::size_t>(iu * 4 + iv)];
}

inline Vec3 BezierPatch::evaluate(float u, float v) const {
    float bu[4], bv[4];
    bernstein3(u, bu);
    bernstein3(v, bv);

    Vec3 point(0.0f, 0.0f, 0.0f);
    for (int iu = 0; iu < 4; ++iu) {
        for (int iv = 0; iv < 4; ++iv) {
            point += control_[static_cast<std::size_t>(iu * 4 + iv)] * (bu[iu] * bv[iv]);
        }
    }
    return point;
}

inline Vec3 BezierPatch::tangentU(float u, float v) const {
    float du[4], bv[4];
    derivativeBernstein3(u, du);
    bernstein3(v, bv);

    Vec3 tangent(0.0f, 0.0f, 0.0f);
    for (int iu = 0; iu < 4; ++iu) {
        for (int iv = 0; iv < 4; ++iv) {
            tangent += control_[static_cast<std::size_t>(iu * 4 + iv)] * (du[iu] * bv[iv]);
        }
    }
    return tangent;
}

inline Vec3 BezierPatch::tangentV(float u, float v) const {
    float bu[4], dv[4];
    bernstein3(u, bu);
    derivativeBernstein3(v, dv);

    Vec3 tangent(0.0f, 0.0f, 0.0f);
    for (int iu = 0; iu < 4; ++iu) {
        for (int iv = 0; iv < 4; ++iv) {
            tangent += control_[static_cast<std::size_t>(iu * 4 + iv)] * (bu[iu] * dv[iv]);
        }
    }
    return tangent;
}

inline Vec3 BezierPatch::normal(float u, float v) const {
    const Vec3 n = cross(tangentU(u, v), tangentV(u, v));
    if (lengthSquared(n) < 1.0e-20f) return Vec3(0.0f, 0.0f, 1.0f);
    return normalized(n);
}

inline SurfaceGrid BezierPatch::sample(int segU, int segV) const {
    SurfaceGrid grid;
    grid.segU = (std::max)(1, segU);
    grid.segV = (std::max)(1, segV);
    grid.vertices.resize(static_cast<std::size_t>(grid.segU + 1) *
                         static_cast<std::size_t>(grid.segV + 1));

    for (int iv = 0; iv <= grid.segV; ++iv) {
        const float v = static_cast<float>(iv) / static_cast<float>(grid.segV);
        for (int iu = 0; iu <= grid.segU; ++iu) {
            const float u = static_cast<float>(iu) / static_cast<float>(grid.segU);
            Vertex& vertex = grid.at(iu, iv);
            vertex.position = evaluate(u, v);
            vertex.normal = normal(u, v);
            vertex.uv = Vec2(u, v);
        }
    }
    return grid;
}

inline Mesh BezierPatch::tessellate(int segU, int segV,
                             bool doubleSided,
                             const std::string& name) const {
    return surfaceGridToMesh(sample(segU, segV), doubleSided, name);
}

} // namespace m3d

// ---------------------------------------------------------------------------
// src/bspline_surface.cpp
// ---------------------------------------------------------------------------
namespace m3d {
namespace {

// 找到参数 u 所在的节点区间 [U[span], U[span+1])。
// controlCount 为控制点个数，degree 为曲线次数。
inline int findSpan(int controlCount, int degree, float u, const std::vector<float>& knots) {
    const int n = controlCount - 1;
    if (u >= knots[static_cast<std::size_t>(n + 1)]) return n;
    if (u <= knots[static_cast<std::size_t>(degree)]) return degree;

    int low = degree;
    int high = n + 1;
    int mid = (low + high) / 2;
    while (u < knots[static_cast<std::size_t>(mid)] ||
           u >= knots[static_cast<std::size_t>(mid + 1)]) {
        if (u < knots[static_cast<std::size_t>(mid)]) {
            high = mid;
        } else {
            low = mid;
        }
        mid = (low + high) / 2;
    }
    return mid;
}

// Cox-de Boor 递推，求出非零的 degree+1 个基函数 N[span-degree ... span]。
inline void basisFunctions(int span, float u, int degree,
                    const std::vector<float>& knots,
                    std::vector<float>& basis) {
    basis.assign(static_cast<std::size_t>(degree + 1), 0.0f);
    std::vector<float> left(static_cast<std::size_t>(degree + 1), 0.0f);
    std::vector<float> right(static_cast<std::size_t>(degree + 1), 0.0f);

    basis[0] = 1.0f;
    for (int j = 1; j <= degree; ++j) {
        left[static_cast<std::size_t>(j)] =
            u - knots[static_cast<std::size_t>(span + 1 - j)];
        right[static_cast<std::size_t>(j)] =
            knots[static_cast<std::size_t>(span + j)] - u;

        float saved = 0.0f;
        for (int r = 0; r < j; ++r) {
            const float denominator =
                right[static_cast<std::size_t>(r + 1)] +
                left[static_cast<std::size_t>(j - r)];
            const float temp = (std::fabs(denominator) > 1.0e-30f)
                                   ? basis[static_cast<std::size_t>(r)] / denominator
                                   : 0.0f;
            basis[static_cast<std::size_t>(r)] =
                saved + right[static_cast<std::size_t>(r + 1)] * temp;
            saved = left[static_cast<std::size_t>(j - r)] * temp;
        }
        basis[static_cast<std::size_t>(j)] = saved;
    }
}

} // namespace

inline BSplineSurface::BSplineSurface() {
    degreeU_ = 3;
    degreeV_ = 3;
    controlU_ = 4;
    controlV_ = 4;
    control_.resize(static_cast<std::size_t>(controlU_ * controlV_));
    for (int iu = 0; iu < controlU_; ++iu) {
        for (int iv = 0; iv < controlV_; ++iv) {
            control_[static_cast<std::size_t>(iu * controlV_ + iv)] =
                Vec3(static_cast<float>(iu) / 3.0f, static_cast<float>(iv) / 3.0f, 0.0f);
        }
    }
    knotsU_ = makeClampedUniformKnots(controlU_, degreeU_);
    knotsV_ = makeClampedUniformKnots(controlV_, degreeV_);
    valid_ = true;
}

inline BSplineSurface::BSplineSurface(int degreeU, int degreeV,
                               int controlU, int controlV,
                               const std::vector<Vec3>& controlPoints)
    : degreeU_(degreeU), degreeV_(degreeV),
      controlU_(controlU), controlV_(controlV) {
    valid_ = false;

    if (degreeU_ < 1 || degreeV_ < 1) return;
    if (controlU_ < degreeU_ + 1 || controlV_ < degreeV_ + 1) return;
    if (controlPoints.size() !=
        static_cast<std::size_t>(controlU_) * static_cast<std::size_t>(controlV_)) {
        return;
    }

    knotsU_ = makeClampedUniformKnots(controlU_, degreeU_);
    knotsV_ = makeClampedUniformKnots(controlV_, degreeV_);
    if (knotsU_.empty() || knotsV_.empty()) return;

    control_ = controlPoints;
    valid_ = true;
}

inline std::vector<float> BSplineSurface::makeClampedUniformKnots(int controlCount, int degree) {
    if (degree < 1 || controlCount < degree + 1) return {};

    std::vector<float> knots(static_cast<std::size_t>(controlCount + degree + 1), 0.0f);
    for (int i = 0; i <= degree; ++i) knots[static_cast<std::size_t>(i)] = 0.0f;
    for (int i = controlCount; i < controlCount + degree + 1; ++i) {
        knots[static_cast<std::size_t>(i)] = 1.0f;
    }
    for (int i = degree + 1; i <= controlCount - 1; ++i) {
        knots[static_cast<std::size_t>(i)] =
            static_cast<float>(i - degree) / static_cast<float>(controlCount - degree);
    }
    return knots;
}

inline void BSplineSurface::setControlPoint(int iu, int iv, const Vec3& point) {
    if (!valid_) return;
    if (iu < 0 || iu >= controlU_ || iv < 0 || iv >= controlV_) return;
    control_[static_cast<std::size_t>(iu * controlV_ + iv)] = point;
}

inline const Vec3& BSplineSurface::controlPoint(int iu, int iv) const {
    return control_[static_cast<std::size_t>(iu * controlV_ + iv)];
}

inline Vec3 BSplineSurface::evaluateGrid(const std::vector<Vec3>& control,
                                  int controlU, int controlV,
                                  int degreeU, int degreeV,
                                  const std::vector<float>& knotsU,
                                  const std::vector<float>& knotsV,
                                  float u, float v) const {
    u = clampf(u, 0.0f, 1.0f);
    v = clampf(v, 0.0f, 1.0f);

    const int spanU = findSpan(controlU, degreeU, u, knotsU);
    const int spanV = findSpan(controlV, degreeV, v, knotsV);

    std::vector<float> basisU;
    std::vector<float> basisV;
    basisFunctions(spanU, u, degreeU, knotsU, basisU);
    basisFunctions(spanV, v, degreeV, knotsV, basisV);

    const int baseU = spanU - degreeU;
    const int baseV = spanV - degreeV;

    Vec3 point(0.0f, 0.0f, 0.0f);
    for (int i = 0; i <= degreeU; ++i) {
        for (int j = 0; j <= degreeV; ++j) {
            const std::size_t index =
                static_cast<std::size_t>((baseU + i) * controlV + (baseV + j));
            point += control[index] *
                     (basisU[static_cast<std::size_t>(i)] *
                      basisV[static_cast<std::size_t>(j)]);
        }
    }
    return point;
}

inline Vec3 BSplineSurface::evaluate(float u, float v) const {
    if (!valid_) return Vec3(0.0f, 0.0f, 0.0f);
    return evaluateGrid(control_, controlU_, controlV_,
                        degreeU_, degreeV_, knotsU_, knotsV_, u, v);
}

inline Vec3 BSplineSurface::tangentU(float u, float v) const {
    if (!valid_ || degreeU_ < 1) return Vec3(0.0f, 0.0f, 0.0f);

    const int derivativeControlU = controlU_ - 1;
    std::vector<Vec3> derivativeControl(
        static_cast<std::size_t>(derivativeControlU * controlV_));

    for (int i = 0; i < derivativeControlU; ++i) {
        const float denominator =
            knotsU_[static_cast<std::size_t>(i + degreeU_ + 1)] -
            knotsU_[static_cast<std::size_t>(i + 1)];
        const float coefficient =
            (std::fabs(denominator) > 1.0e-30f)
                ? static_cast<float>(degreeU_) / denominator
                : 0.0f;
        for (int j = 0; j < controlV_; ++j) {
            const Vec3 difference =
                control_[static_cast<std::size_t>((i + 1) * controlV_ + j)] -
                control_[static_cast<std::size_t>(i * controlV_ + j)];
            derivativeControl[static_cast<std::size_t>(i * controlV_ + j)] =
                difference * coefficient;
        }
    }

    const std::vector<float> derivativeKnots(knotsU_.begin() + 1, knotsU_.end() - 1);
    return evaluateGrid(derivativeControl, derivativeControlU, controlV_,
                        degreeU_ - 1, degreeV_,
                        derivativeKnots, knotsV_, u, v);
}

inline Vec3 BSplineSurface::tangentV(float u, float v) const {
    if (!valid_ || degreeV_ < 1) return Vec3(0.0f, 0.0f, 0.0f);

    const int derivativeControlV = controlV_ - 1;
    std::vector<Vec3> derivativeControl(
        static_cast<std::size_t>(controlU_ * derivativeControlV));

    for (int j = 0; j < derivativeControlV; ++j) {
        const float denominator =
            knotsV_[static_cast<std::size_t>(j + degreeV_ + 1)] -
            knotsV_[static_cast<std::size_t>(j + 1)];
        const float coefficient =
            (std::fabs(denominator) > 1.0e-30f)
                ? static_cast<float>(degreeV_) / denominator
                : 0.0f;
        for (int i = 0; i < controlU_; ++i) {
            const Vec3 difference =
                control_[static_cast<std::size_t>(i * controlV_ + (j + 1))] -
                control_[static_cast<std::size_t>(i * controlV_ + j)];
            derivativeControl[static_cast<std::size_t>(i * derivativeControlV + j)] =
                difference * coefficient;
        }
    }

    const std::vector<float> derivativeKnots(knotsV_.begin() + 1, knotsV_.end() - 1);
    return evaluateGrid(derivativeControl, controlU_, derivativeControlV,
                        degreeU_, degreeV_ - 1,
                        knotsU_, derivativeKnots, u, v);
}

inline Vec3 BSplineSurface::normal(float u, float v) const {
    const Vec3 n = cross(tangentU(u, v), tangentV(u, v));
    if (lengthSquared(n) < 1.0e-20f) return Vec3(0.0f, 0.0f, 1.0f);
    return normalized(n);
}

inline SurfaceGrid BSplineSurface::sample(int segU, int segV) const {
    SurfaceGrid grid;
    if (!valid_) return grid;

    grid.segU = (std::max)(1, segU);
    grid.segV = (std::max)(1, segV);
    grid.vertices.resize(static_cast<std::size_t>(grid.segU + 1) *
                         static_cast<std::size_t>(grid.segV + 1));

    for (int iv = 0; iv <= grid.segV; ++iv) {
        const float v = static_cast<float>(iv) / static_cast<float>(grid.segV);
        for (int iu = 0; iu <= grid.segU; ++iu) {
            const float u = static_cast<float>(iu) / static_cast<float>(grid.segU);
            Vertex& vertex = grid.at(iu, iv);
            vertex.position = evaluate(u, v);
            vertex.normal = normal(u, v);
            vertex.uv = Vec2(u, v);
        }
    }
    return grid;
}

inline Mesh BSplineSurface::tessellate(int segU, int segV,
                                bool doubleSided,
                                const std::string& name) const {
    return surfaceGridToMesh(sample(segU, segV), doubleSided, name);
}

} // namespace m3d

// ---------------------------------------------------------------------------
// src/clipping.cpp
// ---------------------------------------------------------------------------
namespace m3d {
namespace {

inline std::vector<ClipTriangle> clipTriangleCore(const ClipTriangle& input,
                                           ClipStats& stats,
                                           std::vector<ClipEvent>* events) {
    ++stats.inputTriangles;

    std::vector<ClipVertex> polygon(input.v, input.v + 3);
    std::vector<ClipVertex> buffer;
    buffer.reserve(12);
    bool generatedAny = false;

    // 按 Near、Far、Left、Right、Bottom、Top 的顺序裁剪。
    for (int planeIndex = 0; planeIndex < kClipPlaneCount; ++planeIndex) {
        if (polygon.empty()) break;
        const ClipPlane plane = static_cast<ClipPlane>(planeIndex);
        buffer.clear();

        const std::size_t count = polygon.size();
        for (std::size_t i = 0; i < count; ++i) {
            const ClipVertex& s = polygon[i];
            const ClipVertex& e = polygon[(i + 1) % count];
            const float ds = signedDistance(s, plane);
            const float de = signedDistance(e, plane);
            const bool insideS = ds >= 0.0f;
            const bool insideE = de >= 0.0f;

            if (insideE) {
                if (!insideS) {
                    // s 在外、e 在内：先加入交点，再加入 e。
                    const float denominator = ds - de;
                    const float t = (std::fabs(denominator) > 1.0e-30f)
                                        ? clampf(ds / denominator, 0.0f, 1.0f)
                                        : 0.0f;
                    // t 为 0 或 1 时交点就是某个端点，跳过可避免重复顶点。
                    if (t > 1.0e-7f && t < 1.0f - 1.0e-7f) {
                        const ClipVertex cut = interpolateClipVertex(s, e, t);
                        buffer.push_back(cut);
                        ++stats.generatedVertices;
                        ++stats.generatedByPlane[static_cast<std::size_t>(planeIndex)];
                        generatedAny = true;
                        if (events != nullptr) events->push_back(ClipEvent{plane, cut});
                    }
                }
                buffer.push_back(e);
            } else if (insideS) {
                // s 在内、e 在外：只加入交点。
                const float denominator = ds - de;
                const float t = (std::fabs(denominator) > 1.0e-30f)
                                    ? clampf(ds / denominator, 0.0f, 1.0f)
                                    : 0.0f;
                if (t > 1.0e-7f && t < 1.0f - 1.0e-7f) {
                    const ClipVertex cut = interpolateClipVertex(s, e, t);
                    buffer.push_back(cut);
                    ++stats.generatedVertices;
                    ++stats.generatedByPlane[static_cast<std::size_t>(planeIndex)];
                    generatedAny = true;
                    if (events != nullptr) events->push_back(ClipEvent{plane, cut});
                }
            }
        }
        polygon.swap(buffer);
    }

    std::vector<ClipTriangle> output;
    if (polygon.size() >= 3) {
        if (generatedAny) ++stats.trianglesWithNewVertices;
        output.reserve(polygon.size() - 2);
        // 裁剪后是凸多边形，用扇形三角化。
        for (std::size_t i = 1; i + 1 < polygon.size(); ++i) {
            ClipTriangle triangle;
            triangle.v[0] = polygon[0];
            triangle.v[1] = polygon[i];
            triangle.v[2] = polygon[i + 1];
            triangle.materialIndex = input.materialIndex;
            output.push_back(triangle);
        }
        stats.outputTriangles += static_cast<int>(output.size());
    } else {
        ++stats.fullyClippedTriangles;
    }
    return output;
}

} // namespace

inline const char* clipPlaneName(ClipPlane plane) {
    switch (plane) {
        case ClipPlane::Near: return "near";
        case ClipPlane::Far: return "far";
        case ClipPlane::Left: return "left";
        case ClipPlane::Right: return "right";
        case ClipPlane::Bottom: return "bottom";
        case ClipPlane::Top: return "top";
        default: return "unknown";
    }
}

inline float signedDistance(const ClipVertex& vertex, ClipPlane plane) {
    const Vec4& c = vertex.clipPosition;
    switch (plane) {
        case ClipPlane::Near: return c.z + c.w;
        case ClipPlane::Far: return c.w - c.z;
        case ClipPlane::Left: return c.x + c.w;
        case ClipPlane::Right: return c.w - c.x;
        case ClipPlane::Bottom: return c.y + c.w;
        case ClipPlane::Top: return c.w - c.y;
        default: return 0.0f;
    }
}

inline ClipVertex interpolateClipVertex(const ClipVertex& s, const ClipVertex& e, float t) {
    const float clampedT = clampf(t, 0.0f, 1.0f);
    ClipVertex result;
    result.clipPosition = s.clipPosition + (e.clipPosition - s.clipPosition) * clampedT;
    result.worldPosition = s.worldPosition + (e.worldPosition - s.worldPosition) * clampedT;
    result.worldNormal = normalized(s.worldNormal + (e.worldNormal - s.worldNormal) * clampedT);
    result.uv = s.uv + (e.uv - s.uv) * clampedT;
    return result;
}

inline std::vector<ClipTriangle> clipTriangle(const ClipTriangle& triangle,
                                       ClipStats* stats,
                                       std::vector<ClipEvent>* events) {
    ClipStats localStats;
    std::vector<ClipTriangle> output = clipTriangleCore(triangle, localStats, events);
    if (stats != nullptr) *stats = localStats;
    return output;
}

inline std::vector<ClipTriangle> clipTriangles(const std::vector<ClipTriangle>& triangles,
                                        ClipStats* stats,
                                        std::vector<ClipEvent>* events) {
    if (stats != nullptr) *stats = ClipStats{};

    std::vector<ClipTriangle> output;
    output.reserve(triangles.size());
    ClipStats localStats;
    for (const ClipTriangle& triangle : triangles) {
        std::vector<ClipTriangle> clipped = clipTriangleCore(triangle, localStats, events);
        for (const ClipTriangle& piece : clipped) output.push_back(piece);
    }
    if (stats != nullptr) *stats = localStats;
    return output;
}

} // namespace m3d

// ---------------------------------------------------------------------------
// src/pipeline.cpp
// ---------------------------------------------------------------------------
namespace m3d {

inline std::vector<ClipTriangle> transformMesh(const Mesh& mesh,
                                        const Mat4& model,
                                        const Mat4& view,
                                        const Mat4& projection) {
    std::vector<ClipTriangle> transformed;
    transformed.reserve(mesh.triangles.size());

    const Mat4 normalMat = normalMatrix(model);
    const Mat4 viewProjection = projection * view;

    for (const Triangle& source : mesh.triangles) {
        Vec3 worldPositions[3];
        for (int k = 0; k < 3; ++k) {
            worldPositions[k] = model.transformPoint(source.v[k].position);
        }

        // 角点法线缺失时，用世界空间三角形本身的法线兜底。
        Vec3 faceNormal = normalized(cross(worldPositions[1] - worldPositions[0],
                                           worldPositions[2] - worldPositions[0]));
        if (lengthSquared(faceNormal) < 1.0e-20f) {
            faceNormal = Vec3(0.0f, 0.0f, 1.0f);
        }

        ClipTriangle triangle;
        triangle.materialIndex = source.materialIndex;
        for (int k = 0; k < 3; ++k) {
            ClipVertex& corner = triangle.v[k];
            corner.worldPosition = worldPositions[k];
            corner.uv = source.v[k].uv;

            Vec3 worldNormal(0.0f, 0.0f, 0.0f);
            if (lengthSquared(source.v[k].normal) > 1.0e-20f) {
                worldNormal = normalMat.transformDirection(source.v[k].normal);
            }
            if (lengthSquared(worldNormal) > 1.0e-20f) {
                worldNormal = normalized(worldNormal);
            } else {
                worldNormal = faceNormal;
            }
            corner.worldNormal = worldNormal;

            corner.clipPosition = viewProjection *
                                  Vec4(worldPositions[k].x, worldPositions[k].y,
                                       worldPositions[k].z, 1.0f);
        }
        transformed.push_back(triangle);
    }
    return transformed;
}

inline GeometryStageResult runGeometryStage(const Mesh& mesh,
                                     const Mat4& model,
                                     const Mat4& view,
                                     const Mat4& projection,
                                     std::vector<ClipEvent>* clipEvents) {
    GeometryStageResult result;
    const std::vector<ClipTriangle> transformed =
        transformMesh(mesh, model, view, projection);
    result.triangles = clipTriangles(transformed, &result.stats, clipEvents);
    return result;
}

} // namespace m3d

#endif // M3D_MODULE_A_HPP
