// ============================================================================
// 《迷你三维展厅》PBL  —— 模块 A：几何与模型管线（声明）
// 负责人：童昊喆
//
// 用法：在需要几何接口的 .cpp/.hpp 中包含本文件：
//     #include "A_.hpp"
// 实现位于 A_.cpp。这样矩阵、OBJ 解析、Bezier/B 样条、视景体裁剪等
// 较长的实现不会在每个包含者处重复展开，头文件也短得多。
//
// 头文件保留：Vec2/Vec3/Vec4、Mat4 的接口，Mesh/Triangle、SurfaceGrid、
// OBJ 解析结果、BezierPatch/BSplineSurface、裁剪与管线接口，以及少量
// 头内联的向量运算。不要单独把 A_.hpp 当源文件编译。
// ============================================================================
#pragma once
#ifndef M3D_MODULE_A_HPP
#define M3D_MODULE_A_HPP

#include <array>
#include <cmath>
#include <cstddef>
#include <istream>
#include <string>
#include <vector>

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

#endif // M3D_MODULE_A_HPP
