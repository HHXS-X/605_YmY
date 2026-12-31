// ============================================================================
// 《迷你三维展厅》PBL —— main：把 A/B/C/D 四个模块接到同一个场景里
//
// 本文件不负责实现任何课程算法，只做：
//   * 窗口与消息循环（Windows GDI，符合任务书“OpenGL/GLUT 或 Windows GDI”）；
//   * 场景搭建、OBJ/MTL 读取、材质与灯光参数；
//   * 把 A 的输出交给 B，把 B 的片元交给 C，把 D 的相机/光追接入同一个 Scene。
//
// 模块负责人：
//   A 几何与模型管线   童昊喆   src/A_.hpp
//   B 光栅化与纹理     缪信宇   src/B_.hpp / B_.cpp
//   C 光照与阴影       杨铭远   src/C_.h / C_.cpp
//   D 漫游与 CPU 光追  叶江涛   src/D_.h / D_.cpp
// ============================================================================

#define NOMINMAX
#define WIN32_LEAN_AND_MEAN

#include <windows.h>
#include <windowsx.h>

#include "A_.hpp"
#include "B_.hpp"
#include "C_.h"
#include "D_.h"
#include "scene.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {

constexpr int kFrameWidth = 960;
constexpr int kFrameHeight = 720;
constexpr float kAspect = 4.0f / 3.0f;
constexpr float kShadowBias = 0.05f;
constexpr int kShadowMapSize = 1024;
constexpr double kTourPeriodSeconds = 42.0;

// ============================================================================
// 小工具
// ============================================================================
std::string trimCopy(const std::string& input) {
    std::size_t begin = 0;
    while (begin < input.size() &&
           std::isspace(static_cast<unsigned char>(input[begin])) != 0) {
        ++begin;
    }
    std::size_t end = input.size();
    while (end > begin &&
           std::isspace(static_cast<unsigned char>(input[end - 1])) != 0) {
        --end;
    }
    return input.substr(begin, end - begin);
}

std::string lowerCopy(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

void logInfo(const std::string& text) {
    std::cout << text << std::endl;
}

bool readTextFile(const fs::path& path, std::string& out) {
    std::ifstream file(path, std::ios::binary);
    if (!file) return false;
    std::ostringstream buffer;
    buffer << file.rdbuf();
    out = buffer.str();
    return true;
}

fs::path findProjectRoot() {
    wchar_t modulePath[32768]{};
    const DWORD length = GetModuleFileNameW(nullptr, modulePath, 32768);
    fs::path exeDir;
    if (length > 0) exeDir = fs::path(modulePath).parent_path();

    const auto searchUp = [](fs::path start) -> fs::path {
        for (int i = 0; i < 8 && !start.empty(); ++i) {
            std::error_code ec;
            if (fs::exists(start / "assets", ec)) return start;
            const fs::path parent = start.parent_path();
            if (parent == start) break;
            start = parent;
        }
        return fs::path();
    };

    if (fs::path found = searchUp(exeDir); !found.empty()) return found;

    std::error_code ec;
    const fs::path cwd = fs::current_path(ec);
    if (!ec) {
        if (fs::path found = searchUp(cwd); !found.empty()) return found;
    }
    return exeDir;
}

std::string formatVec(const m3d::Vec3& v, int precision = 2) {
    std::ostringstream out;
    out << std::fixed << std::setprecision(precision)
        << "(" << v.x << "," << v.y << "," << v.z << ")";
    return out.str();
}

std::string materialNameOf(const scene::Object& object, int index) {
    if (index >= 0 && index < static_cast<int>(object.materialNames.size())) {
        return object.materialNames[static_cast<std::size_t>(index)];
    }
    return object.materials.empty() ? std::string("default") : std::string("default");
}

// ============================================================================
// 纹理与 MTL
// ============================================================================
std::shared_ptr<b::Texture2D> loadTextureRaw(const fs::path& path) {
    auto texture = std::make_shared<b::Texture2D>();
    if (texture->loadWide(path.wstring(), true)) return texture;
    return nullptr;
}

std::shared_ptr<b::Texture2D> loadTextureWithFallback(const fs::path& path,
                                                      const char* label,
                                                      int fallbackKind) {
    if (auto texture = loadTextureRaw(path)) {
        logInfo(std::string("[B] texture loaded: ") + path.filename().string() +
                " (" + std::to_string(texture->width()) + "x" +
                std::to_string(texture->height()) + ")");
        return texture;
    }

    logInfo(std::string("[B] WARNING: missing texture ") + path.filename().string() +
            " -> using procedural fallback for " + label);
    auto texture = std::make_shared<b::Texture2D>();
    if (fallbackKind == 0) {
        *texture = b::Texture2D::makeChecker(
            256,
            scene::srgbToLinear(m3d::Vec3(0.50f, 0.52f, 0.54f)),
            scene::srgbToLinear(m3d::Vec3(0.26f, 0.28f, 0.30f)), 8);
    } else if (fallbackKind == 1) {
        *texture = b::Texture2D::makeChecker(
            256,
            scene::srgbToLinear(m3d::Vec3(0.06f, 0.20f, 0.25f)),
            scene::srgbToLinear(m3d::Vec3(0.88f, 0.84f, 0.70f)), 4);
    } else {
        *texture = b::Texture2D::makeChecker(
            256,
            scene::srgbToLinear(m3d::Vec3(0.85f, 0.45f, 0.12f)),
            scene::srgbToLinear(m3d::Vec3(0.06f, 0.18f, 0.20f)), 8);
    }
    return texture;
}

scene::Material defaultMaterial() {
    scene::Material m;
    m.diffuse = scene::srgbToLinear(m3d::Vec3(0.68f, 0.68f, 0.68f));
    m.specular = m3d::Vec3(0.18f, 0.18f, 0.18f);
    m.shininess = 32.0f;
    m.reflectivity = 0.02f;
    return m;
}

float reflectivityForMaterialName(const std::string& name) {
    const std::string n = lowerCopy(name);
    if (n.find("metal") != std::string::npos) return 0.08f;
    if (n.find("fur") != std::string::npos) return 0.012f;
    if (n.find("plant") != std::string::npos) return 0.03f;
    if (n.find("wood") != std::string::npos) return 0.05f;
    return 0.025f;
}

std::map<std::string, scene::Material> parseMtl(const fs::path& path) {
    std::map<std::string, scene::Material> table;
    std::string text;
    if (!readTextFile(path, text)) {
        logInfo("[A] WARNING: cannot open MTL: " + path.filename().string());
        return table;
    }

    std::istringstream input(text);
    std::string line;
    std::string currentName;
    scene::Material current;
    bool haveCurrent = false;

    const auto flush = [&]() {
        if (!haveCurrent || currentName.empty()) return;
        current.reflectivity = reflectivityForMaterialName(currentName);
        table[currentName] = current;
    };

    while (std::getline(input, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        line = trimCopy(line);
        if (line.empty() || line[0] == '#') continue;

        std::istringstream fields(line);
        std::string keyword;
        fields >> keyword;

        if (keyword == "newmtl") {
            flush();
            std::string name;
            std::getline(fields, name);
            currentName = trimCopy(name);
            current = defaultMaterial();
            haveCurrent = true;
        } else if (keyword == "Kd") {
            float r = 0.0f, g = 0.0f, b = 0.0f;
            if (fields >> r >> g >> b) {
                current.diffuse = scene::srgbToLinear(m3d::Vec3(
                    std::clamp(r, 0.0f, 1.0f),
                    std::clamp(g, 0.0f, 1.0f),
                    std::clamp(b, 0.0f, 1.0f)));
            }
        } else if (keyword == "Ks") {
            float r = 0.0f, g = 0.0f, b = 0.0f;
            if (fields >> r >> g >> b) {
                current.specular = m3d::Vec3(std::clamp(r, 0.0f, 1.0f),
                                             std::clamp(g, 0.0f, 1.0f),
                                             std::clamp(b, 0.0f, 1.0f));
            }
        } else if (keyword == "Ns") {
            float value = 32.0f;
            if (fields >> value) current.shininess = std::clamp(value, 1.0f, 512.0f);
        } else if (keyword == "map_Kd") {
            std::string filename;
            std::getline(fields, filename);
            filename = trimCopy(filename);
            if (!filename.empty()) {
                const fs::path texturePath = path.parent_path() / fs::path(filename);
                if (auto texture = loadTextureRaw(texturePath)) {
                    current.texture = texture;
                    logInfo("[B] MTL map_Kd loaded: " + filename);
                }
            }
        }
    }
    flush();
    return table;
}

std::string findMtllibName(const fs::path& objPath) {
    std::ifstream file(objPath);
    std::string line;
    while (std::getline(file, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        std::istringstream fields(line);
        std::string keyword;
        fields >> keyword;
        if (keyword == "mtllib") {
            std::string name;
            fields >> name;
            return trimCopy(name);
        }
        if (keyword == "v" || keyword == "f") break; // mtllib 一般出现在文件头
    }
    return objPath.stem().string() + ".mtl";
}

// ============================================================================
// 基本几何：地板、墙面、盒子、灯泡球体（A 的 Mesh/Triangle 格式）
// ============================================================================
void appendQuad(m3d::Mesh& mesh,
                const m3d::Vec3& center,
                const m3d::Vec3& right,
                const m3d::Vec3& up,
                float width,
                float height) {
    const m3d::Vec3 r = m3d::normalized(right);
    const m3d::Vec3 u = m3d::normalized(up);
    const m3d::Vec3 n = m3d::normalized(m3d::cross(r, u));
    const m3d::Vec3 hx = r * (width * 0.5f);
    const m3d::Vec3 hy = u * (height * 0.5f);

    const m3d::Vec3 p0 = center - hx - hy;
    const m3d::Vec3 p1 = center + hx - hy;
    const m3d::Vec3 p2 = center + hx + hy;
    const m3d::Vec3 p3 = center - hx + hy;

    const auto vertex = [&](const m3d::Vec3& position, float uu, float vv) {
        m3d::Vertex v;
        v.position = position;
        v.normal = n;
        v.uv = m3d::Vec2(uu, vv);
        return v;
    };

    const m3d::Vertex v0 = vertex(p0, 0.0f, 0.0f);
    const m3d::Vertex v1 = vertex(p1, 1.0f, 0.0f);
    const m3d::Vertex v2 = vertex(p2, 1.0f, 1.0f);
    const m3d::Vertex v3 = vertex(p3, 0.0f, 1.0f);

    m3d::Triangle t1;
    t1.v[0] = v0;
    t1.v[1] = v1;
    t1.v[2] = v2;
    t1.materialIndex = 0;
    mesh.triangles.push_back(t1);

    m3d::Triangle t2;
    t2.v[0] = v0;
    t2.v[1] = v2;
    t2.v[2] = v3;
    t2.materialIndex = 0;
    mesh.triangles.push_back(t2);
}

m3d::Mesh makeQuadMesh(const std::string& name,
                       const m3d::Vec3& center,
                       const m3d::Vec3& right,
                       const m3d::Vec3& up,
                       float width,
                       float height) {
    m3d::Mesh mesh;
    mesh.name = name;
    appendQuad(mesh, center, right, up, width, height);
    return mesh;
}

m3d::Mesh makeBoxMesh(float halfX, float halfY, float halfZ, const std::string& name) {
    m3d::Mesh mesh;
    mesh.name = name;
    // 六个面都使用 outward 法线；right × up 就是面的外法线。
    appendQuad(mesh, m3d::Vec3(0.0f, 0.0f, halfZ),
               m3d::Vec3(1.0f, 0.0f, 0.0f), m3d::Vec3(0.0f, 1.0f, 0.0f),
               2.0f * halfX, 2.0f * halfY);
    appendQuad(mesh, m3d::Vec3(0.0f, 0.0f, -halfZ),
               m3d::Vec3(-1.0f, 0.0f, 0.0f), m3d::Vec3(0.0f, 1.0f, 0.0f),
               2.0f * halfX, 2.0f * halfY);
    appendQuad(mesh, m3d::Vec3(halfX, 0.0f, 0.0f),
               m3d::Vec3(0.0f, 0.0f, -1.0f), m3d::Vec3(0.0f, 1.0f, 0.0f),
               2.0f * halfZ, 2.0f * halfY);
    appendQuad(mesh, m3d::Vec3(-halfX, 0.0f, 0.0f),
               m3d::Vec3(0.0f, 0.0f, 1.0f), m3d::Vec3(0.0f, 1.0f, 0.0f),
               2.0f * halfZ, 2.0f * halfY);
    appendQuad(mesh, m3d::Vec3(0.0f, halfY, 0.0f),
               m3d::Vec3(1.0f, 0.0f, 0.0f), m3d::Vec3(0.0f, 0.0f, -1.0f),
               2.0f * halfX, 2.0f * halfZ);
    appendQuad(mesh, m3d::Vec3(0.0f, -halfY, 0.0f),
               m3d::Vec3(1.0f, 0.0f, 0.0f), m3d::Vec3(0.0f, 0.0f, 1.0f),
               2.0f * halfX, 2.0f * halfZ);
    return mesh;
}

m3d::Mesh makeSphereMesh(float radius, int segments, int rings, const std::string& name) {
    m3d::Mesh mesh;
    mesh.name = name;
    segments = std::max(3, segments);
    rings = std::max(2, rings);

    const auto index = [segments](int ring, int segment) {
        return ring * (segments + 1) + segment;
    };
    std::vector<m3d::Vertex> vertices;
    vertices.reserve(static_cast<std::size_t>(rings + 1) * (segments + 1));

    for (int i = 0; i <= rings; ++i) {
        const float theta = m3d::kPi * static_cast<float>(i) / static_cast<float>(rings);
        const float sinTheta = std::sin(theta);
        const float cosTheta = std::cos(theta);
        for (int j = 0; j <= segments; ++j) {
            const float phi = 2.0f * m3d::kPi * static_cast<float>(j) /
                              static_cast<float>(segments);
            m3d::Vec3 p(sinTheta * std::cos(phi), cosTheta, sinTheta * std::sin(phi));
            m3d::Vertex v;
            v.position = p * radius;
            v.normal = m3d::normalized(p);
            v.uv = m3d::Vec2(static_cast<float>(j) / static_cast<float>(segments),
                             1.0f - static_cast<float>(i) / static_cast<float>(rings));
            vertices.push_back(v);
        }
    }

    for (int i = 0; i < rings; ++i) {
        for (int j = 0; j < segments; ++j) {
            const m3d::Vertex& a = vertices[static_cast<std::size_t>(index(i, j))];
            const m3d::Vertex& b = vertices[static_cast<std::size_t>(index(i, j + 1))];
            const m3d::Vertex& c = vertices[static_cast<std::size_t>(index(i + 1, j))];
            const m3d::Vertex& d = vertices[static_cast<std::size_t>(index(i + 1, j + 1))];
            m3d::Triangle t1;
            t1.v[0] = a;
            t1.v[1] = b;
            t1.v[2] = c;
            t1.materialIndex = 0;
            mesh.triangles.push_back(t1);
            m3d::Triangle t2;
            t2.v[0] = b;
            t2.v[1] = d;
            t2.v[2] = c;
            t2.materialIndex = 0;
            mesh.triangles.push_back(t2);
        }
    }
    return mesh;
}

m3d::Mat4 placementMatrix(const m3d::Mesh& mesh, float targetHeight,
                          const m3d::Vec3& position, float yawDegrees) {
    const m3d::Bounds bounds = m3d::computeBounds(mesh);
    if (!bounds.valid) return m3d::Mat4::translation(position);
    const float sourceHeight = bounds.max.y - bounds.min.y;
    const float scale = sourceHeight > 1.0e-6f ? (targetHeight / sourceHeight) : 1.0f;
    const m3d::Vec3 center = bounds.center();
    return m3d::Mat4::translation(position) *
           m3d::Mat4::rotationY(m3d::radians(yawDegrees)) *
           m3d::Mat4::scaling(scale) *
           m3d::Mat4::translation(m3d::Vec3(-center.x, -bounds.min.y, -center.z));
}

// ============================================================================
// 场景状态
// ============================================================================
struct AppState {
    fs::path root;
    fs::path screenshotDir;
    scene::Scene scene;
    nav::CameraPath path;

    lighting::ShadowMap shadowMap;
    bool shadowDirty = true;
    lighting::ShadeMode shadeMode = lighting::ShadeMode::Phong;
    bool shadowsEnabled = true;
    bool showOverlay = true;
    bool showHelp = false;
    bool tourPaused = false;
    double phase = 0.0;
    int moveMode = 0; // 0 none, 1 light, 2 blocker

    m3d::BezierPatch canopyPatch;
    int canopySegments = 12; // U、V 共用，方便按键调整

    m3d::Vec3 blockerPosition{0.70f, 1.95f, 0.55f};
    float blockerYaw = 35.0f;

    bool indirectEnabled = false;
    bool rtMode = false;
    bool rtReady = false;
    int viewMode = 0; // 0 colour, 1 light depth map

    b::FrameBuffer rtImage;
    raytrace::Stats rtStats;
    nav::CameraState rtCamera;
    double rtTourT = 0.0;
    std::string lastRtReport;

    b::FrameBuffer frame;
    int screenshotCounter = 1;

    HWND hwnd = nullptr;
    bool running = true;
    bool dirty = true;
    fs::path smokePath;
    bool smokeDone = false;
};

AppState* g_app = nullptr;

// ============================================================================
// 场景搭建
// ============================================================================
scene::Material colorMaterial(float sr, float sg, float sb,
                              float specular, float shininess,
                              float reflectivity) {
    scene::Material m;
    m.diffuse = scene::srgbToLinear(m3d::Vec3(sr, sg, sb));
    m.specular = m3d::Vec3(specular, specular, specular);
    m.shininess = shininess;
    m.reflectivity = reflectivity;
    return m;
}

bool loadObjExhibit(const fs::path& objPath,
                    float targetHeight,
                    const m3d::Vec3& position,
                    float yawDegrees,
                    scene::Object& object,
                    std::string& error) {
    const m3d::ObjLoadResult loaded = m3d::loadObj(objPath.wstring());
    if (!loaded.success()) {
        error = loaded.error;
        return false;
    }
    if (loaded.mesh.triangles.empty()) {
        error = "OBJ contains no triangles";
        return false;
    }

    object.mesh = loaded.mesh;
    object.name = objPath.stem().string();
    object.model = placementMatrix(object.mesh, targetHeight, position, yawDegrees);
    object.castShadow = true;
    object.visible = true;

    const fs::path mtlPath = objPath.parent_path() / findMtllibName(objPath);
    const std::map<std::string, scene::Material> mtl = parseMtl(mtlPath);

    object.materials.clear();
    object.materialNames.clear();
    if (loaded.materialNames.empty()) {
        object.materials.push_back(defaultMaterial());
        object.materialNames.push_back("default");
    } else {
        for (const std::string& name : loaded.materialNames) {
            const auto it = mtl.find(name);
            if (it != mtl.end()) {
                object.materials.push_back(it->second);
            } else {
                object.materials.push_back(defaultMaterial());
            }
            object.materialNames.push_back(name);
        }
    }
    (void)error;
    return true;
}

scene::Object makeFallbackExhibit(const std::string& name,
                                  float halfExtent,
                                  const m3d::Vec3& position) {
    scene::Object object;
    object.name = name + "_fallback";
    object.mesh = makeBoxMesh(halfExtent, halfExtent * 0.9f, halfExtent, object.name);
    object.model = m3d::Mat4::translation(position + m3d::Vec3(0.0f, halfExtent * 0.9f, 0.0f));
    object.materials.push_back(colorMaterial(0.70f, 0.62f, 0.50f, 0.15f, 32.0f, 0.02f));
    object.materialNames.push_back("fallback");
    object.castShadow = true;
    return object;
}

void rebuildCanopy(AppState& state) {
    if (state.scene.canopyIndex < 0 ||
        state.scene.canopyIndex >= static_cast<int>(state.scene.objects.size())) {
        return;
    }
    scene::Object& canopy = state.scene.objects[static_cast<std::size_t>(state.scene.canopyIndex)];
    canopy.mesh = state.canopyPatch.tessellate(state.canopySegments, state.canopySegments,
                                               true, "BezierCanopy");
    state.shadowDirty = true;
}

void updateBlockerModel(AppState& state) {
    if (state.scene.blockerIndex < 0 ||
        state.scene.blockerIndex >= static_cast<int>(state.scene.objects.size())) {
        return;
    }
    scene::Object& blocker = state.scene.objects[static_cast<std::size_t>(state.scene.blockerIndex)];
    blocker.model = m3d::Mat4::translation(state.blockerPosition) *
                    m3d::Mat4::rotationY(m3d::radians(state.blockerYaw));
}

void updateLightMarkerModel(AppState& state) {
    if (state.scene.lightMarkerIndex < 0 ||
        state.scene.lightMarkerIndex >= static_cast<int>(state.scene.objects.size())) {
        return;
    }
    scene::Object& marker =
        state.scene.objects[static_cast<std::size_t>(state.scene.lightMarkerIndex)];
    marker.model = m3d::Mat4::translation(state.scene.light.position);
}

bool initScene(AppState& state) {
    state.root = findProjectRoot();
    state.screenshotDir = state.root / "screenshots";
    const fs::path assets = state.root / "assets";
    state.phase = 0.0;
    state.tourPaused = false;
    state.dirty = true;

    logInfo("[main] project root resolved; using A/B/C/D + GDI frame-buffer window");

    const auto floorTexture = loadTextureWithFallback(
        assets / "textures" / "floor_terrazzo.png", "floor", 0);
    const auto posterTexture = loadTextureWithFallback(
        assets / "textures" / "poster_gallery.png", "poster", 1);
    const auto canopyTexture = loadTextureWithFallback(
        assets / "textures" / "canopy_lantern.png", "canopy", 2);

    auto addObject = [&](scene::Object&& object) -> int {
        const int index = static_cast<int>(state.scene.objects.size());
        state.scene.objects.push_back(std::move(object));
        return index;
    };

    // --- 地板：带纹理的接影面 -------------------------------------------------
    {
        scene::Object floor;
        floor.name = "Floor";
        floor.mesh = makeQuadMesh("Floor", m3d::Vec3(0.0f, 0.0f, 0.0f),
                                  m3d::Vec3(1.0f, 0.0f, 0.0f),
                                  m3d::Vec3(0.0f, 0.0f, -1.0f),
                                  11.2f, 11.2f);
        floor.model = m3d::Mat4::identity();
        scene::Material m;
        m.diffuse = m3d::Vec3(1.0f, 1.0f, 1.0f);
        m.specular = m3d::Vec3(0.12f, 0.12f, 0.12f);
        m.shininess = 96.0f;
        m.reflectivity = 0.18f;
        m.texture = floorTexture;
        m.uvScaleU = 4.0f;
        m.uvScaleV = 4.0f;
        floor.materials.push_back(m);
        floor.materialNames.push_back("terrazzo");
        floor.castShadow = true;
        state.scene.floorIndex = addObject(std::move(floor));
    }

    // --- 展厅四壁与顶 --------------------------------------------------------
    const float wallHalf = 5.2f;
    const float wallHeight = 4.4f;
    const auto addWall = [&](const std::string& name,
                             const m3d::Vec3& center,
                             const m3d::Vec3& right,
                             float width,
                             float sr, float sg, float sb) {
        scene::Object wall;
        wall.name = name;
        wall.mesh = makeQuadMesh(name, center, right,
                                 m3d::Vec3(0.0f, 1.0f, 0.0f),
                                 width, wallHeight);
        wall.model = m3d::Mat4::identity();
        wall.materials.push_back(colorMaterial(sr, sg, sb, 0.05f, 24.0f, 0.02f));
        wall.materialNames.push_back(name);
        wall.castShadow = true;
        addObject(std::move(wall));
    };

    addWall("Wall_Back", m3d::Vec3(0.0f, wallHeight * 0.5f, -wallHalf),
            m3d::Vec3(1.0f, 0.0f, 0.0f), wallHalf * 2.0f,
            0.24f, 0.28f, 0.32f);
    addWall("Wall_Front", m3d::Vec3(0.0f, wallHeight * 0.5f, wallHalf),
            m3d::Vec3(-1.0f, 0.0f, 0.0f), wallHalf * 2.0f,
            0.22f, 0.26f, 0.30f);
    addWall("Wall_Left", m3d::Vec3(-wallHalf, wallHeight * 0.5f, 0.0f),
            m3d::Vec3(0.0f, 0.0f, -1.0f), wallHalf * 2.0f,
            0.30f, 0.33f, 0.36f);
    addWall("Wall_Right", m3d::Vec3(wallHalf, wallHeight * 0.5f, 0.0f),
            m3d::Vec3(0.0f, 0.0f, 1.0f), wallHalf * 2.0f,
            0.27f, 0.30f, 0.33f);

    {
        scene::Object ceiling;
        ceiling.name = "Ceiling";
        ceiling.mesh = makeQuadMesh("Ceiling", m3d::Vec3(0.0f, wallHeight, 0.0f),
                                    m3d::Vec3(1.0f, 0.0f, 0.0f),
                                    m3d::Vec3(0.0f, 0.0f, 1.0f),
                                    wallHalf * 2.0f, wallHalf * 2.0f);
        ceiling.model = m3d::Mat4::identity();
        ceiling.materials.push_back(colorMaterial(0.16f, 0.18f, 0.20f, 0.03f, 16.0f, 0.01f));
        ceiling.materialNames.push_back("ceiling");
        ceiling.castShadow = true;
        addObject(std::move(ceiling));
    }

    // --- 墙上海报：一张纹理在两面墙上各用一次（正反都能看到展厅名） ----------------
    {
        scene::Object poster;
        poster.name = "Poster_Back";
        poster.mesh = makeQuadMesh("Poster_Back",
                                   m3d::Vec3(0.0f, 2.72f, -wallHalf + 0.012f),
                                   m3d::Vec3(1.0f, 0.0f, 0.0f),
                                   m3d::Vec3(0.0f, 1.0f, 0.0f),
                                   5.6f, 1.80f);
        poster.model = m3d::Mat4::identity();
        scene::Material m;
        m.diffuse = m3d::Vec3(1.0f, 1.0f, 1.0f);
        m.specular = m3d::Vec3(0.05f, 0.05f, 0.05f);
        m.shininess = 24.0f;
        m.reflectivity = 0.02f;
        m.texture = posterTexture;
        poster.materials.push_back(m);
        poster.materialNames.push_back("poster");
        poster.castShadow = true;
        state.scene.posterIndex = addObject(std::move(poster));

        scene::Object frontPoster;
        frontPoster.name = "Poster_Front";
        frontPoster.mesh = makeQuadMesh("Poster_Front",
                                        m3d::Vec3(0.0f, 2.72f, wallHalf - 0.012f),
                                        m3d::Vec3(-1.0f, 0.0f, 0.0f),
                                        m3d::Vec3(0.0f, 1.0f, 0.0f),
                                        5.6f, 1.80f);
        frontPoster.model = m3d::Mat4::identity();
        frontPoster.materials.push_back(m);
        frontPoster.materialNames.push_back("poster");
        frontPoster.castShadow = true;
        addObject(std::move(frontPoster));
    }

    // --- 左墙镜面（CPU 光追里能被反射） --------------------------------------
    {
        scene::Object mirror;
        mirror.name = "Mirror_Left";
        mirror.mesh = makeQuadMesh("Mirror_Left",
                                   m3d::Vec3(-wallHalf + 0.012f, 2.15f, 0.0f),
                                   m3d::Vec3(0.0f, 0.0f, -1.0f),
                                   m3d::Vec3(0.0f, 1.0f, 0.0f),
                                   4.2f, 2.2f);
        mirror.model = m3d::Mat4::identity();
        scene::Material m = colorMaterial(0.56f, 0.64f, 0.68f, 0.85f, 160.0f, 0.60f);
        mirror.materials.push_back(m);
        mirror.materialNames.push_back("mirror");
        mirror.castShadow = true;
        addObject(std::move(mirror));
    }

    // --- 自由曲面：Bezier 展棚（穹顶状的波浪薄面，双面渲染） ----------------------
    {
        const float xs[4] = {-3.35f, -1.1167f, 1.1167f, 3.35f};
        const float zs[4] = {-3.35f, -1.1167f, 1.1167f, 3.35f};
        const float heights[4][4] = {
            {0.00f, 0.20f, 0.24f, 0.05f},
            {0.14f, 0.48f, 0.56f, 0.22f},
            {0.20f, 0.56f, 0.62f, 0.26f},
            {0.04f, 0.22f, 0.28f, 0.08f}
        };
        for (int iu = 0; iu < 4; ++iu) {
            for (int iv = 0; iv < 4; ++iv) {
                state.canopyPatch.setControlPoint(
                    iu, iv, m3d::Vec3(xs[iu], 2.82f + heights[iu][iv], zs[iv]));
            }
        }

        scene::Object canopy;
        canopy.name = "BezierCanopy";
        canopy.mesh = state.canopyPatch.tessellate(12, 12, true, "BezierCanopy");
        canopy.model = m3d::Mat4::identity();
        scene::Material m;
        m.diffuse = m3d::Vec3(1.0f, 1.0f, 1.0f);
        m.specular = m3d::Vec3(0.22f, 0.22f, 0.22f);
        m.shininess = 64.0f;
        m.reflectivity = 0.02f;
        m.emissive = m3d::Vec3(0.010f, 0.006f, 0.002f);
        m.texture = canopyTexture;
        canopy.materials.push_back(m);
        canopy.materialNames.push_back("canopy");
        canopy.castShadow = true;
        state.scene.canopyIndex = addObject(std::move(canopy));
    }

    // --- 三个展台与三个 OBJ 展品 ---------------------------------------------
    const float pedestalHeight = 0.58f;
    const float pedestalHalf = 0.44f;
    const struct {
        const char* label;
        float x, z;
        float exhibitHeight;
        float yaw;
        const char* file;
    } exhibits[3] = {
        {"Exhibit_TV", -1.55f, -0.55f, 0.52f, 180.0f, "televisionVintage.obj"},
        {"Exhibit_Chair", 0.0f, -1.55f, 0.86f, 180.0f, "chairModernFrameCushion.obj"},
        {"Exhibit_Plant", 1.55f, -0.55f, 0.86f, 0.0f, "pottedPlant.obj"}
    };

    for (int i = 0; i < 3; ++i) {
        scene::Object pedestal;
        pedestal.name = std::string("Pedestal_") + std::to_string(i + 1);
        pedestal.mesh = makeBoxMesh(pedestalHalf, pedestalHeight * 0.5f, pedestalHalf,
                                    pedestal.name);
        pedestal.model = m3d::Mat4::translation(
            m3d::Vec3(exhibits[i].x, pedestalHeight * 0.5f, exhibits[i].z));
        pedestal.materials.push_back(colorMaterial(0.68f, 0.66f, 0.60f, 0.16f, 48.0f, 0.04f));
        pedestal.materialNames.push_back("plaster");
        pedestal.castShadow = true;
        addObject(std::move(pedestal));

        scene::Object exhibit;
        const fs::path objPath = assets / "models" / exhibits[i].file;
        std::string error;
        if (loadObjExhibit(objPath, exhibits[i].exhibitHeight,
                           m3d::Vec3(exhibits[i].x, pedestalHeight, exhibits[i].z),
                           exhibits[i].yaw, exhibit, error)) {
            exhibit.name = exhibits[i].label;
            const int index = addObject(std::move(exhibit));
            state.scene.exhibitIndices.push_back(index);
            logInfo(std::string("[A] OBJ loaded: ") + exhibits[i].file +
                    " triangles=" +
                    std::to_string(state.scene.objects[static_cast<std::size_t>(index)].mesh.triangleCount()) +
                    " materials=" +
                    std::to_string(state.scene.objects[static_cast<std::size_t>(index)].materials.size()));
        } else {
            logInfo(std::string("[A] ERROR loading ") + objPath.string() + ": " + error);
            scene::Object fallback = makeFallbackExhibit(
                exhibits[i].label, 0.28f,
                m3d::Vec3(exhibits[i].x, pedestalHeight, exhibits[i].z));
            state.scene.exhibitIndices.push_back(addObject(std::move(fallback)));
        }
    }

    // --- 移动挡光物：悬在灯下的红色方板 ---------------------------------------
    {
        scene::Object blocker;
        blocker.name = "Blocker";
        blocker.mesh = makeBoxMesh(0.22f, 0.26f, 0.06f, "Blocker");
        blocker.model = m3d::Mat4::translation(state.blockerPosition) *
                        m3d::Mat4::rotationY(m3d::radians(state.blockerYaw));
        blocker.materials.push_back(colorMaterial(0.94f, 0.35f, 0.11f, 0.25f, 64.0f, 0.02f));
        blocker.materialNames.push_back("blocker");
        blocker.castShadow = true;
        state.scene.blockerIndex = addObject(std::move(blocker));
    }

    // --- 光源：位置可调，灯泡本身用自发光小球表示 ------------------------------
    {
        state.scene.light.position = m3d::Vec3(1.15f, 2.35f, 0.85f);
        state.scene.light.target = m3d::Vec3(0.0f, 0.0f, 0.0f);
        state.scene.light.up = m3d::Vec3(0.0f, 1.0f, 0.0f);
        state.scene.light.ambient = m3d::Vec3(0.20f, 0.22f, 0.25f);
        state.scene.light.diffuse = m3d::Vec3(1.0f, 0.94f, 0.84f);
        state.scene.light.specular = m3d::Vec3(1.0f, 0.96f, 0.88f);
        state.scene.light.intensity = 1.0f;
        state.scene.light.shadowFovDegrees = 130.0f;
        state.scene.light.shadowNear = 0.15f;
        state.scene.light.shadowFar = 20.0f;

        scene::Object bulb;
        bulb.name = "LightBulb";
        bulb.mesh = makeSphereMesh(0.085f, 20, 12, "LightBulb");
        bulb.model = m3d::Mat4::translation(state.scene.light.position);
        scene::Material m;
        m.diffuse = m3d::Vec3(0.0f, 0.0f, 0.0f);
        m.specular = m3d::Vec3(0.0f, 0.0f, 0.0f);
        m.shininess = 1.0f;
        m.emissive = m3d::Vec3(1.0f, 0.84f, 0.52f);
        bulb.materials.push_back(m);
        bulb.materialNames.push_back("light");
        bulb.castShadow = false;
        bulb.isLightMarker = true;
        state.scene.lightMarkerIndex = addObject(std::move(bulb));
    }

    state.scene.roomHalfWidth = wallHalf;
    state.scene.roomHalfDepth = wallHalf;

    // --- 相机路线 ------------------------------------------------------------
    state.path.buildClosedLoop(m3d::Vec3(0.0f, 0.0f, 0.0f), 3.75f, 3.75f, 1.55f, 4);
    state.path.setLookTarget(m3d::Vec3(0.0f, 1.15f, 0.0f));
    state.path.setPresets({0.0f, 0.25f, 0.5f, 0.75f});

    // --- 阴影图 --------------------------------------------------------------
    lighting::initShadowMap(state.shadowMap, kShadowMapSize, kShadowMapSize);
    lighting::renderShadowMap(state.shadowMap, state.scene.objects, state.scene.light);
    state.shadowDirty = false;

    int totalTriangles = 0;
    for (const scene::Object& object : state.scene.objects) {
        totalTriangles += static_cast<int>(object.mesh.triangleCount());
    }
    logInfo("[main] scene objects=" + std::to_string(state.scene.objects.size()) +
            " triangles=" + std::to_string(totalTriangles) +
            " shadow-map=" + std::to_string(kShadowMapSize) + "x" +
            std::to_string(kShadowMapSize));
    logInfo("[C] shadow map ready; light=" + formatVec(state.scene.light.position, 2) +
            " bias=" + std::to_string(kShadowBias));
    logInfo("[D] camera route: closed cubic Bezier loop, 4 presets, 42 s per revolution");
    return true;
}

// ============================================================================
// 渲染
// ============================================================================
void rebuildShadowMapNow(AppState& state) {
    if (!state.shadowMap.valid) {
        lighting::initShadowMap(state.shadowMap, kShadowMapSize, kShadowMapSize);
    }
    lighting::renderShadowMap(state.shadowMap, state.scene.objects, state.scene.light);
    state.shadowDirty = false;
}

void renderRasterScene(AppState& state) {
    const int W = state.frame.width;
    const int H = state.frame.height;
    state.frame.clear(b::packColor(0.016f, 0.020f, 0.028f, 1.0f),
                      std::numeric_limits<float>::infinity());

    const nav::CameraState camera = state.path.cameraAt(static_cast<float>(state.phase), kAspect);
    const m3d::Mat4 view = nav::viewMatrix(camera);
    const m3d::Mat4 projection = nav::projectionMatrix(camera);
    const m3d::Vec3 eye = camera.eye;

    for (const scene::Object& object : state.scene.objects) {
        if (!object.visible || object.mesh.empty()) continue;

        b::RasterOptions options;
        options.cullMode = object.doubleSided ? b::CullMode::None : b::CullMode::Back;
        options.depthTest = true;

        const m3d::GeometryStageResult stage =
            m3d::runGeometryStage(object.mesh, object.model, view, projection);

        for (const m3d::ClipTriangle& clipped : stage.triangles) {
            const b::ScreenVertex s0 =
                b::projectClipVertex(clipped.v[0], W, H);
            const b::ScreenVertex s1 =
                b::projectClipVertex(clipped.v[1], W, H);
            const b::ScreenVertex s2 =
                b::projectClipVertex(clipped.v[2], W, H);

            const scene::Material& baseMaterial = object.materialFor(clipped.materialIndex);
            const auto shadowFactor = [&](const m3d::Vec3& position) -> float {
                if (!state.shadowsEnabled || object.isLightMarker) return 1.0f;
                return lighting::shadowTest(position, state.shadowMap, kShadowBias)
                           ? 0.0f
                           : 1.0f;
            };

            if (state.shadeMode == lighting::ShadeMode::Flat) {
                const m3d::Vec3 p0 = clipped.v[0].worldPosition;
                const m3d::Vec3 p1 = clipped.v[1].worldPosition;
                const m3d::Vec3 p2 = clipped.v[2].worldPosition;
                const m3d::Vec3 center = (p0 + p1 + p2) / 3.0f;
                m3d::Vec3 faceNormal = m3d::normalized(m3d::cross(p1 - p0, p2 - p0));
                if (m3d::lengthSquared(faceNormal) < 1.0e-20f) {
                    faceNormal = m3d::normalized(clipped.v[0].worldNormal);
                }
                if (m3d::dot(faceNormal, eye - center) < 0.0f) faceNormal = -faceNormal;
                const float flatShadow = shadowFactor(center);
                const m3d::Vec3 flatView = m3d::normalized(eye - center);

                // Flat：光照参数固定为三角形的中心/面法线，但纹理仍在片元里采样，
                // 这样切换着色模式不会把纹理也“切掉”。
                b::rasterizeTriangle(
                    state.frame, s0, s1, s2,
                    [&, center, faceNormal, flatView, flatShadow](const b::Fragment& fragment) {
                        scene::Material lit = baseMaterial;
                        lit.diffuse = baseMaterial.albedo(fragment.uv);
                        const m3d::Vec3 color = lighting::shadeFlat(
                            center, faceNormal, flatView, lit, state.scene.light, flatShadow);
                        return scene::linearToSrgb(color);
                    },
                    options);
            } else if (state.shadeMode == lighting::ShadeMode::Gouraud) {
                b::ScreenVertex sv[3] = {s0, s1, s2};
                for (int k = 0; k < 3; ++k) {
                    m3d::Vec3 n = m3d::normalized(clipped.v[k].worldNormal);
                    if (m3d::dot(n, eye - clipped.v[k].worldPosition) < 0.0f) n = -n;
                    sv[k].normal = n;
                    sv[k].worldPos = clipped.v[k].worldPosition;
                    // Gouraud 的顶点颜色只包含光照，纹理在片元阶段乘上去。
                    scene::Material lit = baseMaterial;
                    sv[k].color = lighting::shadeGouraudVertex(
                        clipped.v[k].worldPosition, n, eye - clipped.v[k].worldPosition,
                        lit, state.scene.light, shadowFactor(clipped.v[k].worldPosition));
                }
                b::rasterizeTriangle(
                    state.frame, sv[0], sv[1], sv[2],
                    [&, baseMaterial](const b::Fragment& fragment) {
                        m3d::Vec3 textureFactor(1.0f, 1.0f, 1.0f);
                        if (baseMaterial.texture && baseMaterial.texture->valid()) {
                            textureFactor = baseMaterial.texture->sampleLinear(
                                fragment.uv.x * baseMaterial.uvScaleU,
                                fragment.uv.y * baseMaterial.uvScaleV);
                        }
                        return scene::linearToSrgb(
                            scene::multiply(fragment.color, textureFactor));
                    },
                    options);
            } else {
                b::ScreenVertex sv[3] = {s0, s1, s2};
                for (int k = 0; k < 3; ++k) {
                    sv[k].normal = clipped.v[k].worldNormal;
                    sv[k].worldPos = clipped.v[k].worldPosition;
                    sv[k].color = m3d::Vec3(1.0f, 1.0f, 1.0f);
                }
                const scene::Object* objectPtr = &object;
                b::rasterizeTriangle(
                    state.frame, sv[0], sv[1], sv[2],
                    [&, objectPtr](const b::Fragment& fragment) -> m3d::Vec3 {
                        m3d::Vec3 n = m3d::normalized(fragment.normal);
                        if (m3d::dot(n, eye - fragment.worldPos) < 0.0f) n = -n;
                        scene::Material lit = objectPtr->materialFor(clipped.materialIndex);
                        // 上面取的是默认材质，下面用真正的材质重置 diffuse
                        // （clip 循环里的 baseMaterial 是同一个三角形的材质）。
                        lit.diffuse = baseMaterial.albedo(fragment.uv);
                        const m3d::Vec3 color = lighting::shadePhongPixel(
                            fragment.worldPos, n, eye - fragment.worldPos,
                            lit, state.scene.light, shadowFactor(fragment.worldPos));
                        return scene::linearToSrgb(color);
                    },
                    options);
            }
        }
    }
}

void renderLightDepthView(AppState& state) {
    const int W = state.frame.width;
    const int H = state.frame.height;
    const auto& depth = state.shadowMap.depth;
    state.frame.clear(b::packColor(0.008f, 0.010f, 0.014f, 1.0f),
                      std::numeric_limits<float>::infinity());
    if (state.shadowMap.width <= 0 || state.shadowMap.height <= 0 || depth.empty()) return;

    const int mapSize = std::min(W, H);
    const int x0 = (W - mapSize) / 2;
    const int y0 = (H - mapSize) / 2;

    for (int py = 0; py < mapSize; ++py) {
        const int sy = std::min(state.shadowMap.height - 1,
                                static_cast<int>((static_cast<long long>(py) *
                                                  state.shadowMap.height) / mapSize));
        for (int px = 0; px < mapSize; ++px) {
            const int sx = std::min(state.shadowMap.width - 1,
                                    static_cast<int>((static_cast<long long>(px) *
                                                      state.shadowMap.width) / mapSize));
            const float ndc = depth[static_cast<std::size_t>(sy) * state.shadowMap.width + sx];
            float r = 0.015f, g = 0.02f, b = 0.03f;
            if (std::isfinite(ndc)) {
                const float d = lighting::linearizeDepth(ndc, state.shadowMap.nearPlane,
                                                         state.shadowMap.farPlane);
                const float u = m3d::clampf((d - 0.4f) / 7.0f, 0.0f, 1.0f);
                const float brightness = std::pow(1.0f - u, 1.6f);
                // 深度图用偏蓝的灰度：近处亮、远处暗，空白（+inf）保持黑色。
                r = 0.020f + 0.93f * brightness;
                g = 0.030f + 0.89f * brightness;
                b = 0.050f + 0.82f * brightness;
            }
            state.frame.color[static_cast<std::size_t>(y0 + py) * W + (x0 + px)] =
                b::packColor(r, g, b, 1.0f);
        }
    }
}

void composeRayTrace(AppState& state) {
    const int W = state.frame.width;
    const int H = state.frame.height;
    const b::FrameBuffer& image = state.rtImage;
    if (image.empty()) {
        state.frame.clear(b::packColor(0.02f, 0.02f, 0.03f, 1.0f),
                          std::numeric_limits<float>::infinity());
        return;
    }
    for (int py = 0; py < H; ++py) {
        const int sy = std::min(image.height - 1, py * image.height / H);
        for (int px = 0; px < W; ++px) {
            const int sx = std::min(image.width - 1, px * image.width / W);
            state.frame.color[static_cast<std::size_t>(py) * W + px] =
                image.color[static_cast<std::size_t>(sy) * image.width + sx];
        }
    }
}

void renderRayTraceNow(AppState& state) {
    // 光追本身用射线阴影；这里把 C 的阴影图补到最新，是为了同时记录
    // 实验 2 需要的“光源空间深度 / 阴影图深度”，保证日志与画面一致。
    if (state.shadowDirty || !state.shadowMap.valid) rebuildShadowMapNow(state);

    raytrace::Options options;
    options.width = 320;
    options.height = 240;
    options.indirect = state.indirectEnabled;

    state.rtCamera.aspect = kAspect;
    raytrace::render(state.scene, state.rtCamera, options, state.rtImage, &state.rtStats);
    state.rtReady = true;

    std::ostringstream report;
    report << "[D][raytrace] " << options.width << "x" << options.height
           << " indirect=" << (options.indirect ? "ON" : "OFF")
           << " triangles=" << state.rtStats.triangles
           << " objects=" << state.rtStats.objects
           << " time=" << std::fixed << std::setprecision(3) << state.rtStats.seconds << "s";
    report << " primary=" << state.rtStats.primaryRays
           << " hits=" << state.rtStats.primaryHits
           << " shadowRays=" << state.rtStats.shadowRays
           << " mirrorRays=" << state.rtStats.reflectionRays
           << " mirrorHits=" << state.rtStats.reflectionHits;
    if (state.rtStats.centerHit) {
        const scene::Object& object =
            state.scene.objects[static_cast<std::size_t>(state.rtStats.centerObject)];
        report << " | center: " << object.name
               << " material=" << materialNameOf(object, state.rtStats.centerMaterial)
               << " t=" << std::fixed << std::setprecision(3) << state.rtStats.centerT
               << " albedo=" << formatVec(state.rtStats.centerAlbedo, 3)
               << " radiance=" << formatVec(state.rtStats.centerRadiance, 3);
        lighting::ShadowProbe probe;
        if (lighting::probeShadowMap(state.rtStats.centerPoint, state.shadowMap,
                                     probe, kShadowBias)) {
            report << " | shadowProbe: u=" << std::fixed << std::setprecision(3) << probe.u
                   << " v=" << probe.v
                   << " receiverNdc=" << probe.receiverNdcDepth
                   << " storedNdc=" << probe.storedNdcDepth
                   << " receiverLinear=" << probe.receiverLinearDepth
                   << " storedLinear=" << probe.storedLinearDepth
                   << " bias=" << probe.bias
                   << " shadowed=" << (probe.shadowed ? "yes" : "no");
        } else {
            report << " | shadowProbe: outside shadow map";
        }
    } else {
        report << " | center: miss";
    }
    if (state.rtStats.reflectionSample) {
        report << " | mirrorSample origin=" << formatVec(state.rtStats.reflectionOrigin, 3)
               << " dir=" << formatVec(state.rtStats.reflectionDirection, 3)
               << " hitObject="
               << (state.rtStats.reflectionObject >= 0
                       ? state.scene.objects[static_cast<std::size_t>(state.rtStats.reflectionObject)].name
                       : std::string("none"));
        if (state.rtStats.reflectionObject >= 0) {
            const scene::Object& ro =
                state.scene.objects[static_cast<std::size_t>(state.rtStats.reflectionObject)];
            report << " hitMaterial=" << materialNameOf(ro, state.rtStats.reflectionMaterial)
                   << " t=" << std::fixed << std::setprecision(3) << state.rtStats.reflectionT
                   << " albedo=" << formatVec(state.rtStats.reflectionAlbedo, 3)
                   << " radiance=" << formatVec(state.rtStats.reflectionRadiance, 3);
        }
    }
    state.lastRtReport = report.str();
    logInfo(state.lastRtReport);
}

overlay::OverlayState buildOverlayState(const AppState& state) {
    overlay::OverlayState overlayState;
    overlayState.helpVisible = state.showHelp;
    overlayState.rayTraceMode = state.rtMode;
    overlayState.shadowMapView = state.viewMode == 1;
    overlayState.tourPaused = state.tourPaused;
    overlayState.moveMode = state.moveMode;

    std::ostringstream mode;
    std::ostringstream detail;
    std::ostringstream stats;

    if (state.rtMode) {
        mode << "CPU RAY TRACE 320x240  |  INDIRECT "
             << (state.indirectEnabled ? "ON" : "OFF")
             << "  |  SNAPSHOT CAM T=" << std::fixed << std::setprecision(3)
             << state.rtTourT;
        detail << "ONE PRIMARY RAY + SHADOW RAYS + ONE MIRROR BOUNCE  |  "
               << "LIGHT" << formatVec(state.scene.light.position, 2);
        stats << "RAYS " << state.rtStats.primaryRays
              << "  HITS " << state.rtStats.primaryHits
              << "  SHADOW " << state.rtStats.shadowRays
              << "  MIRROR " << state.rtStats.reflectionRays
              << "/" << state.rtStats.reflectionHits
              << "  TIME " << std::fixed << std::setprecision(2) << state.rtStats.seconds << "s";
    } else if (state.viewMode == 1) {
        mode << "LIGHT DEPTH MAP  " << kShadowMapSize << "x" << kShadowMapSize
             << "  |  LIGHT-SPACE NDC Z  |  TOUR "
             << (state.tourPaused ? "PAUSE" : "PLAY");
        detail << "LIGHT" << formatVec(state.scene.light.position, 2)
               << "  TARGET" << formatVec(state.scene.light.target, 2)
               << "  BIAS " << std::fixed << std::setprecision(2) << kShadowBias
               << "  |  SHADOWS " << (state.shadowsEnabled ? "ON" : "OFF");
    } else {
        mode << lighting::shadeModeName(state.shadeMode)
             << "  |  SHADOWS " << (state.shadowsEnabled ? "ON" : "OFF")
             << "  |  TOUR " << (state.tourPaused ? "PAUSE" : "PLAY")
             << "  |  CAM T=" << std::fixed << std::setprecision(3) << state.phase
             << "  |  MOVE "
             << (state.moveMode == 0 ? "NONE" :
                 (state.moveMode == 1 ? "LIGHT" : "BLOCKER"));
        detail << "LIGHT" << formatVec(state.scene.light.position, 2)
               << "  BLOCKER" << formatVec(state.blockerPosition, 2)
               << "  CANOPY " << state.canopySegments << "x" << state.canopySegments
               << "  |  INDIRECT " << (state.indirectEnabled ? "ON" : "OFF");
    }

    overlayState.modeLine = mode.str();
    overlayState.detailLine = detail.str();
    overlayState.rayStatsLine = state.rtMode ? stats.str() : std::string();
    overlayState.hintLine =
        "SPACE PAUSE  1-4 CAM  F1-F3 SHADE  F4 SHADOW  V DEPTH  T RAYTRACE  "
        "I INDIRECT  L MOVE  H HELP";
    return overlayState;
}

void renderFinalFrame(AppState& state) {
    if (state.frame.width != kFrameWidth || state.frame.height != kFrameHeight) {
        state.frame.resize(kFrameWidth, kFrameHeight);
    }

    if (state.rtMode) {
        if (!state.rtReady) renderRayTraceNow(state);
        composeRayTrace(state);
    } else if (state.viewMode == 1) {
        if (state.shadowDirty || !state.shadowMap.valid) rebuildShadowMapNow(state);
        renderLightDepthView(state);
    } else {
        if (state.shadowDirty || !state.shadowMap.valid) rebuildShadowMapNow(state);
        renderRasterScene(state);
    }

    if (state.showOverlay) {
        const nav::CameraState overlayCamera =
            state.rtMode ? state.rtCamera
                         : state.path.cameraAt(static_cast<float>(state.phase), kAspect);
        const float overlayT = static_cast<float>(state.rtMode ? state.rtTourT : state.phase);
        overlay::drawOverlay(state.frame, state.scene, state.path, overlayCamera,
                             overlayT, buildOverlayState(state));
    }
    state.dirty = false;
}

// ============================================================================
// 操作
// ============================================================================
bool saveFrameTo(const AppState& state, const fs::path& path) {
    std::error_code ec;
    fs::create_directories(path.parent_path(), ec);
    if (!b::savePngWide(path.wstring(), state.frame)) {
        logInfo("[B] ERROR: cannot save " + path.filename().string());
        return false;
    }
    return true;
}

std::string relativeDisplayName(const AppState& state, const fs::path& path) {
    std::error_code ec;
    const fs::path rel = fs::relative(path, state.root, ec);
    if (!ec && !rel.empty()) return rel.generic_string();
    return path.filename().generic_string();
}

void saveScreenshot(AppState& state) {
    if (state.frame.empty()) renderFinalFrame(state);
    std::error_code ec;
    fs::create_directories(state.screenshotDir, ec);
    for (int i = state.screenshotCounter; i < 100000; ++i) {
        std::ostringstream name;
        name << "shot_" << std::setw(4) << std::setfill('0') << i << ".png";
        const fs::path path = state.screenshotDir / name.str();
        if (fs::exists(path, ec)) continue;
        if (saveFrameTo(state, path)) {
            state.screenshotCounter = i + 1;
            logInfo("[S] screenshot saved: " + relativeDisplayName(state, path));
        }
        return;
    }
    logInfo("[S] ERROR: no free screenshot name");
}

void setPresetPhase(AppState& state, float t) {
    state.phase = t - std::floor(t);
    state.tourPaused = true;
    state.dirty = true;
    logInfo("[D] preset camera t=" + std::to_string(state.phase));
}

void setBlockerPosition(AppState& state, const m3d::Vec3& position) {
    state.blockerPosition = position;
    state.blockerPosition.x = m3d::clampf(state.blockerPosition.x, -3.0f, 3.0f);
    state.blockerPosition.y = m3d::clampf(state.blockerPosition.y, 0.35f, 2.75f);
    state.blockerPosition.z = m3d::clampf(state.blockerPosition.z, -3.0f, 3.0f);
    updateBlockerModel(state);
    state.shadowDirty = true;
    state.dirty = true;
}

void setLightPosition(AppState& state, const m3d::Vec3& position) {
    state.scene.light.position = position;
    state.scene.light.position.x = m3d::clampf(state.scene.light.position.x, -2.8f, 2.8f);
    state.scene.light.position.y = m3d::clampf(state.scene.light.position.y, 1.2f, 2.8f);
    state.scene.light.position.z = m3d::clampf(state.scene.light.position.z, -2.8f, 2.8f);
    updateLightMarkerModel(state);
    state.shadowDirty = true;
    state.dirty = true;
}

void moveSelectedTarget(AppState& state, float dx, float dy, float dz) {
    if (state.moveMode == 1) {
        setLightPosition(state, state.scene.light.position + m3d::Vec3(dx, dy, dz));
        logInfo("[C] light -> " + formatVec(state.scene.light.position, 2) +
                " (shadow map dirty)");
    } else if (state.moveMode == 2) {
        setBlockerPosition(state, state.blockerPosition + m3d::Vec3(dx, dy, dz));
        logInfo("[C] blocker -> " + formatVec(state.blockerPosition, 2) +
                " (shadow map dirty)");
    }
}

void enterRayTrace(AppState& state) {
    state.rtCamera = state.path.cameraAt(static_cast<float>(state.phase), kAspect);
    state.rtTourT = state.phase;
    state.rtMode = true;
    state.rtReady = false;
    state.viewMode = 0;
    state.showHelp = false;
    logInfo("[D] ray trace snapshot taken at camera t=" +
            std::to_string(state.rtTourT) + "; scene frozen for this snapshot");
    renderRayTraceNow(state);
    state.dirty = true;
}

void handleKeyDown(AppState& state, WPARAM key, bool repeat) {
    const bool toggle = !repeat;

    if (key == VK_ESCAPE) {
        DestroyWindow(state.hwnd);
        return;
    }

    if (key == VK_SPACE && toggle) {
        if (!state.rtMode) {
            state.tourPaused = !state.tourPaused;
            state.dirty = true;
            logInfo(state.tourPaused ? "[D] tour paused" : "[D] tour resumed");
        }
        return;
    }

    if (key >= '1' && key <= '4' && toggle) {
        if (!state.rtMode) {
            const int index = static_cast<int>(key - '1');
            const std::vector<float>& presets = state.path.presets();
            if (index >= 0 && index < static_cast<int>(presets.size())) {
                setPresetPhase(state, presets[static_cast<std::size_t>(index)]);
            }
        }
        return;
    }

    if (key == VK_F1 || key == VK_F2 || key == VK_F3) {
        if (toggle && !state.rtMode) {
            state.shadeMode = (key == VK_F1) ? lighting::ShadeMode::Flat
                                             : (key == VK_F2 ? lighting::ShadeMode::Gouraud
                                                             : lighting::ShadeMode::Phong);
            state.dirty = true;
            logInfo(std::string("[C] shading mode -> ") + lighting::shadeModeName(state.shadeMode));
        }
        return;
    }

    if (key == VK_F4 && toggle) {
        if (!state.rtMode) {
            state.shadowsEnabled = !state.shadowsEnabled;
            state.dirty = true;
            logInfo(std::string("[C] shadows -> ") + (state.shadowsEnabled ? "ON" : "OFF"));
        }
        return;
    }

    if (key == 'V' && toggle) {
        if (!state.rtMode) {
            state.viewMode = (state.viewMode == 0) ? 1 : 0;
            state.dirty = true;
            logInfo(state.viewMode == 1 ? "[B/C] view -> light depth map"
                                        : "[B/C] view -> colour");
        }
        return;
    }

    if (key == 'T' && toggle) {
        if (!state.rtMode) {
            enterRayTrace(state);
        } else {
            state.rtMode = false;
            state.rtReady = false;
            state.dirty = true;
            logInfo("[D] ray trace view closed; raster view restored");
        }
        return;
    }

    if (key == 'I' && toggle) {
        state.indirectEnabled = !state.indirectEnabled;
        logInfo(std::string("[D] indirect mirror bounce -> ") +
                (state.indirectEnabled ? "ON" : "OFF"));
        if (state.rtMode) {
            state.rtReady = false;
            state.dirty = true;
        }
        return;
    }

    if (key == 'L' && toggle) {
        if (!state.rtMode) {
            state.moveMode = (state.moveMode + 1) % 3;
            state.dirty = true;
            logInfo(std::string("[main] move target -> ") +
                    (state.moveMode == 0 ? "NONE" :
                     (state.moveMode == 1 ? "LIGHT" : "BLOCKER")));
        }
        return;
    }

    if (key == VK_LEFT || key == VK_RIGHT || key == VK_UP || key == VK_DOWN ||
        key == VK_PRIOR || key == VK_NEXT) {
        if (state.rtMode || state.moveMode == 0) return;
        const float step = 0.10f;
        if (key == VK_LEFT) moveSelectedTarget(state, -step, 0.0f, 0.0f);
        else if (key == VK_RIGHT) moveSelectedTarget(state, step, 0.0f, 0.0f);
        else if (key == VK_UP) moveSelectedTarget(state, 0.0f, 0.0f, -step);
        else if (key == VK_DOWN) moveSelectedTarget(state, 0.0f, 0.0f, step);
        else if (key == VK_PRIOR) moveSelectedTarget(state, 0.0f, step, 0.0f);
        else if (key == VK_NEXT) moveSelectedTarget(state, 0.0f, -step, 0.0f);
        return;
    }

    if ((key == VK_OEM_4 || key == VK_OEM_6) && toggle) {
        if (!state.rtMode) {
            int next = state.canopySegments + ((key == VK_OEM_6) ? 2 : -2);
            next = std::clamp(next, 4, 40);
            if (next != state.canopySegments) {
                state.canopySegments = next;
                rebuildCanopy(state);
                state.dirty = true;
                logInfo("[A] Bezier canopy subdivisions -> " +
                        std::to_string(next) + "x" + std::to_string(next));
            }
        }
        return;
    }

    if (key == 'S' && toggle) {
        if (state.dirty) renderFinalFrame(state);
        saveScreenshot(state);
        return;
    }

    if (key == 'H' && toggle) {
        state.showHelp = !state.showHelp;
        state.dirty = true;
    } else if (key == 'O' && toggle) {
        state.showOverlay = !state.showOverlay;
        if (!state.showOverlay) state.showHelp = false;
        state.dirty = true;
    }
}

void handleLeftClick(AppState& state, int clientX, int clientY) {
    if (state.rtMode || !state.showOverlay || state.showHelp || state.hwnd == nullptr) return;
    RECT rect{};
    if (!GetClientRect(state.hwnd, &rect)) return;
    const int cw = rect.right - rect.left;
    const int ch = rect.bottom - rect.top;
    if (cw <= 0 || ch <= 0 || state.frame.empty()) return;

    const int fx = static_cast<int>(static_cast<long long>(clientX) *
                                    state.frame.width / cw);
    const int fy = static_cast<int>(static_cast<long long>(clientY) *
                                    state.frame.height / ch);
    float worldX = 0.0f, worldZ = 0.0f;
    if (overlay::miniMapPixelToWorld(state.scene, state.frame.width, state.frame.height,
                                     fx, fy, worldX, worldZ)) {
        const float t = state.path.nearestTByXZ(m3d::Vec3(worldX, 0.0f, worldZ));
        setPresetPhase(state, t);
        logInfo("[D] mini-map click -> nearest route t=" + std::to_string(t) +
                " worldXZ=(" + std::to_string(worldX) + "," + std::to_string(worldZ) + ")");
    }
}

// ============================================================================
// Windows GDI 窗口
// ============================================================================
std::vector<uint32_t> g_presentPixels;

void blitFrame(HDC hdc, const b::FrameBuffer& frame, int clientWidth, int clientHeight) {
    if (frame.empty() || clientWidth <= 0 || clientHeight <= 0) return;
    g_presentPixels.resize(static_cast<std::size_t>(frame.width) * frame.height);
    for (std::size_t i = 0; i < frame.color.size(); ++i) {
        const uint32_t c = frame.color[i];
        const uint32_t r = (c >> 24) & 0xFFu;
        const uint32_t g = (c >> 16) & 0xFFu;
        const uint32_t b = (c >> 8) & 0xFFu;
        g_presentPixels[i] = (r << 16) | (g << 8) | b;
    }

    BITMAPINFO info{};
    info.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
    info.bmiHeader.biWidth = frame.width;
    info.bmiHeader.biHeight = -frame.height; // top-down DIB
    info.bmiHeader.biPlanes = 1;
    info.bmiHeader.biBitCount = 32;
    info.bmiHeader.biCompression = BI_RGB;

    StretchDIBits(hdc, 0, 0, clientWidth, clientHeight,
                  0, 0, frame.width, frame.height,
                  g_presentPixels.data(), &info, DIB_RGB_COLORS, SRCCOPY);
}

LRESULT CALLBACK windowProc(HWND hwnd, UINT message, WPARAM wParam, LPARAM lParam) {
    switch (message) {
        case WM_SIZE: {
            if (g_app != nullptr) g_app->dirty = true;
            return 0;
        }
        case WM_ERASEBKGND:
            return 1;
        case WM_PAINT: {
            PAINTSTRUCT paint{};
            HDC hdc = BeginPaint(hwnd, &paint);
            RECT rect{};
            GetClientRect(hwnd, &rect);
            if (g_app != nullptr && !g_app->frame.empty()) {
                blitFrame(hdc, g_app->frame, rect.right - rect.left, rect.bottom - rect.top);
            }
            EndPaint(hwnd, &paint);
            return 0;
        }
        case WM_KEYDOWN: {
            if (g_app != nullptr) {
                const bool repeat = (lParam & (1LL << 30)) != 0;
                handleKeyDown(*g_app, wParam, repeat);
            }
            return 0;
        }
        case WM_LBUTTONDOWN: {
            if (g_app != nullptr) {
                handleLeftClick(*g_app, GET_X_LPARAM(lParam), GET_Y_LPARAM(lParam));
            }
            return 0;
        }
        case WM_CLOSE:
            DestroyWindow(hwnd);
            return 0;
        case WM_DESTROY:
            if (g_app != nullptr) g_app->running = false;
            PostQuitMessage(0);
            return 0;
        default:
            return DefWindowProcW(hwnd, message, wParam, lParam);
    }
}

bool createGalleryWindow(AppState& state) {
    SetProcessDPIAware();
    HINSTANCE instance = GetModuleHandleW(nullptr);
    const wchar_t* className = L"Mini3DGalleryWindowClass";

    WNDCLASSEXW cls{};
    cls.cbSize = sizeof(WNDCLASSEXW);
    cls.style = CS_HREDRAW | CS_VREDRAW;
    cls.lpfnWndProc = windowProc;
    cls.hInstance = instance;
    cls.hCursor = LoadCursorW(nullptr, MAKEINTRESOURCEW(32512)); // IDC_ARROW
    cls.hbrBackground = nullptr;
    cls.lpszClassName = className;
    if (!RegisterClassExW(&cls) && GetLastError() != ERROR_CLASS_ALREADY_EXISTS) return false;

    const DWORD style = WS_OVERLAPPED | WS_CAPTION | WS_SYSMENU | WS_MINIMIZEBOX;
    RECT windowRect{0, 0, kFrameWidth, kFrameHeight};
    AdjustWindowRectEx(&windowRect, style, FALSE, 0);
    const int windowWidth = windowRect.right - windowRect.left;
    const int windowHeight = windowRect.bottom - windowRect.top;

    const int screenWidth = GetSystemMetrics(SM_CXSCREEN);
    const int screenHeight = GetSystemMetrics(SM_CYSCREEN);
    const int x = std::max(0, (screenWidth - windowWidth) / 2);
    const int y = std::max(0, (screenHeight - windowHeight) / 2);

    HWND hwnd = CreateWindowExW(0, className,
                                L"迷你三维展厅 | CPU Software Renderer (A/B/C/D)",
                                style, x, y, windowWidth, windowHeight,
                                nullptr, nullptr, instance, nullptr);
    if (hwnd == nullptr) return false;
    state.hwnd = hwnd;
    ShowWindow(hwnd, SW_SHOW);
    UpdateWindow(hwnd);
    SetForegroundWindow(hwnd);
    SetFocus(hwnd);
    return true;
}

void presentToWindow(AppState& state) {
    if (state.hwnd == nullptr || state.frame.empty()) return;
    RECT rect{};
    GetClientRect(state.hwnd, &rect);
    const int cw = rect.right - rect.left;
    const int ch = rect.bottom - rect.top;
    HDC hdc = GetDC(state.hwnd);
    if (hdc != nullptr) {
        blitFrame(hdc, state.frame, cw, ch);
        ReleaseDC(state.hwnd, hdc);
    }
}

// ============================================================================
// 演示 / 冒烟测试 / 入口
// ============================================================================
void printUsage() {
    std::cout
        << "Mini 3D Gallery - integrated A/B/C/D CPU renderer\n"
        << "Usage:\n"
        << "  MiniGallery.exe                 interactive window\n"
        << "  MiniGallery.exe --demo [dir]    render demo screenshots and exit\n"
        << "  MiniGallery.exe --smoke [png]   open window, render, save one frame, exit\n"
        << "  MiniGallery.exe --help\n\n"
        << "Interactive keys:\n"
        << "  SPACE pause/resume tour      1-4 preset camera\n"
        << "  F1/F2/F3 Flat/Gouraud/Phong  F4 shadows on/off\n"
        << "  V colour <-> light depth map T CPU ray trace snapshot\n"
        << "  I indirect mirror bounce     L cycle move target\n"
        << "  arrows move target X/Z       PGUP/PGDN move target Y\n"
        << "  [ / ] Bezier canopy subdivisions\n"
        << "  S save screenshot            O show/hide overlay\n"
        << "  H help                       LMB mini-map: jump camera\n"
        << "  ESC quit\n";
}

int runDemo(AppState& state, const fs::path& outputDir) {
    std::error_code ec;
    fs::create_directories(outputDir, ec);
    std::ostringstream report;
    report << "Mini 3D Gallery demo log\n";
    report << "project root: " << state.root.u8string() << "\n";
    report << "frame: " << kFrameWidth << "x" << kFrameHeight << "\n";
    report << "shadow map: " << kShadowMapSize << "x" << kShadowMapSize << "\n";
    report << "shadow bias: " << kShadowBias << "\n\n";

    int saved = 0;
    const auto save = [&](const std::string& name) {
        const fs::path path = outputDir / name;
        if (saveFrameTo(state, path)) {
            ++saved;
            logInfo("[demo] saved " + name);
        } else {
            logInfo("[demo] FAILED " + name);
        }
    };

    state.showOverlay = true;
    state.showHelp = false;
    state.tourPaused = true;
    state.rtMode = false;
    state.rtReady = false;
    state.viewMode = 0;
    state.shadowsEnabled = true;
    state.shadeMode = lighting::ShadeMode::Phong;
    state.phase = 0.0;
    state.dirty = true;

    renderFinalFrame(state);
    save("01_hall_phong.png");
    report << "01_hall_phong: phong, shadows on, tour t=0.000\n";

    state.shadeMode = lighting::ShadeMode::Flat;
    state.dirty = true;
    renderFinalFrame(state);
    save("02_hall_flat.png");

    state.shadeMode = lighting::ShadeMode::Gouraud;
    state.dirty = true;
    renderFinalFrame(state);
    save("03_hall_gouraud.png");

    state.shadeMode = lighting::ShadeMode::Phong;
    state.showOverlay = false;
    state.dirty = true;
    renderFinalFrame(state);
    save("04_hall_clean.png");
    report << "02-04: Flat / Gouraud / Phong and clean frame\n";

    state.showOverlay = true;
    state.viewMode = 1;
    state.dirty = true;
    renderFinalFrame(state);
    save("05_light_depth_map.png");
    report << "05: light depth map (NDC z, linearized for display)\n";

    state.viewMode = 0;
    state.rtCamera = state.path.cameraAt(0.0f, kAspect);
    state.rtTourT = 0.0;
    state.rtMode = true;
    state.rtReady = false;
    state.indirectEnabled = false;
    renderRayTraceNow(state);
    state.dirty = true;
    renderFinalFrame(state);
    save("06_raytrace_direct.png");
    report << "06: CPU ray trace direct only\n";
    report << "  " << state.lastRtReport << "\n";

    state.indirectEnabled = true;
    state.rtReady = false;
    renderRayTraceNow(state);
    state.dirty = true;
    renderFinalFrame(state);
    save("07_raytrace_indirect.png");
    report << "07: CPU ray trace with one mirror bounce\n";
    report << "  " << state.lastRtReport << "\n";
    report << "  last RT stats: "
           << (state.indirectEnabled ? "indirect ON" : "indirect OFF")
           << ", primary=" << state.rtStats.primaryRays
           << ", hits=" << state.rtStats.primaryHits
           << ", shadow=" << state.rtStats.shadowRays
           << ", mirror=" << state.rtStats.reflectionRays
           << "/" << state.rtStats.reflectionHits
           << ", seconds=" << std::fixed << std::setprecision(3) << state.rtStats.seconds
           << "\n";
    if (state.rtStats.centerHit) {
        report << "  center hit: "
               << state.scene.objects[static_cast<std::size_t>(state.rtStats.centerObject)].name
               << ", t=" << std::fixed << std::setprecision(3) << state.rtStats.centerT
               << ", cameraDepth(t)=" << state.rtStats.centerT
               << ", lightLinearDepth="
               << lighting::lightSpaceLinearDepth(state.rtStats.centerPoint, state.shadowMap)
               << "\n";
    }
    if (state.rtStats.reflectionSample) {
        report << "  mirror sample: origin=" << formatVec(state.rtStats.reflectionOrigin, 3)
               << " dir=" << formatVec(state.rtStats.reflectionDirection, 3)
               << " hitObject="
               << (state.rtStats.reflectionObject >= 0
                       ? state.scene.objects[static_cast<std::size_t>(state.rtStats.reflectionObject)].name
                       : std::string("none"))
               << " t=" << std::fixed << std::setprecision(3) << state.rtStats.reflectionT
               << " albedo=" << formatVec(state.rtStats.reflectionAlbedo, 3)
               << "\n";
    }

    state.rtMode = false;
    state.rtReady = false;
    state.indirectEnabled = false;
    state.shadeMode = lighting::ShadeMode::Phong;
    state.showOverlay = true;
    state.phase = 0.5;
    state.dirty = true;
    renderFinalFrame(state);
    save("08_hall_rear_view.png");
    report << "08: rear view at camera t=0.500, same Phong lighting\n";

    state.phase = 0.0;
    setBlockerPosition(state, m3d::Vec3(-0.35f, 1.25f, 0.15f));
    state.dirty = true;
    renderFinalFrame(state);
    save("09_blocker_moved.png");
    report << "09: blocker moved to " << formatVec(state.blockerPosition, 2)
           << " (shadow map must be re-rendered)\n";

    state.shadeMode = lighting::ShadeMode::Phong;
    state.showOverlay = true;
    state.showHelp = true;
    state.dirty = true;
    renderFinalFrame(state);
    save("10_help.png");
    state.showHelp = false;
    report << "10: controls overlay\n";

    report << "\nlast shadow map generation: " << state.shadowMap.generation << "\n";
    report << "saved images: " << saved << "\n";

    // 从最后一次 raster 帧中读取一个中央像素，便于确认画面不是纯黑。
    if (!state.frame.empty()) {
        const uint32_t c = state.frame.color[static_cast<std::size_t>(state.frame.height / 2) *
                                                 state.frame.width + state.frame.width / 2];
        report << "center pixel: 0x" << std::hex << std::setw(8) << std::setfill('0') << c
               << std::dec << "\n";
    }

    const fs::path logPath = outputDir / "demo.log";
    std::ofstream logFile(logPath);
    if (logFile) logFile << report.str();
    logInfo("\n" + report.str());
    logInfo("[demo] output directory: " + outputDir.u8string());

    state.tourPaused = false;
    return saved > 0 ? 0 : 1;
}

int runWindow(AppState& state) {
    if (!createGalleryWindow(state)) {
        logInfo("[main] ERROR: cannot create window");
        return 1;
    }
    if (!state.smokePath.empty()) {
        state.tourPaused = true;
        state.dirty = true;
    }

    auto last = std::chrono::steady_clock::now();
    const auto start = last;
    bool smokeSaved = false;

    while (state.running) {
        MSG message{};
        while (PeekMessageW(&message, nullptr, 0, 0, PM_REMOVE)) {
            if (message.message == WM_QUIT) {
                state.running = false;
                break;
            }
            TranslateMessage(&message);
            DispatchMessageW(&message);
        }
        if (!state.running) break;

        const auto now = std::chrono::steady_clock::now();
        const double dt = std::clamp(
            std::chrono::duration<double>(now - last).count(), 0.0, 0.10);
        last = now;

        if (!state.tourPaused && !state.rtMode) {
            state.phase += dt / kTourPeriodSeconds;
            state.phase -= std::floor(state.phase);
            state.dirty = true;
        }

        if (state.dirty) {
            renderFinalFrame(state);
            presentToWindow(state);
        }

        if (!state.smokePath.empty() && !smokeSaved &&
            std::chrono::duration<double>(now - start).count() > 1.2) {
            if (state.dirty) renderFinalFrame(state);
            presentToWindow(state);
            saveFrameTo(state, state.smokePath);
            smokeSaved = true;
            state.smokeDone = true;
            logInfo("[smoke] saved " + state.smokePath.filename().string());
            PostQuitMessage(0);
            state.running = false;
        }

        Sleep(4);
    }

    return 0;
}

} // namespace

int main(int argc, char** argv) {
    SetConsoleOutputCP(CP_UTF8);
    SetProcessDPIAware();

    bool demoMode = false;
    std::string demoDir;
    std::string smokeFile;

    if (argc >= 2) {
        const std::string command = argv[1];
        if (command == "--help" || command == "-h") {
            printUsage();
            return 0;
        } else if (command == "--demo") {
            demoMode = true;
            if (argc >= 3) demoDir = argv[2];
        } else if (command == "--smoke") {
            if (argc < 3) {
                std::cerr << "--smoke needs an output png path\n";
                return 2;
            }
            smokeFile = argv[2];
        } else {
            std::cerr << "Unknown option: " << command << "\n";
            printUsage();
            return 2;
        }
    }

    auto statePtr = std::make_unique<AppState>();
    AppState& state = *statePtr;
    g_app = &state;

    if (!initScene(state)) {
        std::cerr << "Failed to initialize scene\n";
        return 1;
    }
    state.showOverlay = true;

    if (demoMode) {
        fs::path outDir;
        if (demoDir.empty()) {
            outDir = state.root / "screenshots";
        } else {
            outDir = fs::path(demoDir);
            if (outDir.is_relative()) outDir = state.root / outDir;
        }
        return runDemo(state, outDir);
    }

    if (!smokeFile.empty()) {
        fs::path path = fs::path(smokeFile);
        if (path.is_relative()) path = state.root / path;
        state.smokePath = path;
        logInfo("[smoke] will save after 1.2 s: " + path.filename().string());
    }

    logInfo("[main] controls:");
    printUsage();

    // 先渲染一次，避免窗口第一次 WM_PAINT 时还是空帧。
    renderFinalFrame(state);

    return runWindow(state);
}
