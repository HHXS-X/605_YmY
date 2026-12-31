// 模块 B 的非内联实现：纹理解码、截图导出、stb 实现。
// 负责人：缪信宇

#include "B_.hpp"

#include <filesystem>
#include <fstream>
#include <vector>

#define STB_IMAGE_IMPLEMENTATION
#include "stb_image.h"

#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "stb_image_write.h"

namespace b {
namespace {

float srgbToLinearFloat(float c) {
    if (c <= 0.04045f) return c / 12.92f;
    return std::pow((c + 0.055f) / 1.055f, 2.4f);
}

float srgbLut[256];
bool lutInitialized = false;

void initLut() {
    if (lutInitialized) return;
    for (int i = 0; i < 256; ++i) {
        srgbLut[i] = srgbToLinearFloat(static_cast<float>(i) / 255.0f);
    }
    lutInitialized = true;
}

} // namespace

bool Texture2D::loadFromMemory(const unsigned char* data, int byteCount, bool srgb) {
    if (data == nullptr || byteCount <= 0) return false;

    int w = 0, h = 0, channels = 0;
    stbi_uc* decoded = stbi_load_from_memory(data, byteCount, &w, &h, &channels, 3);
    if (decoded == nullptr || w <= 0 || h <= 0) return false;

    initLut();
    const std::size_t count = static_cast<std::size_t>(w) * h * 3u;
    std::vector<float> linear(count);
    for (std::size_t i = 0; i < count; ++i) {
        const float v = static_cast<float>(decoded[i]) / 255.0f;
        linear[i] = srgb ? srgbLut[decoded[i]] : v;
    }
    stbi_image_free(decoded);

    width_ = w;
    height_ = h;
    pixels_.swap(linear);
    return true;
}

bool Texture2D::load(const std::string& path, bool srgb) {
    std::ifstream file(std::filesystem::u8path(path), std::ios::binary);
    if (!file) return false;
    std::vector<unsigned char> bytes((std::istreambuf_iterator<char>(file)),
                                     std::istreambuf_iterator<char>());
    if (bytes.empty()) return false;
    return loadFromMemory(bytes.data(), static_cast<int>(bytes.size()), srgb);
}

bool Texture2D::loadWide(const std::wstring& path, bool srgb) {
    std::ifstream file(std::filesystem::path(path), std::ios::binary);
    if (!file) return false;
    std::vector<unsigned char> bytes((std::istreambuf_iterator<char>(file)),
                                     std::istreambuf_iterator<char>());
    if (bytes.empty()) return false;
    return loadFromMemory(bytes.data(), static_cast<int>(bytes.size()), srgb);
}

Texture2D Texture2D::makeChecker(int size, const m3d::Vec3& a, const m3d::Vec3& b, int cells) {
    Texture2D t;
    size = std::max(2, size);
    cells = std::max(1, cells);
    t.width_ = size;
    t.height_ = size;
    t.pixels_.resize(static_cast<std::size_t>(size) * size * 3u);
    for (int y = 0; y < size; ++y) {
        for (int x = 0; x < size; ++x) {
            const bool on = ((x * cells / size) + (y * cells / size)) % 2 == 0;
            const m3d::Vec3 c = on ? a : b;
            const std::size_t i = (static_cast<std::size_t>(y) * size + x) * 3u;
            t.pixels_[i] = c.x;
            t.pixels_[i + 1] = c.y;
            t.pixels_[i + 2] = c.z;
        }
    }
    return t;
}

namespace {
void pngWriteCallback(void* context, void* data, int size) {
    auto* out = static_cast<std::ofstream*>(context);
    if (out != nullptr && data != nullptr && size > 0) {
        out->write(static_cast<const char*>(data), size);
    }
}
} // namespace

bool savePngWide(const std::wstring& path, const FrameBuffer& fb) {
    if (fb.empty()) return false;

    std::vector<unsigned char> rgba(static_cast<std::size_t>(fb.width) * fb.height * 4u);
    for (std::size_t i = 0; i < fb.color.size(); ++i) {
        const uint32_t c = fb.color[i];
        rgba[i * 4u + 0u] = static_cast<unsigned char>((c >> 24) & 0xFFu);
        rgba[i * 4u + 1u] = static_cast<unsigned char>((c >> 16) & 0xFFu);
        rgba[i * 4u + 2u] = static_cast<unsigned char>((c >> 8) & 0xFFu);
        rgba[i * 4u + 3u] = static_cast<unsigned char>(c & 0xFFu);
    }

    std::ofstream file(std::filesystem::path(path), std::ios::binary);
    if (!file) return false;
    const int ok = stbi_write_png_to_func(pngWriteCallback, &file,
                                          fb.width, fb.height, 4,
                                          rgba.data(), fb.width * 4);
    file.close();
    return ok != 0;
}

} // namespace b
