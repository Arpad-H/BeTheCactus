#include "ImageFile.h"

// The one translation unit that compiles stb_image_write's implementation.
#define STBIW_WINDOWS_UTF8  // UTF-8 paths on Windows too (see AssetPath.h)
#define STB_IMAGE_WRITE_IMPLEMENTATION
#include <stb_image_write.h>

bool writePng(const std::string& utf8Path, int width, int height, const std::vector<uint8_t>& rgb) {
    if (width <= 0 || height <= 0 || rgb.size() != static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 3) return false;
    return stbi_write_png(utf8Path.c_str(), width, height, 3, rgb.data(), width * 3) != 0;
}
