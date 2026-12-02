// The one translation unit that compiles stb_image's implementation (used by Texture::load).
#define STBI_WINDOWS_UTF8  // stbi_load takes UTF-8 paths on Windows too (see AssetPath.h)
#define STB_IMAGE_IMPLEMENTATION
#include <stb_image.h>
