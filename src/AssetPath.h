#pragma once

#include <filesystem>
#include <string>
#include <vector>

// Directory that holds the bundled assets (meshes, icons, shaders), with a trailing '/'.
// Resolved once, first match wins:
//   1. the ARAP_ASSET_DIR environment variable
//   2. the source tree's assets/ folder (baked in by CMake as ARAP_ASSET_DIR_DEFAULT)
//   3. assets/ next to the executable, or one or two levels above it
//   4. ../assets/ or assets/ relative to the working directory
// The path is UTF-8 on every platform: that is what assimp, stb_image and ImGui expect.
const std::string& assetDir();

// assetDir() + relativePath
std::string assetPath(const std::string& relativePath);

// Conversions between UTF-8 strings and filesystem paths. (path(std::string) and path::string()
// would use the ANSI code page on Windows, which breaks for folders with non-ASCII names.)
std::filesystem::path utf8ToPath(const std::string& utf8);
std::string pathToUtf8(const std::filesystem::path& path);
std::string fileStem(const std::string& utf8Path);  // the file's name without its folder and its ending

// The command-line arguments as UTF-8. On Windows argv uses the ANSI code page, which cannot hold
// every file name; this reads the wide command line instead. Elsewhere it returns argv unchanged.
std::vector<std::string> utf8Arguments(int argc, char** argv);
