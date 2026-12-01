#pragma once

#include <string>

// Directory that holds the bundled assets (meshes, icons, shaders), with a trailing '/'.
// Resolved once, first match wins:
//   1. the ARAP_ASSET_DIR environment variable
//   2. the source tree's assets/ folder (baked in by CMake as ARAP_ASSET_DIR_DEFAULT)
//   3. assets/ next to the executable, or one or two levels above it
//   4. ../assets/ or assets/ relative to the working directory
const std::string& assetDir();

// assetDir() + relativePath
std::string assetPath(const std::string& relativePath);
