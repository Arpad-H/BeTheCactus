#pragma once

#include <memory>
#include <string>

#include "DeformableModel.h"

// Creates a deformer by its command-line name: the ARAP variants "arap" (libigl reference), "eigen",
// "ae" and "sr", or "lbs" (linear blend skinning). The mesh keeps its file coordinates. Unknown names
// fall back to "arap" with a message. Throws if the mesh cannot be loaded.
std::unique_ptr<DeformableModel> CreateModel(const std::string& type, const char* path);

// Whether CreateModel() knows this name.
bool IsModelType(const std::string& type);

// The same without the constructors' console output (benchmark and playback reports).
std::unique_ptr<DeformableModel> CreateModelQuietly(const std::string& type, const std::string& path);

// A mesh named on the command line: the path itself if that file exists, otherwise the file of that
// name in the assets folder.
std::string ResolveMeshPath(const std::string& nameOrPath);
