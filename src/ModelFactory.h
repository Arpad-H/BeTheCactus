#pragma once

#include <memory>
#include <string>

#include "DeformableModel.h"

// Creates an ARAP variant by its command-line name: "arap" (libigl reference), "eigen", "ae" or
// "sr", for the evaluation and the benchmark. The mesh keeps its file coordinates. Unknown names
// fall back to "arap" with a message. Throws if the mesh cannot be loaded.
std::unique_ptr<DeformableModel> CreateModel(const std::string& type, const char* path);
