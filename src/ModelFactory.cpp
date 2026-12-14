#include "ModelFactory.h"

#include <filesystem>
#include <iostream>
#include <streambuf>
#include <system_error>

#include "AEARAPModel.h"
#include "ARAPModel.h"
#include "EigenARAPModel.h"
#include "LBSModel.h"
#include "SRARAPDeformer.h"
#include "AssetPath.h"

std::unique_ptr<DeformableModel> CreateModel(const std::string& type, const char* path) {
    if (type == "arap")   return std::make_unique<ARAPModel>(path, false, Vector(1, 1, 1));
    if (type == "eigen")  return std::make_unique<EigenARAPModel>(path, false, Vector(1, 1, 1));
    if (type == "ae")     return std::make_unique<AEARAPModel>(path, false, Vector(1, 1, 1));
    if (type == "sr")     return std::make_unique<SRARAPDeformer>(path, false, Vector(1, 1, 1));
    if (type == "lbs")    return std::make_unique<LBSModel>(path, false, Vector(1, 1, 1));

    std::cout << "Unknown model type: " << type << ". Defaulting to ARAP." << std::endl;
    return std::make_unique<ARAPModel>(path, false, Vector(1, 1, 1));
}

bool IsModelType(const std::string& type) {
    return type == "arap" || type == "eigen" || type == "ae" || type == "sr" || type == "lbs";
}

namespace {

// Silences std::cout while it exists.
class QuietCout {
public:
    QuietCout() : m_Old(std::cout.rdbuf(nullptr)) {}
    ~QuietCout() {
        std::cout.rdbuf(m_Old);
        std::cout.clear();
    }
    QuietCout(const QuietCout&) = delete;
    QuietCout& operator=(const QuietCout&) = delete;

private:
    std::streambuf* m_Old;
};

}  // namespace

std::unique_ptr<DeformableModel> CreateModelQuietly(const std::string& type, const std::string& path) {
    QuietCout quiet;
    return CreateModel(type, path.c_str());
}

std::string ResolveMeshPath(const std::string& nameOrPath) {
    std::error_code ec;
    if (std::filesystem::is_regular_file(utf8ToPath(nameOrPath), ec)) return nameOrPath;
    return assetPath(nameOrPath);
}
