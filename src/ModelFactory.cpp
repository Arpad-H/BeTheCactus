#include "ModelFactory.h"

#include <iostream>

#include "AEARAPModel.h"
#include "ARAPModel.h"
#include "EigenARAPModel.h"
#include "SRARAPDeformer.h"

std::unique_ptr<DeformableModel> CreateModel(const std::string& type, const char* path) {
    if (type == "arap")   return std::make_unique<ARAPModel>(path, false, Vector(1, 1, 1));
    if (type == "eigen")  return std::make_unique<EigenARAPModel>(path, false, Vector(1, 1, 1));
    if (type == "ae")     return std::make_unique<AEARAPModel>(path, false, Vector(1, 1, 1));
    if (type == "sr")     return std::make_unique<SRARAPDeformer>(path, false, Vector(1, 1, 1));

    std::cout << "Unknown model type: " << type << ". Defaulting to ARAP." << std::endl;
    return std::make_unique<ARAPModel>(path, false, Vector(1, 1, 1));
}
