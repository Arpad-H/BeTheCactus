cmake_minimum_required(VERSION 3.20)

# All dependencies come from the vcpkg submodule (manifest mode, see vcpkg.json).
set(CMAKE_TOOLCHAIN_FILE
    "${CMAKE_SOURCE_DIR}/vcpkg/scripts/buildsystems/vcpkg.cmake"
    CACHE STRING "Vcpkg toolchain"
)

# Single-config generators (Makefiles, Ninja) compile without optimization when no build type
# is given, which makes the ARAP solvers 50-150x slower. Default to Release there.
# Multi-config generators (Visual Studio, Xcode) choose the configuration at build time:
# use `cmake --build <dir> --config Release`.
get_property(ARAP_IS_MULTI_CONFIG GLOBAL PROPERTY GENERATOR_IS_MULTI_CONFIG)
if(NOT ARAP_IS_MULTI_CONFIG AND NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type (Debug, Release, RelWithDebInfo, MinSizeRel)" FORCE)
    message(STATUS "CMAKE_BUILD_TYPE not set, defaulting to Release")
endif()

project(ARAP-Visualizer LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(ARAP_SOURCES
    src/AABB.cpp
    src/AEARAPModel.cpp
    src/ARAPModel.cpp
    src/Application.cpp
    src/AssetPath.cpp
    src/Bench.cpp
    src/BaseModel.cpp
    src/Bvh.cpp
    src/Camera.cpp
    src/Color.cpp
    src/DeformableModel.cpp
    src/EigenARAPModel.cpp
    src/GameOverlay.cpp
    src/GameRun.cpp
    src/GameScene.cpp
    src/ImageFile.cpp
    src/IndexBuffer.cpp
    src/LBSModel.cpp
    src/Matrix.cpp
    src/MeshTools.cpp
    src/Metrics.cpp
    src/MocapBinding.cpp
    src/MocapDriver.cpp
    src/MocopiClip.cpp
    src/MocopiPacket.cpp
    src/MocopiReceiver.cpp
    src/MocopiTools.cpp
    src/Model.cpp
    src/ModelFactory.cpp
    src/OffscreenTarget.cpp
    src/Playback.cpp
    src/Pose.cpp
    src/RGBImage.cpp
    src/SRARAPDeformer.cpp
    src/SessionLog.cpp
    src/Silhouette.cpp
    src/StbImage.cpp
    src/Study.cpp
    src/Texture.cpp
    src/TransformGizmo.cpp
    src/UIManager.cpp
    src/Vector.cpp
    src/VertexBuffer.cpp
    src/WallGame.cpp
    src/WallLevel.cpp
    src/main.cpp
    src/Shaders/BaseShader.cpp
    src/Shaders/ConstantShader.cpp
    src/Shaders/GameShader.cpp
    src/Shaders/PhongShader.cpp
    src/Shaders/PointShader.cpp
)

set(ARAP_HEADERS
    src/AABB.h
    src/AEARAPModel.h
    src/ARAPModel.h
    src/Application.h
    src/AssetPath.h
    src/Bench.h
    src/BlendWeights.h
    src/BaseModel.h
    src/Bvh.h
    src/Camera.h
    src/Color.h
    src/DeformableModel.h
    src/EigenARAPModel.h
    src/GameOverlay.h
    src/GameRun.h
    src/GameScene.h
    src/ImageFile.h
    src/IndexBuffer.h
    src/LBSModel.h
    src/Matrix.h
    src/MeshTools.h
    src/Metrics.h
    src/MocapBinding.h
    src/MocapDriver.h
    src/MocopiClip.h
    src/MocopiPacket.h
    src/MocopiReceiver.h
    src/MocopiTools.h
    src/Model.h
    src/ModelFactory.h
    src/OffscreenTarget.h
    src/Playback.h
    src/Pose.h
    src/RGBImage.h
    src/Ray.h
    src/SRARAPDeformer.h
    src/SessionLog.h
    src/SharedEnums.h
    src/Silhouette.h
    src/Study.h
    src/Texture.h
    src/TransformGizmo.h
    src/UIManager.h
    src/Vector.h
    src/VertexBuffer.h
    src/WallGame.h
    src/WallLevel.h
    src/Shaders/BaseShader.h
    src/Shaders/ConstantShader.h
    src/Shaders/GameShader.h
    src/Shaders/PhongShader.h
    src/Shaders/PointShader.h
)

add_executable(${PROJECT_NAME} ${ARAP_SOURCES} ${ARAP_HEADERS})

# Default asset location, so the program finds assets/ from any working directory.
# Override at runtime with the ARAP_ASSET_DIR environment variable (see src/AssetPath.h).
target_compile_definitions(${PROJECT_NAME} PRIVATE ARAP_ASSET_DIR_DEFAULT="${CMAKE_CURRENT_SOURCE_DIR}/assets/")

# dependencies (vcpkg)
find_package(glfw3 CONFIG REQUIRED)
find_package(imgui CONFIG REQUIRED)
find_package(assimp CONFIG REQUIRED)
find_package(GLEW CONFIG REQUIRED)
find_package(Stb REQUIRED)
find_package(Eigen3 CONFIG REQUIRED)
find_package(libigl CONFIG REQUIRED)

target_link_libraries(${PROJECT_NAME}
    PRIVATE
    glfw
    imgui::imgui
    assimp::assimp
    GLEW::GLEW
    igl::igl_core
    Eigen3::Eigen
)
# stb is header-only (stb_image loads the UI icons and material textures, see src/StbImage.cpp)
target_include_directories(${PROJECT_NAME} PRIVATE ${Stb_INCLUDE_DIR})

# The ARAP local steps (per-vertex / per-triangle rotation fitting) run in parallel with OpenMP
# when the compiler supports it (MSVC: /openmp, GCC: -fopenmp). Without it they run serially.
find_package(OpenMP)
if(OpenMP_CXX_FOUND)
    target_link_libraries(${PROJECT_NAME} PRIVATE OpenMP::OpenMP_CXX)
endif()

if (WIN32)
    target_compile_definitions(${PROJECT_NAME} PRIVATE _CRT_SECURE_NO_WARNINGS)
    target_link_libraries(${PROJECT_NAME} PRIVATE ws2_32)  # mocopi's UDP stream (src/MocopiReceiver.cpp)
endif()

if(UNIX AND NOT APPLE)
    target_link_libraries(${PROJECT_NAME} PRIVATE GL X11 pthread dl)
endif()

message(STATUS "Configured for ${CMAKE_SYSTEM_NAME}")
