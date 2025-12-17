cmake_minimum_required(VERSION 3.20)

# vcpkg toolchain – must be set before project()
set(CMAKE_TOOLCHAIN_FILE
    "${CMAKE_SOURCE_DIR}/vcpkg/scripts/buildsystems/vcpkg.cmake"
    CACHE STRING "Vcpkg toolchain"
)

project(ARAP-Visualizer LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Source / header collection
file(GLOB_RECURSE SRC_FILES CONFIGURE_DEPENDS src/*.cpp)
file(GLOB_RECURSE HEADER_FILES CONFIGURE_DEPENDS include/*.h include/*.hpp)

# If you want to be explicit, you can still list important sources here,
# but it’s not required if GLOBs already find everything.
add_executable(${PROJECT_NAME}
    ${SRC_FILES}
    ${HEADER_FILES}
    # Optional explicit list (can be removed if redundant):
    src/Application.cpp
    src/BaseModel.cpp
    src/Camera.cpp
    src/Vector.cpp
    src/Matrix.cpp
    src/GameObject.cpp
    src/Model.cpp
    src/AABB.cpp
    src/Texture.cpp
    src/IndexBuffer.cpp
    src/VertexBuffer.cpp
    src/Color.cpp
        src/Shaders/PhongShader.cpp
        src/Shaders/BaseShader.cpp
    src/RGBImage.cpp
    src/LinePlaneModel.cpp
        src/UIManager.cpp
        src/UIManager.h
        src/Shaders/ConstantShader.cpp
        src/Shaders/ConstantShader.h
        src/Shaders/pointShader.cpp
        src/Shaders/PointShader.h
)

# dependencies (vcpkg)
find_package(glfw3 CONFIG REQUIRED)
find_package(imgui CONFIG REQUIRED)
find_package(assimp CONFIG REQUIRED)
find_package(GLEW CONFIG REQUIRED)
find_package(freeimage CONFIG REQUIRED)

target_link_libraries(${PROJECT_NAME}
    PRIVATE
    glfw
    imgui::imgui
    assimp::assimp
    GLEW::GLEW
    freeimage::FreeImage          # if this fails, try FreeImage::FreeImage
)

# include dirs for your headers + vcpkg-installed headers (e.g. stb)
target_include_directories(${PROJECT_NAME}
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${VCPKG_INSTALLED_DIR}/${VCPKG_TARGET_TRIPLET}/include
)

if (WIN32)
    target_compile_definitions(${PROJECT_NAME} PRIVATE _CRT_SECURE_NO_WARNINGS)
endif()

if(UNIX AND NOT APPLE)
    target_link_libraries(${PROJECT_NAME} PRIVATE GL X11 pthread dl)
endif()

message(STATUS "Configured for ${CMAKE_SYSTEM_NAME}")
# filepath: c:/Users/nikol/Downloads/Lectures/Exercises/ARAP_Visualizer/CMakeLists.txt
