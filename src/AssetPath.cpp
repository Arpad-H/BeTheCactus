#include "AssetPath.h"

#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <system_error>
#include <vector>

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <shellapi.h>
#elif defined(__APPLE__)
#include <cstdint>
#include <mach-o/dyld.h>
#endif

namespace fs = std::filesystem;

namespace {

fs::path executableDir() {
#if defined(_WIN32)
    std::vector<wchar_t> buf(MAX_PATH);
    for (;;) {
        DWORD n = GetModuleFileNameW(nullptr, buf.data(), static_cast<DWORD>(buf.size()));
        if (n == 0) return {};
        if (n < buf.size()) return fs::path(std::wstring(buf.data(), n)).parent_path();
        buf.resize(buf.size() * 2);
    }
#elif defined(__APPLE__)
    uint32_t size = 0;
    _NSGetExecutablePath(nullptr, &size);
    std::vector<char> buf(size + 1, '\0');
    if (_NSGetExecutablePath(buf.data(), &size) != 0) return {};
    return fs::path(buf.data()).parent_path();
#else
    std::error_code ec;
    fs::path exe = fs::read_symlink("/proc/self/exe", ec);
    return ec ? fs::path() : exe.parent_path();
#endif
}

// The default model doubles as a marker that a directory really holds the assets.
bool looksLikeAssetDir(const fs::path& dir) {
    std::error_code ec;
    return !dir.empty() && fs::is_regular_file(dir / "cactus.obj", ec);
}

std::string resolveAssetDir() {
    std::vector<fs::path> candidates;
#if defined(_WIN32)
    if (const wchar_t* env = _wgetenv(L"ARAP_ASSET_DIR"); env && *env) candidates.emplace_back(env);
#else
    if (const char* env = std::getenv("ARAP_ASSET_DIR"); env && *env) candidates.emplace_back(env);
#endif
#ifdef ARAP_ASSET_DIR_DEFAULT
    candidates.emplace_back(ARAP_ASSET_DIR_DEFAULT);
#endif
    if (fs::path exe = executableDir(); !exe.empty()) {
        candidates.push_back(exe / "assets");
        candidates.push_back(exe.parent_path() / "assets");
        candidates.push_back(exe.parent_path().parent_path() / "assets");
    }
    candidates.emplace_back("../assets");
    candidates.emplace_back("assets");

    for (const fs::path& c : candidates) {
        if (looksLikeAssetDir(c)) {
            std::string dir = pathToUtf8(c.lexically_normal());
            if (dir.empty() || dir.back() != '/') dir += '/';
            return dir;
        }
    }
    std::cerr << "Warning: asset directory not found; set ARAP_ASSET_DIR to the project's assets/ folder.\n";
    return "../assets/";
}

}  // namespace

const std::string& assetDir() {
    static const std::string dir = resolveAssetDir();
    return dir;
}

std::string assetPath(const std::string& relativePath) {
    return assetDir() + relativePath;
}

std::filesystem::path utf8ToPath(const std::string& utf8) {
    return fs::path(std::u8string(utf8.begin(), utf8.end()));
}

std::string pathToUtf8(const std::filesystem::path& path) {
    const std::u8string utf8 = path.generic_u8string();
    return std::string(utf8.begin(), utf8.end());
}

std::string fileStem(const std::string& utf8Path) { return pathToUtf8(utf8ToPath(utf8Path).stem()); }

std::vector<std::string> utf8Arguments(int argc, char** argv) {
    std::vector<std::string> args(argv, argv + argc);
#if defined(_WIN32)
    int count = 0;
    LPWSTR* wide = CommandLineToArgvW(GetCommandLineW(), &count);
    if (!wide) return args;
    if (count == argc) {
        for (int i = 0; i < count; ++i) {
            const int bytes = WideCharToMultiByte(CP_UTF8, 0, wide[i], -1, nullptr, 0, nullptr, nullptr);
            if (bytes <= 0) continue;
            std::string utf8(static_cast<std::size_t>(bytes), '\0');
            WideCharToMultiByte(CP_UTF8, 0, wide[i], -1, utf8.data(), bytes, nullptr, nullptr);
            utf8.resize(static_cast<std::size_t>(bytes) - 1);  // drop the terminating zero
            args[i] = std::move(utf8);
        }
    }
    LocalFree(wide);
#endif
    return args;
}
