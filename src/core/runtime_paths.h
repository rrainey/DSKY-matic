#pragma once

#include <filesystem>
#include <string>

#ifdef _WIN32
#  ifndef WIN32_LEAN_AND_MEAN
#    define WIN32_LEAN_AND_MEAN
#  endif
#  ifndef NOMINMAX
#    define NOMINMAX
#  endif
#  include <windows.h>
#else
#  include <limits.h>
#  include <unistd.h>
#endif

namespace dskymatic {

// Returns the directory containing the running executable (resolving symlinks
// on Linux so e.g. ~/.local/bin/dskymatic-studio -> ~/.local/opt/.../dskymatic-studio
// resolves to the package root).  Returns empty path on failure.
inline std::filesystem::path executable_dir() {
    std::error_code ec;
#ifdef _WIN32
    wchar_t buf[32768];
    DWORD n = GetModuleFileNameW(nullptr, buf, static_cast<DWORD>(sizeof(buf) / sizeof(buf[0])));
    if (n > 0 && n < sizeof(buf) / sizeof(buf[0])) {
        std::filesystem::path p(buf);
        std::filesystem::path canon = std::filesystem::weakly_canonical(p, ec);
        return (ec ? p : canon).parent_path();
    }
    return {};
#else
    char buf[PATH_MAX];
    ssize_t n = ::readlink("/proc/self/exe", buf, sizeof(buf) - 1);
    if (n > 0) {
        buf[n] = '\0';
        std::filesystem::path p(buf);
        std::filesystem::path canon = std::filesystem::weakly_canonical(p, ec);
        return (ec ? p : canon).parent_path();
    }
    return {};
#endif
}

// Locate the runtime data/ directory containing Colossus249.bin.
// Checks CWD first (preserving the traditional `cd data && ../build/dskymatic-studio`
// developer workflow), then `<exe_dir>/data` (packaged release layout),
// `./data` (running from repo root), and `<exe_dir>/../data` (running from build/).
inline std::filesystem::path find_runtime_data_dir() {
    std::error_code ec;
    if (std::filesystem::exists("Colossus249.bin", ec)) {
        return std::filesystem::current_path(ec);
    }
    const std::filesystem::path exe_dir = executable_dir();
    if (!exe_dir.empty()) {
        if (std::filesystem::exists(exe_dir / "data" / "Colossus249.bin", ec)) {
            return exe_dir / "data";
        }
        if (std::filesystem::exists(exe_dir.parent_path() / "data" / "Colossus249.bin", ec)) {
            return exe_dir.parent_path() / "data";
        }
    }
    if (std::filesystem::exists(std::filesystem::path("data") / "Colossus249.bin", ec)) {
        return std::filesystem::current_path(ec) / "data";
    }
    return {};
}

// Locate a file inside the runtime audio/ directory.
// Checks `<exe_dir>/audio/<name>`, `../audio/<name>` (when CWD is data/),
// `audio/<name>`, and finally the compile-time fallback directory.
inline std::filesystem::path find_audio_file(const std::string &filename,
                                             const std::string &fallback_dir = {}) {
    std::error_code ec;
    const std::filesystem::path exe_dir = executable_dir();
    if (!exe_dir.empty()) {
        std::filesystem::path p = exe_dir / "audio" / filename;
        if (std::filesystem::exists(p, ec)) return p;
    }
    {
        std::filesystem::path p = std::filesystem::path("..") / "audio" / filename;
        if (std::filesystem::exists(p, ec)) return p;
    }
    {
        std::filesystem::path p = std::filesystem::path("audio") / filename;
        if (std::filesystem::exists(p, ec)) return p;
    }
    if (!fallback_dir.empty()) {
        std::filesystem::path p = std::filesystem::path(fallback_dir) / filename;
        if (std::filesystem::exists(p, ec)) return p;
    }
    return {};
}

}  // namespace dskymatic
