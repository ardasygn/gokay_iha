#pragma once

#include <cerrno>
#include <cstddef>
#include <filesystem>
#include <string>
#include <string_view>

#ifdef __unix__
#include <dirent.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#endif

namespace gokay {

struct PreinitReport {
    std::size_t shm_removed = 0U;
    std::size_t sock_removed = 0U;
    bool run_dir_ready = false;
    int last_errno = 0;
};

/// Clean up stale POSIX SHM segments matching `/dev/shm/<shm_prefix>*` and
/// Unix domain sockets `<run_dir>/*.sock`, and ensure `<run_dir>` exists with
/// mode 0750 (docs/IPC_CONTRACT.md §5.3).
inline PreinitReport cleanup_ipc_artifacts(std::string_view shm_prefix = "gokay_",
                                           std::string_view run_dir = "/run/gokay") {
    PreinitReport report{};
#ifdef __unix__
    // 1. Clean stale /dev/shm/<shm_prefix>* entries
    if (!shm_prefix.empty()) {
        std::string clean_prefix(shm_prefix);
        while (!clean_prefix.empty() && clean_prefix.front() == '/') {
            clean_prefix.erase(clean_prefix.begin());
        }
        if (!clean_prefix.empty()) {
            DIR* dir = ::opendir("/dev/shm");
            if (dir != nullptr) {
                struct dirent* ent = nullptr;
                while ((ent = ::readdir(dir)) != nullptr) {
                    const std::string_view name(ent->d_name);
                    if (name == "." || name == "..") {
                        continue;
                    }
                    if (name.rfind(clean_prefix, 0U) == 0U) {
                        const std::string shm_name = "/" + std::string(name);
                        if (::shm_unlink(shm_name.c_str()) == 0) {
                            ++report.shm_removed;
                        } else {
                            const std::string full_path = "/dev/shm/" + std::string(name);
                            if (::unlink(full_path.c_str()) == 0) {
                                ++report.shm_removed;
                            }
                        }
                    }
                }
                ::closedir(dir);
            } else {
                report.last_errno = errno;
            }
        }
    }

    // 2. Ensure <run_dir> exists with 0750 permissions and clean *.sock
    if (!run_dir.empty()) {
        std::error_code ec;
        const std::filesystem::path dir_path(run_dir);
        std::filesystem::create_directories(dir_path, ec);
        if (!ec) {
            (void)::chmod(dir_path.c_str(), 0750);
            report.run_dir_ready = true;
            for (const auto& entry : std::filesystem::directory_iterator(dir_path, ec)) {
                if (ec) {
                    break;
                }
                if (entry.path().extension() == ".sock") {
                    if (std::filesystem::remove(entry.path(), ec) && !ec) {
                        ++report.sock_removed;
                    }
                }
            }
        } else {
            report.run_dir_ready = false;
            report.last_errno = ec.value();
        }
    }
#else
    (void)shm_prefix;
    (void)run_dir;
#endif
    return report;
}

}  // namespace gokay
