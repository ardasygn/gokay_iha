#include "gokay/preinit.hpp"

#include <iostream>
#include <string_view>

int main(int argc, char** argv) {
    std::string_view shm_prefix = "gokay_";
    std::string_view run_dir = "/run/gokay";

    for (int i = 1; i < argc; ++i) {
        const std::string_view arg(argv[i]);
        if (arg == "--shm-prefix" && (i + 1) < argc) {
            shm_prefix = argv[++i];
        } else if (arg == "--run-dir" && (i + 1) < argc) {
            run_dir = argv[++i];
        } else if (arg == "--help" || arg == "-h") {
            std::cout << "Usage: gokay_preinit [--shm-prefix PREFIX] [--run-dir DIR]\n";
            return 0;
        }
    }

    const gokay::PreinitReport report = gokay::cleanup_ipc_artifacts(shm_prefix, run_dir);
    std::cout << "gokay_preinit: shm_removed=" << report.shm_removed
              << " sock_removed=" << report.sock_removed
              << " run_dir_ready=" << (report.run_dir_ready ? 1 : 0) << "\n";

    if (!report.run_dir_ready) {
        std::cerr << "gokay_preinit: failed to prepare run_dir '" << run_dir
                  << "' errno=" << report.last_errno << "\n";
        return 1;
    }
    return 0;
}
