#include "libslic3r/Model.hpp"
#include "libslic3r/Preset.hpp"
#include "libslic3r/Format/bbs_3mf.hpp"

#include <boost/filesystem.hpp>
#include <boost/filesystem/fstream.hpp>
#include <cstddef>
#include <cstdint>
#include <stdexcept>

namespace fs = boost::filesystem;

namespace {
// The loader takes a filename and stages project data beside its backup.
struct Workspace {
    fs::path dir = fs::temp_directory_path() / fs::unique_path("slicer-%%%%-%%%%-%%%%-%%%%");

    Workspace() {
        if (!fs::create_directory(dir))
            throw std::runtime_error("Cannot create the 3MF fuzz directory");
    }
    ~Workspace() {
        boost::system::error_code error;
        fs::remove_all(dir, error);
    }
};
} // namespace

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size) {
    using namespace Slic3r;
    Workspace work;
    const auto file = work.dir / "input.3mf";
    Model model;
    model.set_backup_path("detach");
    model.set_backup_path(work.dir.string());
    DynamicPrintConfig config;
    config.apply(FullPrintConfig::defaults(), true);
    ConfigSubstitutionContext substitutions(ForwardCompatibilitySubstitutionRule::Enable);
    PlateDataPtrs plates;
    std::vector<Preset*> presets;
    bool is_bbl = false;
    Semver version;
    const auto strategy = LoadStrategy::LoadModel | LoadStrategy::LoadConfig | LoadStrategy::AddDefaultInstances;
    try {
        fs::ofstream stream(file, std::ios::binary);
        stream.exceptions(std::ios::failbit | std::ios::badbit);
        stream.write(reinterpret_cast<const char*>(data), size);
        stream.close();

        // Same signatures and load strategy as cli_check_downward.cpp.
#if defined(ENGINE_ORCA) && !defined(ENGINE_SNAPMAKER)
        bool is_orca = false;
        load_bbs_3mf(file.string().c_str(), &config, &substitutions, &model, &plates, &presets,
                     &is_bbl, &is_orca, &version, nullptr, strategy, nullptr, 0);
#else
        load_bbs_3mf(file.string().c_str(), &config, &substitutions, &model, &plates, &presets,
                     &is_bbl, &version, nullptr, strategy, nullptr, 0);
#endif
    } catch (const std::exception&) {
        // Staging failures and invalid archives may both throw.
    }
    release_PlateData_list(plates);
    for (auto* preset : presets)
        delete preset;
    model.set_backup_path("detach");
    return 0;
}
