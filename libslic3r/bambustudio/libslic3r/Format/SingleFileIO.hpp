#pragma once

#include <assimp/DefaultIOSystem.h>
#include <filesystem>
#include <string>
#include <string_view>

namespace slicer_cli {

// Resolve the command-line argument once. Only the exact name passed to
// ReadFile is valid afterwards, including for existence and equality checks.
class SingleFileIO final : public Assimp::IOSystem {
public:
    explicit SingleFileIO(const std::string& input) : name_(input) {
        std::error_code error;
        auto file = std::filesystem::canonical(std::filesystem::u8path(input), error);
        if (!error && std::filesystem::is_regular_file(file, error))
            path_ = file.u8string();
    }

    const std::string& path() const { return path_; }
    bool Exists(const char* file) const override { return matches(file) && io_.Exists(path_.c_str()); }
    char getOsSeparator() const override { return io_.getOsSeparator(); }
    bool ComparePaths(const char* a, const char* b) const override { return matches(a) && matches(b); }

    Assimp::IOStream* Open(const char* file, const char* mode = "rb") override {
        if (!matches(file) || !mode)
            return nullptr;
        const std::string_view access(mode);
        if (access != "r" && access != "rb" && access != "rt")
            return nullptr;
        return io_.Open(path_.c_str(), mode);
    }

    void Close(Assimp::IOStream* stream) override { io_.Close(stream); }
    bool PushDirectory(const std::string&) override { return false; }
    bool CreateDirectory(const std::string&) override { return false; }
    bool ChangeDirectory(const std::string&) override { return false; }
    bool DeleteFile(const std::string&) override { return false; }

private:
    bool matches(const char* file) const { return file && !path_.empty() && name_ == file; }

    std::string name_;
    std::string path_;
    Assimp::DefaultIOSystem io_;
};

} // namespace slicer_cli
