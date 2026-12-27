#include "libslic3r/Format/SingleFileIO.hpp"
#include <assimp/IOStream.hpp>
#include <fstream>
#include <iostream>

int main() {
    namespace fs = std::filesystem;
    // Run from the build directory with disposable fixtures.
    std::ofstream("input.txt") << "input";
    std::ofstream("other.txt") << "other";
    fs::create_directories("subdir");
    slicer_cli::SingleFileIO input("input.txt");
    const auto file = fs::canonical("input.txt");
    const auto name = file.u8string();
    if (!input.Exists(name.c_str()) || !input.ComparePaths(name.c_str(), name.c_str()))
        return 1;
    auto* stream = input.Open(name.c_str(), "rb");
    if (!stream)
        return 1;
    char byte;
    const bool read = stream->Read(&byte, 1, 1) == 1;
    input.Close(stream);
    if (!read)
        return 1;

    const auto other = fs::canonical("other.txt");
    for (const auto& path : {other, file.filename(), other.filename(),
                             file.parent_path() / "subdir" / ".." / file.filename(),
                             file.parent_path() / "." / file.filename()}) {
        const auto denied = path.u8string();
        if (input.Exists(denied.c_str()) || input.Open(denied.c_str()) ||
            input.ComparePaths(name.c_str(), denied.c_str())) {
            std::cerr << "Expected a refusal for " << denied << '\n';
            return 1;
        }
    }
    for (const auto* mode : {"r+", "rb+", "w", "a"})
        if (input.Open(name.c_str(), mode))
            return 1;
    if (input.PushDirectory("subdir") || input.CreateDirectory("newdir") ||
        input.ChangeDirectory("subdir") || input.DeleteFile(name))
        return 1;
    return 0;
}
