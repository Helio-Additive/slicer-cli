#!/bin/bash
# Install system dependencies for slicer_cli
# These replace BambuStudio's bundled dep build system entirely.

set -e

GREEN='\033[0;32m'
RED='\033[0;31m'
BLUE='\033[0;34m'
NC='\033[0m'
run_as_root() {
    if [ "$(id -u)" -eq 0 ]; then
        "$@"
    elif command -v sudo &>/dev/null; then
        sudo "$@"
    else
        echo -e "${RED}  root privileges required (install sudo or run as root)${NC}"
        exit 1
    fi
}

# BambuStudio v02.09.01.70 uses CGAL v5.4's Polygon_mesh_processing API.
# CGAL 6 moved extract_boundary_cycles out of that namespace, so Bambu cannot
# compile against it. Homebrew no longer ships cgal@5; use the
# commit-pinned, Bambu-patched CGAL 5.4 source. The CMake compatibility
# header supplies the legacy Boost MPL include that this exact CGAL release
# formerly received transitively.
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CGAL5_VERSION='5.4'
CGAL5_COMMIT='c58ac97e93c838ebfb1e8adaf23ff4fd185dc8e4'
CGAL5_REPOSITORY='https://github.com/CGAL/cgal.git'
CGAL5_PATCH="$SCRIPT_DIR/references/BambuStudio/deps/CGAL/0001-clang19.patch"
CGAL5_PREFIX=''
# The CGAL release OrcaSlicer v2.5.2 pins: the same archive and hash as
# references/OrcaSlicer/deps/CGAL/CGAL.cmake at f92a7c0.
CGAL_ORCA_VERSION='6.2.1'
CGAL_ORCA_ARCHIVE_URL="https://github.com/CGAL/cgal/releases/download/v${CGAL_ORCA_VERSION}/CGAL-${CGAL_ORCA_VERSION}.zip"
CGAL_ORCA_ARCHIVE_SHA256='eebd737d9b7f0199647ba5c1f9f6c7a3d0651aacef9c2fd4dedc52da6c25edbe'
CGAL_ORCA_PREFIX=''
if [ "${ENGINE:-bambu}" != 'bambu' ]; then
    LIBNOISE_REPOSITORY='https://github.com/SoftFever/Orca-deps-libnoise.git'
    LIBNOISE_COMMIT='f25d5331570ae109f0e645cb729ecab155612714'
else
    LIBNOISE_REPOSITORY='https://github.com/bambulab/libnoise.git'
    LIBNOISE_COMMIT='7e7c98c06a67d5203dd780b45e9a25d3ec930fd8'
fi

install_cgal5() {
    local prefix="$1"
    local use_sudo="$2"
    local config="$prefix/lib/cmake/CGAL/CGALConfig.cmake"
    local marker="$prefix/.slicer-cli-cgal-5.4-complete"
    local patch_sha256
    if command -v sha256sum &>/dev/null; then
        patch_sha256="$(sha256sum "$CGAL5_PATCH" | awk '{print $1}')"
    else
        patch_sha256="$(shasum -a 256 "$CGAL5_PATCH" | awk '{print $1}')"
    fi

    if [ -r "$marker" ] \
       && grep -qx "version=${CGAL5_VERSION}" "$marker" \
       && grep -qx "source_commit=${CGAL5_COMMIT}" "$marker" \
       && grep -qx "patch_sha256=${patch_sha256}" "$marker" \
       && [ -f "$config" ] \
       && [ -f "$prefix/lib/cmake/CGAL/CGALConfigVersion.cmake" ] \
       && [ -f "$prefix/include/CGAL/version.h" ]; then
        echo "  ✓ CGAL ${CGAL5_VERSION} ($prefix)"
        return
    fi

    echo "  Installing CGAL ${CGAL5_VERSION} from pinned upstream commit ${CGAL5_COMMIT}..."
    if [ -e "$prefix" ]; then
        if [ "$use_sudo" = 'yes' ]; then
            run_as_root rm -rf "$prefix"
        else
            rm -rf "$prefix"
        fi
    fi
    local workdir
    workdir=$(mktemp -d)
    local source_dir="$workdir/cgal"
    git clone --depth=1 --branch "v${CGAL5_VERSION}" "$CGAL5_REPOSITORY" "$source_dir"
    local actual_commit
    actual_commit=$(git -C "$source_dir" rev-parse HEAD)
    if [ "$actual_commit" != "$CGAL5_COMMIT" ]; then
        echo -e "${RED}CGAL ${CGAL5_VERSION} commit mismatch${NC}"
        exit 1
    fi
    patch -d "$source_dir" -p1 < "$CGAL5_PATCH"
    cmake -S "$source_dir" -B "$workdir/build" \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX="$prefix" \
        -DCGAL_HEADER_ONLY=ON \
        -DCGAL_INSTALL_CMAKE_DIR=lib/cmake/CGAL \
        -DBUILD_TESTING=OFF \
        -DBUILD_DOC=OFF \
        -DCGAL_BUILD_THREE_DOC=OFF
    if [ "$use_sudo" = 'yes' ]; then
        run_as_root cmake --install "$workdir/build"
    else
        cmake --install "$workdir/build"
    fi
    if ! [ -f "$config" ] \
       || ! [ -f "$prefix/lib/cmake/CGAL/CGALConfigVersion.cmake" ] \
       || ! [ -f "$prefix/include/CGAL/version.h" ]; then
        echo -e "${RED}CGAL ${CGAL5_VERSION} installation is incomplete${NC}"
        exit 1
    fi
    local marker_tmp
    if [ "$use_sudo" = 'yes' ]; then
        marker_tmp=$(run_as_root mktemp "$prefix/.slicer-cli-cgal-5.4-complete.XXXXXX")
        {
            printf 'version=%s\n' "$CGAL5_VERSION"
            printf 'source_commit=%s\n' "$CGAL5_COMMIT"
            printf 'patch_sha256=%s\n' "$patch_sha256"
        } | run_as_root tee "$marker_tmp" >/dev/null
        run_as_root chmod 0644 "$marker_tmp"
        run_as_root mv "$marker_tmp" "$marker"
    else
        marker_tmp=$(mktemp "$prefix/.slicer-cli-cgal-5.4-complete.XXXXXX")
        {
            printf 'version=%s\n' "$CGAL5_VERSION"
            printf 'source_commit=%s\n' "$CGAL5_COMMIT"
            printf 'patch_sha256=%s\n' "$patch_sha256"
        } > "$marker_tmp"
        chmod 0644 "$marker_tmp"
        mv "$marker_tmp" "$marker"
    fi
    rm -rf "$workdir"
}

install_cgal_orca() {
    local prefix="$1"
    local use_sudo="$2"
    local marker="$prefix/.slicer-cli-cgal-${CGAL_ORCA_VERSION}-complete"

    if [ -r "$marker" ] \
       && grep -qx "version=${CGAL_ORCA_VERSION}" "$marker" \
       && [ -f "$prefix/lib/cmake/CGAL/CGALConfig.cmake" ] \
       && [ -f "$prefix/lib/cmake/CGAL/CGALConfigVersion.cmake" ] \
       && [ -f "$prefix/include/CGAL/version.h" ]; then
        echo "  ✓ CGAL ${CGAL_ORCA_VERSION} ($prefix)"
        return
    fi

    echo "  Installing CGAL ${CGAL_ORCA_VERSION} from pinned upstream release..."
    if [ -e "$prefix" ]; then
        if [ "$use_sudo" = 'yes' ]; then
            run_as_root rm -rf "$prefix"
        else
            rm -rf "$prefix"
        fi
    fi
    local workdir
    workdir=$(mktemp -d)
    local archive="$workdir/cgal-${CGAL_ORCA_VERSION}.zip"
    local source_dir="$workdir/CGAL-${CGAL_ORCA_VERSION}"
    curl -fsSL "$CGAL_ORCA_ARCHIVE_URL" -o "$archive"
    echo "$CGAL_ORCA_ARCHIVE_SHA256  $archive" | sha256sum -c -
    unzip -q "$archive" -d "$workdir"
    cmake -S "$source_dir" -B "$workdir/build" \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX="$prefix" \
        -DBUILD_TESTING=OFF \
        -DBUILD_DOC=OFF \
        -DCGAL_BUILD_THREE_DOC=OFF
    if [ "$use_sudo" = 'yes' ]; then
        run_as_root cmake --install "$workdir/build"
    else
        cmake --install "$workdir/build"
    fi
    if ! [ -f "$prefix/lib/cmake/CGAL/CGALConfig.cmake" ] \
       || ! [ -f "$prefix/lib/cmake/CGAL/CGALConfigVersion.cmake" ] \
       || ! [ -f "$prefix/include/CGAL/version.h" ]; then
        echo -e "${RED}CGAL ${CGAL_ORCA_VERSION} installation is incomplete${NC}"
        exit 1
    fi
    local marker_tmp="$workdir/.slicer-cli-cgal-${CGAL_ORCA_VERSION}-complete.XXXXXX"
    if [ "$use_sudo" = 'yes' ]; then
        marker_tmp=$(run_as_root mktemp "$prefix/.slicer-cli-cgal-${CGAL_ORCA_VERSION}-complete.XXXXXX")
        printf 'version=%s\n' "$CGAL_ORCA_VERSION" | run_as_root tee "$marker_tmp" >/dev/null
        run_as_root chmod 0644 "$marker_tmp"
        run_as_root mv "$marker_tmp" "$marker"
    else
        marker_tmp=$(mktemp "$marker_tmp")
        printf 'version=%s\n' "$CGAL_ORCA_VERSION" > "$marker_tmp"
        mv "$marker_tmp" "$marker"
    fi
    rm -rf "$workdir"
}

echo -e "${BLUE}Installing system dependencies for slicer_cli${NC}"
echo ""

# sha256sum is not on every macOS; shasum is.
sha256_of() {
    if command -v sha256sum &>/dev/null; then
        sha256sum "$1" | awk '{print $1}'
    else
        shasum -a 256 "$1" | awk '{print $1}'
    fi
}

# OrcaSlicer v2.5.2 pins OpenCASCADE 8.0.1 with one patch of its own
# (references/OrcaSlicer/deps/OCCT/OCCT.cmake at f92a7c0: the archive, its
# hash, 0001-BRepMesh-seam-pcurve-selection.patch and the module switches;
# its second patch is for MSVC on ARM64 only). Static, as in that build.
# Linux and macOS use this function; Windows takes the same source and patch
# through ci/vcpkg-overlays-orca/opencascade.
OCCT_ORCA_VERSION='8.0.1'
OCCT_ORCA_ARCHIVE_URL='https://github.com/Open-Cascade-SAS/OCCT/archive/refs/tags/V8_0_1.zip'
OCCT_ORCA_ARCHIVE_SHA256='7c033d917ee8f040c0512d289dcc5f02c148889d5bac17c3e25639accb44f0da'
OCCT_ORCA_PATCH="$SCRIPT_DIR/references/OrcaSlicer/deps/OCCT/0001-BRepMesh-seam-pcurve-selection.patch"
OCCT_ORCA_PREFIX='/opt/slicer-cli/occt-8.0'

install_occt_orca() {
    local marker="$OCCT_ORCA_PREFIX/.slicer-cli-occt-${OCCT_ORCA_VERSION}-static-complete"
    local patch_sha256
    patch_sha256="$(sha256_of "$OCCT_ORCA_PATCH")"
    if [ -r "$marker" ] \
       && grep -qx "version=${OCCT_ORCA_VERSION}" "$marker" \
       && grep -qx "source_sha256=${OCCT_ORCA_ARCHIVE_SHA256}" "$marker" \
       && grep -qx "patch_sha256=${patch_sha256}" "$marker" \
       && grep -qx 'library_type=static' "$marker" \
       && [ -f "$OCCT_ORCA_PREFIX/lib/cmake/opencascade/OpenCASCADEConfig.cmake" ] \
       && [ -f "$OCCT_ORCA_PREFIX/lib/cmake/opencascade/OpenCASCADEConfigVersion.cmake" ] \
       && [ -f "$OCCT_ORCA_PREFIX/lib/libTKernel.a" ] \
       && [ -f "$OCCT_ORCA_PREFIX/lib/libTKBRep.a" ]; then
        echo "  ✓ OpenCASCADE ${OCCT_ORCA_VERSION} ($OCCT_ORCA_PREFIX)"
        return
    fi

    echo "  Installing OpenCASCADE ${OCCT_ORCA_VERSION} from the pinned source archive..."
    if [ -e "$OCCT_ORCA_PREFIX" ]; then
        run_as_root rm -rf "$OCCT_ORCA_PREFIX"
    fi
    local workdir
    workdir=$(mktemp -d)
    local archive="$workdir/occt-${OCCT_ORCA_VERSION}.zip"
    curl -fsSL "$OCCT_ORCA_ARCHIVE_URL" -o "$archive"
    [ "$(sha256_of "$archive")" = "$OCCT_ORCA_ARCHIVE_SHA256" ] || {
        echo -e "${RED}OpenCASCADE ${OCCT_ORCA_VERSION} archive hash mismatch${NC}"
        exit 1
    }
    unzip -q "$archive" -d "$workdir"
    patch -d "$workdir/OCCT-8_0_1" -p1 < "$OCCT_ORCA_PATCH"
    # macOS: the same deployment target as the main build (CMakeLists.txt).
    local osx_args=()
    if [[ "$OSTYPE" == "darwin"* ]]; then
        osx_args=(-DCMAKE_OSX_DEPLOYMENT_TARGET=10.15)
    fi
    cmake -S "$workdir/OCCT-8_0_1" -B "$workdir/build" -G Ninja \
        ${osx_args[@]+"${osx_args[@]}"} \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX="$OCCT_ORCA_PREFIX" \
        -DCMAKE_PREFIX_PATH="$OCCT_ORCA_PREFIX" \
        -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
        -DCMAKE_CXX_STANDARD=17 \
        -DBUILD_LIBRARY_TYPE=Static \
        -DUSE_TK=OFF \
        -DUSE_TBB=OFF \
        -DUSE_FREETYPE=OFF \
        -DUSE_FFMPEG=OFF \
        -DUSE_VTK=OFF \
        -DUSE_FREEIMAGE=OFF \
        -DUSE_OPENGL=OFF \
        -DUSE_GLES2=OFF \
        -DUSE_XLIB=OFF \
        -DBUILD_DOC_Overview=OFF \
        -DBUILD_MODULE_ApplicationFramework=OFF \
        -DBUILD_MODULE_Draw=OFF \
        -DBUILD_MODULE_Visualization=OFF \
        -DBUILD_MODULE_ModelingAlgorithms=OFF
    cmake --build "$workdir/build" --parallel
    run_as_root cmake --install "$workdir/build"
    if ! [ -f "$OCCT_ORCA_PREFIX/lib/cmake/opencascade/OpenCASCADEConfig.cmake" ] \
       || ! [ -f "$OCCT_ORCA_PREFIX/lib/cmake/opencascade/OpenCASCADEConfigVersion.cmake" ] \
       || ! [ -f "$OCCT_ORCA_PREFIX/lib/libTKernel.a" ] \
       || ! [ -f "$OCCT_ORCA_PREFIX/lib/libTKBRep.a" ]; then
        echo -e "${RED}OpenCASCADE ${OCCT_ORCA_VERSION} installation is incomplete${NC}"
        exit 1
    fi
    local marker_tmp
    marker_tmp=$(run_as_root mktemp "$OCCT_ORCA_PREFIX/.slicer-cli-occt-${OCCT_ORCA_VERSION}-static-complete.XXXXXX")
    {
        printf 'version=%s\n' "$OCCT_ORCA_VERSION"
        printf 'source_sha256=%s\n' "$OCCT_ORCA_ARCHIVE_SHA256"
        printf 'patch_sha256=%s\n' "$patch_sha256"
        printf 'library_type=static\n'
    } | run_as_root tee "$marker_tmp" >/dev/null
    run_as_root chmod 0644 "$marker_tmp"
    run_as_root mv "$marker_tmp" "$marker"
    rm -rf "$workdir"
}

# macOS, Bambu Studio and Snapmaker Orca: Homebrew's own bottle of OpenCASCADE
# 7.9.3, the version the packages held before Homebrew moved to 8. The formula
# comes from its last homebrew-core commit with 7.9.3 and goes in a local tap;
# Homebrew checks the bottle against the checksum in the formula.
OCCT79_FORMULA_COMMIT='987295b64bd9ba10b00194d1a5af6bc3c055fda9'
OCCT79_FORMULA_SHA256='c3ee61861c4fd1d2586b17a942791515d7070ab6762805a4bbda634af7e767a9'
OCCT79_TAP='slicer-cli/pinned'

install_occt79_bottle() {
    local installed formula
    installed="$(brew list --versions opencascade 2>/dev/null || true)"
    case "$installed" in
        "opencascade 7.9.3"*) echo "  ✓ $installed"; return 0 ;;
        '') ;;
        *)
            if [ -z "${CI:-}" ]; then
                echo -e "${RED}$installed is installed; ENGINE=${ENGINE:-bambu} needs 7.9.3${NC}"
                echo "  Remove it and run this script again: brew uninstall opencascade"
                exit 1
            fi
            brew uninstall --force --ignore-dependencies opencascade
            ;;
    esac

    echo "  Installing OpenCASCADE 7.9.3 (Homebrew's bottle)..."
    formula="$(brew --repository "$OCCT79_TAP")/Formula/opencascade.rb"
    [ -d "$(dirname "$formula")" ] || brew tap-new --no-git "$OCCT79_TAP"
    curl -fsSL --retry 8 --retry-delay 20 --retry-all-errors "https://raw.githubusercontent.com/Homebrew/homebrew-core/$OCCT79_FORMULA_COMMIT/Formula/o/opencascade.rb" -o "$formula"
    [ "$(sha256_of "$formula")" = "$OCCT79_FORMULA_SHA256" ] || {
        echo -e "${RED}OpenCASCADE 7.9.3 formula hash mismatch${NC}"
        rm -f "$formula"
        exit 1
    }
    # A tap's bottles come from its own address by default: name homebrew-core's.
    # Older Homebrew versions do not know manifest_sha256.
    sed -i '' -e '/^    manifest_sha256 /d' -e 's|^  bottle do$|&\
    root_url "https://ghcr.io/v2/homebrew/core"|' "$formula"
    # Homebrew versions that ask for trust in a tap have this command.
    brew trust "$OCCT79_TAP" 2>/dev/null || true
    HOMEBREW_NO_AUTO_UPDATE=1 brew install "$OCCT79_TAP/opencascade"
}

if [[ "$OSTYPE" == "darwin"* ]]; then
    if ! command -v brew &>/dev/null; then
        echo -e "${RED}Homebrew not found. Install it from https://brew.sh${NC}"
        exit 1
    fi

    echo -e "${GREEN}macOS detected — using Homebrew${NC}"
    echo ""

    # A restored Homebrew cache from an older runner image can leave formulae
    # listed as installed while their Cellar kegs are missing or truncated.
    # Brew's installed-dependents walk then aborts on the broken keg (e.g.
    # "/opt/homebrew/Cellar/cgal/6.2 is not a directory"). Skip that walk —
    # every package we need is (re)installed explicitly below anyway.
    export HOMEBREW_NO_INSTALLED_DEPENDENTS_CHECK=1

    # One run builds the three engines in three jobs, and the package job
    # refuses two different files with one name. GitHub rolls a new runner
    # image out over days, so the jobs of one run can start from different
    # preinstalled Homebrew versions (seen: harfbuzz 15.1.0 and 15.2.0).
    # Refresh the formula list so every job expects the same versions.
    if [ -n "${CI:-}" ]; then
        brew update
    fi

    PACKAGES=(
        cmake
        ninja         # the OpenCASCADE 8.0.1 build for ENGINE=orca
        bash          # macOS /bin/bash is 3.2; scripts/bundle-macos.sh uses declare -A
        cgal          # ENGINE=orca uses the current CGAL 6 API; Bambu gets a separate pinned 5.4 keg below
        boost
        tbb
        eigen
        gmp
        mpfr
        libpng
        zlib
        expat
        openssl@3
        opencv
        assimp        # BambuStudio reference bump: libslic3r imports textured-model formats
        nlopt
        qhull
        cereal
        freetype
        jpeg-turbo     # ENGINE=orca: OrcaSlicer's GCode/Thumbnails.cpp needs libjpeg (find_package(JPEG))
        glfw           # the plate pictures' hidden OpenGL window (src/cli_gl_context.cpp)
    )
    # Bambu Studio and Snapmaker Orca take the pinned 7.9.3 below instead.
    if [ "${ENGINE:-bambu}" = 'orca' ]; then
        PACKAGES+=(opencascade)
    fi

    # Purge kegs that brew lists as installed but whose Cellar directory is
    # gone (stale restored cache vs. newer runner image); a plain reinstall
    # of the healthy set cannot repair those.
    CELLAR="$(brew --cellar)"
    for pkg in "${PACKAGES[@]}"; do
        if brew list --formula "$pkg" &>/dev/null && [ ! -d "$CELLAR/$pkg" ]; then
            echo "  ✗ $pkg broken (listed but no Cellar keg) — removing stale record..."
            brew uninstall --force --ignore-dependencies "$pkg" || true
        fi
    done

    for pkg in "${PACKAGES[@]}"; do
        if brew list --formula "$pkg" &>/dev/null; then
            echo "  ✓ $pkg (already installed)"
        else
            echo "  Installing $pkg..."
            brew install "$pkg"
        fi
    done

    # Cold-cache hardening: macOS GHA runner images often ship Homebrew
    # packages "installed" per `brew list` but with missing dylibs (nlopt,
    # opencascade, etc. all observed broken on different runner image versions).
    # Detect cold-cache by checking if a sentinel cache marker exists; if not,
    # force-reinstall every package to guarantee clean state. The Homebrew
    # cache action will save the result, so warm-cache runs skip this entirely.
    if ! [ -f /opt/homebrew/.slicer_cli_v6_warm ]; then
        echo ""
        echo "  Cold cache detected — force-reinstalling all packages for clean state..."
        brew reinstall "${PACKAGES[@]}"
        touch /opt/homebrew/.slicer_cli_v6_warm
        echo "  ✓ All packages reinstalled, marker set"
    else
        echo "  ✓ Cache marker present; skipping reinstall"
    fi

    # Bring the preinstalled libraries that the packages above depend on to
    # the expected versions too. `brew reinstall` leaves them as they are.
    if [ -n "${CI:-}" ]; then
        OUTDATED_DEPS="$(comm -12 \
            <(brew outdated --formula --quiet | sort -u) \
            <(brew deps --union "${PACKAGES[@]}" | sort -u))"
        if [ -n "$OUTDATED_DEPS" ]; then
            echo "  Upgrading preinstalled dependencies: $(echo $OUTDATED_DEPS)"
            # shellcheck disable=SC2086
            brew upgrade --formula $OUTDATED_DEPS
        fi
    fi

    # This is deliberately a project-managed Cellar keg, not a Homebrew
    # formula: Homebrew removed cgal@5 while the Bambu source remains on its
    # Polygon_mesh_processing namespace API. Snapmaker pins the same patched
    # CGAL 5.4 (deps/CGAL at bac6fd5: same archive hash, same patch).
    if [ "${ENGINE:-bambu}" = 'bambu' ] || [ "${ENGINE:-bambu}" = 'snapmaker' ]; then
        CGAL5_PREFIX="$CELLAR/cgal@5/$CGAL5_VERSION"
        install_cgal5 "$CGAL5_PREFIX" no
    fi

    # OrcaSlicer builds with its pinned OpenCASCADE 8.0.1 and patch, not with
    # Homebrew's opencascade (another version, without the patch). The other two
    # engines do not compile against OpenCASCADE 8, which Homebrew ships now.
    if [ "${ENGINE:-bambu}" = 'orca' ]; then
        install_occt_orca
    else
        install_occt79_bottle
    fi

    # Engine-specific pinned libnoise — not in Homebrew, build from source.
    LIBNOISE_PREFIX=/usr/local
    LIBNOISE_MARKER="$LIBNOISE_PREFIX/.slicer-cli-libnoise-complete"
    if ! { [ -r "$LIBNOISE_MARKER" ] \
           && grep -qx "source_repository=${LIBNOISE_REPOSITORY}" "$LIBNOISE_MARKER" \
           && grep -qx "source_commit=${LIBNOISE_COMMIT}" "$LIBNOISE_MARKER" \
           && { [ -f "$LIBNOISE_PREFIX/lib/libnoise.a" ] || [ -f "$LIBNOISE_PREFIX/lib/libnoise.dylib" ]; }; }; then
        echo "  Installing engine-specific libnoise..."
        LIBNOISE_TMP=$(mktemp -d)
        git init "$LIBNOISE_TMP"
        git -C "$LIBNOISE_TMP" remote add origin "$LIBNOISE_REPOSITORY"
        git -C "$LIBNOISE_TMP" fetch --depth=1 origin "$LIBNOISE_COMMIT"
        git -C "$LIBNOISE_TMP" checkout --detach "$LIBNOISE_COMMIT"
        [ "$(git -C "$LIBNOISE_TMP" rev-parse HEAD)" = "$LIBNOISE_COMMIT" ] || {
            echo -e "${RED}libnoise commit mismatch${NC}"
            exit 1
        }
        cmake -S "$LIBNOISE_TMP" -B "$LIBNOISE_TMP/build" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr/local -DCMAKE_POLICY_VERSION_MINIMUM=3.5
        cmake --build "$LIBNOISE_TMP/build" --parallel
        sudo cmake --install "$LIBNOISE_TMP/build"
        LIBNOISE_MARKER_TMP=$(sudo mktemp "$LIBNOISE_PREFIX/.slicer-cli-libnoise-complete.XXXXXX")
        printf 'source_repository=%s\nsource_commit=%s\n' "$LIBNOISE_REPOSITORY" "$LIBNOISE_COMMIT" \
            | sudo tee "$LIBNOISE_MARKER_TMP" >/dev/null
        sudo chmod 0644 "$LIBNOISE_MARKER_TMP"
        sudo mv "$LIBNOISE_MARKER_TMP" "$LIBNOISE_MARKER"
        rm -rf "$LIBNOISE_TMP"
    else
        echo "  ✓ libnoise (already installed)"
    fi

elif [[ -f /etc/debian_version ]]; then
    echo -e "${GREEN}Debian/Ubuntu detected — using apt${NC}"
    echo ""

    OCCT_VERSION='7.6.0'
    OCCT_ARCHIVE_URL='https://github.com/Open-Cascade-SAS/OCCT/archive/refs/tags/V7_6_0.tar.gz'
    OCCT_ARCHIVE_SHA256='73f8f71be02c1d9a977e854bcc9202502184d339f1f212c19797a5f23baefabe'
    OCCT_PREFIX='/opt/slicer-cli/occt-7.6'

    install_occt76() {
        local marker="$OCCT_PREFIX/.slicer-cli-occt-7.6.0-static-complete"

        if [ -r "$marker" ] \
           && grep -qx "version=${OCCT_VERSION}" "$marker" \
           && grep -qx "source_sha256=${OCCT_ARCHIVE_SHA256}" "$marker" \
           && grep -qx 'library_type=static' "$marker" \
           && [ -f "$OCCT_PREFIX/lib/cmake/opencascade/OpenCASCADEConfig.cmake" ] \
           && [ -f "$OCCT_PREFIX/lib/cmake/opencascade/OpenCASCADEConfigVersion.cmake" ] \
           && [ -f "$OCCT_PREFIX/lib/libTKernel.a" ] \
           && [ -f "$OCCT_PREFIX/lib/libTKBRep.a" ]; then
            echo "  ✓ OpenCASCADE ${OCCT_VERSION} ($OCCT_PREFIX)"
            return
        fi

        echo "  Installing OpenCASCADE ${OCCT_VERSION} from the pinned source archive..."
        if [ -e "$OCCT_PREFIX" ]; then
            run_as_root rm -rf "$OCCT_PREFIX"
        fi
        local workdir
        workdir=$(mktemp -d)
        local archive="$workdir/occt-${OCCT_VERSION}.tar.gz"
        curl -fsSL "$OCCT_ARCHIVE_URL" -o "$archive"
        echo "$OCCT_ARCHIVE_SHA256  $archive" | sha256sum -c -
        tar -xzf "$archive" -C "$workdir"
        cmake -S "$workdir/OCCT-7_6_0" -B "$workdir/build" -G Ninja \
            -DCMAKE_BUILD_TYPE=Release \
            -DCMAKE_INSTALL_PREFIX="$OCCT_PREFIX" \
            -DCMAKE_PREFIX_PATH="$OCCT_PREFIX" \
            -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
            -DBUILD_LIBRARY_TYPE=Static \
            -DUSE_TK=OFF \
            -DUSE_TBB=OFF \
            -DUSE_FFMPEG=OFF \
            -DUSE_VTK=OFF \
            -DUSE_FREEIMAGE=OFF \
            -DUSE_OPENGL=OFF \
            -DUSE_GLES2=OFF \
            -DUSE_XLIB=OFF \
            -DBUILD_DOC_Overview=OFF \
            -DBUILD_MODULE_ApplicationFramework=OFF \
            -DBUILD_MODULE_Draw=OFF \
            -DBUILD_MODULE_Visualization=OFF
        cmake --build "$workdir/build" --parallel
        run_as_root cmake --install "$workdir/build"
        if ! [ -f "$OCCT_PREFIX/lib/cmake/opencascade/OpenCASCADEConfig.cmake" ] \
           || ! [ -f "$OCCT_PREFIX/lib/cmake/opencascade/OpenCASCADEConfigVersion.cmake" ] \
           || ! [ -f "$OCCT_PREFIX/lib/libTKernel.a" ] \
           || ! [ -f "$OCCT_PREFIX/lib/libTKBRep.a" ]; then
            echo -e "${RED}OpenCASCADE ${OCCT_VERSION} installation is incomplete${NC}"
            exit 1
        fi
        local marker_tmp
        marker_tmp=$(run_as_root mktemp "$OCCT_PREFIX/.slicer-cli-occt-7.6.0-static-complete.XXXXXX")
        {
            printf 'version=%s\n' "$OCCT_VERSION"
            printf 'source_sha256=%s\n' "$OCCT_ARCHIVE_SHA256"
            printf 'library_type=static\n'
        } | run_as_root tee "$marker_tmp" >/dev/null
        run_as_root chmod 0644 "$marker_tmp"
        run_as_root mv "$marker_tmp" "$marker"
        rm -rf "$workdir"
    }

    install_occt_prereqs() {
        local packages=(
            build-essential
            cmake
            ninja-build
            pkg-config
            curl
            ca-certificates
            libfreetype6-dev
            unzip          # the OpenCASCADE 8.0.1 archive is a zip
            patch          # OrcaSlicer's OpenCASCADE patch
        )

        echo "  Installing OCCT-only prerequisites..."
        run_as_root apt update -qq
        for pkg in "${packages[@]}"; do
            if dpkg -s "$pkg" &>/dev/null 2>&1; then
                echo "  ✓ $pkg"
            else
                echo "  Installing $pkg..."
                run_as_root apt install -y -qq "$pkg"
            fi
        done
    }

    # Each engine builds with the OpenCASCADE its own source pins.
    install_engine_occt() {
        if [ "${ENGINE:-bambu}" = 'orca' ]; then
            install_occt_orca
        else
            install_occt76
        fi
    }

    if [ "${SLICER_CLI_OCCT_ONLY:-0}" = '1' ]; then
        install_occt_prereqs
        install_engine_occt
        exit 0
    fi

    PACKAGES=(
        cmake
        curl
        git
        ninja-build
        build-essential
        libboost-all-dev
        libcgal-dev   # ENGINE=orca uses the distro CGAL 6 API; Bambu gets its separate pinned 5.4 tree below
        unzip
        libtbb-dev
        libeigen3-dev
        libgmp-dev
        libmpfr-dev
        libpng-dev
        zlib1g-dev
        libexpat1-dev
        libssl-dev
        libopencv-dev
        libassimp-dev
        libnlopt-dev
        libnlopt-cxx-dev
        libqhull-dev
        libfreetype6-dev
        libfontconfig1-dev
        libjpeg-dev    # ENGINE=orca: OrcaSlicer's GCode/Thumbnails.cpp needs libjpeg (find_package(JPEG))
        libegl-dev     # the plate pictures' EGL headers (libEGL.so.1 is opened at run time)
        libegl-mesa0   # Mesa's EGL and llvmpipe: pictures with no display and no GPU
        libgl1-mesa-dri
    )

    echo "  apt update"
    run_as_root apt update -qq

    for pkg in "${PACKAGES[@]}"; do
        if dpkg -s "$pkg" &>/dev/null 2>&1; then
            echo "  ✓ $pkg"
        else
            echo "  Installing $pkg..."
            run_as_root apt install -y -qq "$pkg"
        fi
    done

    if [ "${ENGINE:-bambu}" = 'bambu' ] || [ "${ENGINE:-bambu}" = 'snapmaker' ]; then
        CGAL5_PREFIX="/opt/slicer-cli/cgal-$CGAL5_VERSION"
        install_cgal5 "$CGAL5_PREFIX" yes
    elif [ "${ENGINE:-bambu}" = 'orca' ]; then
        CGAL_ORCA_PREFIX="/opt/slicer-cli/cgal-$CGAL_ORCA_VERSION"
        install_cgal_orca "$CGAL_ORCA_PREFIX" yes
    fi

    install_engine_occt

    # libnoise (Bambu fork) — not in apt for Linux CI or local Ubuntu installs.
    LIBNOISE_PREFIX=/usr/local
    LIBNOISE_MARKER="$LIBNOISE_PREFIX/.slicer-cli-libnoise-complete"
    if ! { [ -r "$LIBNOISE_MARKER" ] \
           && grep -qx "source_commit=${LIBNOISE_COMMIT}" "$LIBNOISE_MARKER" \
           && { [ -f "$LIBNOISE_PREFIX/include/noise/noise.h" ] || [ -f "$LIBNOISE_PREFIX/include/libnoise/noise.h" ]; } \
           && { [ -f "$LIBNOISE_PREFIX/lib/libnoise.a" ] \
                || [ -f "$LIBNOISE_PREFIX/lib/libnoise_static.a" ] \
                || [ -f "$LIBNOISE_PREFIX/lib/liblibnoise_static.a" ] \
                || [ -f "$LIBNOISE_PREFIX/lib64/libnoise.a" ] \
                || [ -f "$LIBNOISE_PREFIX/lib64/libnoise_static.a" ] \
                || [ -f "$LIBNOISE_PREFIX/lib64/liblibnoise_static.a" ]; }; }; then
        echo "  Installing libnoise (Bambu fork)..."
        LIBNOISE_TMP=$(mktemp -d)
        git init "$LIBNOISE_TMP"
        git -C "$LIBNOISE_TMP" remote add origin "$LIBNOISE_REPOSITORY"
        git -C "$LIBNOISE_TMP" fetch --depth=1 origin "$LIBNOISE_COMMIT"
        git -C "$LIBNOISE_TMP" checkout --detach "$LIBNOISE_COMMIT"
        actual_commit=$(git -C "$LIBNOISE_TMP" rev-parse HEAD)
        if [ "$actual_commit" != "$LIBNOISE_COMMIT" ]; then
            echo -e "${RED}libnoise commit mismatch${NC}"
            exit 1
        fi
        cmake -S "$LIBNOISE_TMP" -B "$LIBNOISE_TMP/build" \
            -DCMAKE_BUILD_TYPE=Release \
            -DCMAKE_INSTALL_PREFIX=/usr/local \
            -DCMAKE_POLICY_VERSION_MINIMUM=3.5
        cmake --build "$LIBNOISE_TMP/build" --parallel
        run_as_root cmake --install "$LIBNOISE_TMP/build"
        if ! { { [ -f "$LIBNOISE_PREFIX/include/noise/noise.h" ] || [ -f "$LIBNOISE_PREFIX/include/libnoise/noise.h" ]; } \
               && { [ -f "$LIBNOISE_PREFIX/lib/libnoise.a" ] \
                    || [ -f "$LIBNOISE_PREFIX/lib/libnoise_static.a" ] \
                    || [ -f "$LIBNOISE_PREFIX/lib/liblibnoise_static.a" ] \
                    || [ -f "$LIBNOISE_PREFIX/lib64/libnoise.a" ] \
                    || [ -f "$LIBNOISE_PREFIX/lib64/libnoise_static.a" ] \
                    || [ -f "$LIBNOISE_PREFIX/lib64/liblibnoise_static.a" ]; }; }; then
            echo -e "${RED}libnoise installation is incomplete${NC}"
            exit 1
        fi
        LIBNOISE_MARKER_TMP=$(run_as_root mktemp "$LIBNOISE_PREFIX/.slicer-cli-libnoise-complete.XXXXXX")
        printf 'source_commit=%s\n' "$LIBNOISE_COMMIT" | run_as_root tee "$LIBNOISE_MARKER_TMP" >/dev/null
        run_as_root chmod 0644 "$LIBNOISE_MARKER_TMP"
        run_as_root mv "$LIBNOISE_MARKER_TMP" "$LIBNOISE_MARKER"
        rm -rf "$LIBNOISE_TMP"
    else
        echo "  ✓ libnoise (already installed)"
    fi

    # cereal is header-only — check manually
    if [ ! -f /usr/include/cereal/cereal.hpp ]; then
        echo "  Installing cereal (header-only)..."
            run_as_root apt install -y -qq libcereal-dev 2>/dev/null || {
            echo -e "${RED}  cereal not in apt — installing from source${NC}"
            TMP=$(mktemp -d)
            git clone --depth 1 https://github.com/USCiLab/cereal.git "$TMP/cereal"
            run_as_root cp -R "$TMP/cereal/include/cereal" /usr/local/include/
            rm -rf "$TMP"
        }
    else
        echo "  ✓ cereal"
    fi
else
    echo -e "${RED}Unsupported platform: $OSTYPE${NC}"
    echo ""
    echo "Required libraries:"
    echo "  cmake, boost, tbb, eigen3, Bambu-patched CGAL 5.4, libpng, zlib, expat,"
    echo "  openssl, opencv, assimp, nlopt, qhull, cereal, opencascade (occt),"
    echo "  freetype"
    exit 1
fi

echo ""
echo -e "${GREEN}✓ All dependencies installed.${NC}"
if [ -n "$CGAL5_PREFIX" ]; then
    echo "Bambu CGAL 5.4: $CGAL5_PREFIX/lib/cmake/CGAL (auto-discovered by CMake)"
fi
if [ -n "$CGAL_ORCA_PREFIX" ]; then
    echo "Orca CGAL $CGAL_ORCA_VERSION: $CGAL_ORCA_PREFIX/lib/cmake/CGAL (auto-discovered by CMake)"
fi
echo ""
echo "Next steps:"
echo ""
echo "  cd cli"
echo "  mkdir -p build && cd build"
echo "  cmake .. -DCMAKE_BUILD_TYPE=Release"
echo "  make -j\$(sysctl -n hw.ncpu 2>/dev/null || nproc)"
echo ""
