# The Snapmaker Orca engine's resources as its own build lays them out, made
# outside references/:
#
#   cmake -DSOURCE=references/SnapmakerOrca -DDEST=<folder> -P cmake/snapmaker_resources.cmake
#
# From v2.4.2 Snapmaker Orca keeps its presets (Snapmaker.json and
# Snapmaker/{filament,machine,process}) in the submodule submodules/Profiles
# (upstream 4aacbb2, "Move Snapmaker profiles to a Git submodule"). Its own
# build mirrors them into resources/profiles of its source tree
# (cmake/SyncSnapmakerProfiles.cmake at e8f1aa0). slicer-cli never writes under
# references/, so this script makes the same tree in DEST: profiles/ with that
# mirror, and info/ and shaders/, the other folders the engine reads from its
# resources root (src/cli_snapmaker.cpp, snapmaker_resources_root). The build
# runs it into the build tree (CMakeLists.txt) and the packages into
# resources/snapmaker (.github/workflows/slicer-cli-ci.yml).
foreach(_required SOURCE DEST)
  if("${${_required}}" STREQUAL "")
    message(FATAL_ERROR "snapmaker_resources.cmake: -D${_required}=<path> is required")
  endif()
endforeach()
get_filename_component(SOURCE "${SOURCE}" ABSOLUTE)
get_filename_component(DEST "${DEST}" ABSOLUTE)
set(_profiles "${SOURCE}/submodules/Profiles")
if(NOT EXISTS "${_profiles}/Snapmaker.json")
  message(FATAL_ERROR "snapmaker_resources.cmake: ${_profiles}/Snapmaker.json is missing; "
                      "check out the submodules with: git submodule update --init --recursive")
endif()
file(REMOVE_RECURSE "${DEST}")
file(MAKE_DIRECTORY "${DEST}")
foreach(_dir profiles info shaders)
  file(COPY "${SOURCE}/resources/${_dir}" DESTINATION "${DEST}")
endforeach()
# The files SyncSnapmakerProfiles.cmake mirrors: Snapmaker.json and the three
# preset folders.
file(COPY "${_profiles}/Snapmaker.json" DESTINATION "${DEST}/profiles")
foreach(_dir filament machine process)
  file(COPY "${_profiles}/Snapmaker/${_dir}" DESTINATION "${DEST}/profiles/Snapmaker")
endforeach()
