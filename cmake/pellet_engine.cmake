# The OrcaSlicer engine with pellet printer support: a copy of the engine's
# src/libslic3r in the build tree, with our files added and our patches applied.
# references/ is only read. The build stops when a patch does not apply, which
# is how an engine update shows what has to be redone.
#   pellet_engine(OUT <engine source folder> <pellet folder>)
function(pellet_engine out ref_src pellet_dir)
  find_package(Git REQUIRED)
  set(stage "${CMAKE_BINARY_DIR}/engine-src")
  file(GLOB_RECURSE pellet_files CONFIGURE_DEPENDS "${pellet_dir}/files/*")
  file(GLOB patches CONFIGURE_DEPENDS "${pellet_dir}/patches/*.patch")
  list(SORT patches)
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${pellet_files} ${patches})

  # Staged fresh beside the old copy, then only changed files are replaced, so a
  # second configure does not rebuild the whole engine.
  set(fresh "${CMAKE_BINARY_DIR}/engine-src.new")
  file(REMOVE_RECURSE "${fresh}")
  file(COPY "${ref_src}/libslic3r" DESTINATION "${fresh}/src")
  file(COPY "${pellet_dir}/files/" DESTINATION "${fresh}/src/libslic3r")
  foreach(patch ${patches})
    execute_process(
      COMMAND "${CMAKE_COMMAND}" -E env "GIT_CEILING_DIRECTORIES=${CMAKE_BINARY_DIR}"
              "${GIT_EXECUTABLE}" apply --whitespace=nowarn "${patch}"
      WORKING_DIRECTORY "${fresh}" RESULT_VARIABLE rc ERROR_VARIABLE err)
    if(rc)
      message(FATAL_ERROR "The pellet patch ${patch} does not apply to the pinned engine:\n${err}")
    endif()
  endforeach()

  file(GLOB_RECURSE old RELATIVE "${stage}" "${stage}/*")
  file(GLOB_RECURSE new RELATIVE "${fresh}" "${fresh}/*")
  foreach(f ${old})
    if(NOT EXISTS "${fresh}/${f}")
      file(REMOVE "${stage}/${f}")
    endif()
  endforeach()
  foreach(f ${new})
    configure_file("${fresh}/${f}" "${stage}/${f}" COPYONLY)
  endforeach()
  file(REMOVE_RECURSE "${fresh}")
  set(${out} "${stage}/src" PARENT_SCOPE)
endfunction()
