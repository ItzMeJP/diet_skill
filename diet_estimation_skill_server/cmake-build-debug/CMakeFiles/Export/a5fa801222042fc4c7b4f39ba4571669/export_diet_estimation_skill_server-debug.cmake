#----------------------------------------------------------------
# Generated CMake target import file for configuration "Debug".
#----------------------------------------------------------------

# Commands may need to know the format version.
set(CMAKE_IMPORT_FILE_VERSION 1)

# Import target "diet_estimation_skill_server::diet_estimation_skill_server" for configuration "Debug"
set_property(TARGET diet_estimation_skill_server::diet_estimation_skill_server APPEND PROPERTY IMPORTED_CONFIGURATIONS DEBUG)
set_target_properties(diet_estimation_skill_server::diet_estimation_skill_server PROPERTIES
  IMPORTED_LINK_INTERFACE_LANGUAGES_DEBUG "CXX"
  IMPORTED_LOCATION_DEBUG "${_IMPORT_PREFIX}/lib/libdiet_estimation_skill_server.a"
  )

list(APPEND _cmake_import_check_targets diet_estimation_skill_server::diet_estimation_skill_server )
list(APPEND _cmake_import_check_files_for_diet_estimation_skill_server::diet_estimation_skill_server "${_IMPORT_PREFIX}/lib/libdiet_estimation_skill_server.a" )

# Import target "diet_estimation_skill_server::diet_estimation_skill_server_node" for configuration "Debug"
set_property(TARGET diet_estimation_skill_server::diet_estimation_skill_server_node APPEND PROPERTY IMPORTED_CONFIGURATIONS DEBUG)
set_target_properties(diet_estimation_skill_server::diet_estimation_skill_server_node PROPERTIES
  IMPORTED_LOCATION_DEBUG "${_IMPORT_PREFIX}/lib/diet_estimation_skill_server/diet_estimation_skill_server_node"
  )

list(APPEND _cmake_import_check_targets diet_estimation_skill_server::diet_estimation_skill_server_node )
list(APPEND _cmake_import_check_files_for_diet_estimation_skill_server::diet_estimation_skill_server_node "${_IMPORT_PREFIX}/lib/diet_estimation_skill_server/diet_estimation_skill_server_node" )

# Commands beyond this point should not need to know the version.
set(CMAKE_IMPORT_FILE_VERSION)
