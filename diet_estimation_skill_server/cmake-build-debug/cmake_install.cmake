# Install script for directory: /home/joaopedro/ros2_ws/sandbox_ws/src/diet_estimation_skill/diet_estimation_skill_server

# Set the install prefix
if(NOT DEFINED CMAKE_INSTALL_PREFIX)
  set(CMAKE_INSTALL_PREFIX "/usr/local")
endif()
string(REGEX REPLACE "/$" "" CMAKE_INSTALL_PREFIX "${CMAKE_INSTALL_PREFIX}")

# Set the install configuration name.
if(NOT DEFINED CMAKE_INSTALL_CONFIG_NAME)
  if(BUILD_TYPE)
    string(REGEX REPLACE "^[^A-Za-z0-9_]+" ""
           CMAKE_INSTALL_CONFIG_NAME "${BUILD_TYPE}")
  else()
    set(CMAKE_INSTALL_CONFIG_NAME "Debug")
  endif()
  message(STATUS "Install configuration: \"${CMAKE_INSTALL_CONFIG_NAME}\"")
endif()

# Set the component getting installed.
if(NOT CMAKE_INSTALL_COMPONENT)
  if(COMPONENT)
    message(STATUS "Install component: \"${COMPONENT}\"")
    set(CMAKE_INSTALL_COMPONENT "${COMPONENT}")
  else()
    set(CMAKE_INSTALL_COMPONENT)
  endif()
endif()

# Install shared libraries without execute permission?
if(NOT DEFINED CMAKE_INSTALL_SO_NO_EXE)
  set(CMAKE_INSTALL_SO_NO_EXE "1")
endif()

# Is this installation the result of a crosscompile?
if(NOT DEFINED CMAKE_CROSSCOMPILING)
  set(CMAKE_CROSSCOMPILING "FALSE")
endif()

# Set path to fallback-tool for dependency-resolution.
if(NOT DEFINED CMAKE_OBJDUMP)
  set(CMAKE_OBJDUMP "/usr/bin/objdump")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib" TYPE STATIC_LIBRARY FILES "/home/joaopedro/ros2_ws/sandbox_ws/src/diet_estimation_skill/diet_estimation_skill_server/cmake-build-debug/libdiet_estimation_skill_server.a")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  if(EXISTS "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/lib/diet_estimation_skill_server/diet_estimation_skill_server_node" AND
     NOT IS_SYMLINK "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/lib/diet_estimation_skill_server/diet_estimation_skill_server_node")
    file(RPATH_CHECK
         FILE "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/lib/diet_estimation_skill_server/diet_estimation_skill_server_node"
         RPATH "")
  endif()
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/diet_estimation_skill_server" TYPE EXECUTABLE FILES "/home/joaopedro/ros2_ws/sandbox_ws/src/diet_estimation_skill/diet_estimation_skill_server/cmake-build-debug/diet_estimation_skill_server_node")
  if(EXISTS "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/lib/diet_estimation_skill_server/diet_estimation_skill_server_node" AND
     NOT IS_SYMLINK "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/lib/diet_estimation_skill_server/diet_estimation_skill_server_node")
    file(RPATH_CHANGE
         FILE "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/lib/diet_estimation_skill_server/diet_estimation_skill_server_node"
         OLD_RPATH "/opt/ros/jazzy/lib:/home/joaopedro/ros2_ws/sandbox_ws/install/diet_estimation_skill_msgs/lib:"
         NEW_RPATH "")
    if(CMAKE_INSTALL_DO_STRIP)
      execute_process(COMMAND "/usr/bin/strip" "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/lib/diet_estimation_skill_server/diet_estimation_skill_server_node")
    endif()
  endif()
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include" TYPE DIRECTORY FILES "/home/joaopedro/ros2_ws/sandbox_ws/src/diet_estimation_skill/diet_estimation_skill_server/include/")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  if(EXISTS "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/diet_estimation_skill_server/cmake/export_diet_estimation_skill_server.cmake")
    file(DIFFERENT _cmake_export_file_changed FILES
         "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/diet_estimation_skill_server/cmake/export_diet_estimation_skill_server.cmake"
         "/home/joaopedro/ros2_ws/sandbox_ws/src/diet_estimation_skill/diet_estimation_skill_server/cmake-build-debug/CMakeFiles/Export/a5fa801222042fc4c7b4f39ba4571669/export_diet_estimation_skill_server.cmake")
    if(_cmake_export_file_changed)
      file(GLOB _cmake_old_config_files "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/diet_estimation_skill_server/cmake/export_diet_estimation_skill_server-*.cmake")
      if(_cmake_old_config_files)
        string(REPLACE ";" ", " _cmake_old_config_files_text "${_cmake_old_config_files}")
        message(STATUS "Old export file \"$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/diet_estimation_skill_server/cmake/export_diet_estimation_skill_server.cmake\" will be replaced.  Removing files [${_cmake_old_config_files_text}].")
        unset(_cmake_old_config_files_text)
        file(REMOVE ${_cmake_old_config_files})
      endif()
      unset(_cmake_old_config_files)
    endif()
    unset(_cmake_export_file_changed)
  endif()
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/diet_estimation_skill_server/cmake" TYPE FILE FILES "/home/joaopedro/ros2_ws/sandbox_ws/src/diet_estimation_skill/diet_estimation_skill_server/cmake-build-debug/CMakeFiles/Export/a5fa801222042fc4c7b4f39ba4571669/export_diet_estimation_skill_server.cmake")
  if(CMAKE_INSTALL_CONFIG_NAME MATCHES "^([Dd][Ee][Bb][Uu][Gg])$")
    file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/diet_estimation_skill_server/cmake" TYPE FILE FILES "/home/joaopedro/ros2_ws/sandbox_ws/src/diet_estimation_skill/diet_estimation_skill_server/cmake-build-debug/CMakeFiles/Export/a5fa801222042fc4c7b4f39ba4571669/export_diet_estimation_skill_server-debug.cmake")
  endif()
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/diet_estimation_skill_server/launch" TYPE DIRECTORY FILES
    "/home/joaopedro/ros2_ws/sandbox_ws/src/diet_estimation_skill/diet_estimation_skill_server/config/"
    "/home/joaopedro/ros2_ws/sandbox_ws/src/diet_estimation_skill/diet_estimation_skill_server/launch/"
    )
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/diet_estimation_skill_server/config" TYPE DIRECTORY FILES "/home/joaopedro/ros2_ws/sandbox_ws/src/diet_estimation_skill/diet_estimation_skill_server/config/")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/diet_estimation_skill_server/environment" TYPE FILE FILES "/opt/ros/jazzy/lib/python3.12/site-packages/ament_package/template/environment_hook/library_path.sh")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/diet_estimation_skill_server/environment" TYPE FILE FILES "/home/joaopedro/ros2_ws/sandbox_ws/src/diet_estimation_skill/diet_estimation_skill_server/cmake-build-debug/ament_cmake_environment_hooks/library_path.dsv")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/ament_index/resource_index/package_run_dependencies" TYPE FILE FILES "/home/joaopedro/ros2_ws/sandbox_ws/src/diet_estimation_skill/diet_estimation_skill_server/cmake-build-debug/ament_cmake_index/share/ament_index/resource_index/package_run_dependencies/diet_estimation_skill_server")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/ament_index/resource_index/parent_prefix_path" TYPE FILE FILES "/home/joaopedro/ros2_ws/sandbox_ws/src/diet_estimation_skill/diet_estimation_skill_server/cmake-build-debug/ament_cmake_index/share/ament_index/resource_index/parent_prefix_path/diet_estimation_skill_server")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/diet_estimation_skill_server/environment" TYPE FILE FILES "/opt/ros/jazzy/share/ament_cmake_core/cmake/environment_hooks/environment/ament_prefix_path.sh")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/diet_estimation_skill_server/environment" TYPE FILE FILES "/home/joaopedro/ros2_ws/sandbox_ws/src/diet_estimation_skill/diet_estimation_skill_server/cmake-build-debug/ament_cmake_environment_hooks/ament_prefix_path.dsv")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/diet_estimation_skill_server/environment" TYPE FILE FILES "/opt/ros/jazzy/share/ament_cmake_core/cmake/environment_hooks/environment/path.sh")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/diet_estimation_skill_server/environment" TYPE FILE FILES "/home/joaopedro/ros2_ws/sandbox_ws/src/diet_estimation_skill/diet_estimation_skill_server/cmake-build-debug/ament_cmake_environment_hooks/path.dsv")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/diet_estimation_skill_server" TYPE FILE FILES "/home/joaopedro/ros2_ws/sandbox_ws/src/diet_estimation_skill/diet_estimation_skill_server/cmake-build-debug/ament_cmake_environment_hooks/local_setup.bash")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/diet_estimation_skill_server" TYPE FILE FILES "/home/joaopedro/ros2_ws/sandbox_ws/src/diet_estimation_skill/diet_estimation_skill_server/cmake-build-debug/ament_cmake_environment_hooks/local_setup.sh")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/diet_estimation_skill_server" TYPE FILE FILES "/home/joaopedro/ros2_ws/sandbox_ws/src/diet_estimation_skill/diet_estimation_skill_server/cmake-build-debug/ament_cmake_environment_hooks/local_setup.zsh")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/diet_estimation_skill_server" TYPE FILE FILES "/home/joaopedro/ros2_ws/sandbox_ws/src/diet_estimation_skill/diet_estimation_skill_server/cmake-build-debug/ament_cmake_environment_hooks/local_setup.dsv")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/diet_estimation_skill_server" TYPE FILE FILES "/home/joaopedro/ros2_ws/sandbox_ws/src/diet_estimation_skill/diet_estimation_skill_server/cmake-build-debug/ament_cmake_environment_hooks/package.dsv")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/ament_index/resource_index/packages" TYPE FILE FILES "/home/joaopedro/ros2_ws/sandbox_ws/src/diet_estimation_skill/diet_estimation_skill_server/cmake-build-debug/ament_cmake_index/share/ament_index/resource_index/packages/diet_estimation_skill_server")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  if(EXISTS "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/diet_estimation_skill_server/cmake/export_diet_estimation_skill_serverExport.cmake")
    file(DIFFERENT _cmake_export_file_changed FILES
         "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/diet_estimation_skill_server/cmake/export_diet_estimation_skill_serverExport.cmake"
         "/home/joaopedro/ros2_ws/sandbox_ws/src/diet_estimation_skill/diet_estimation_skill_server/cmake-build-debug/CMakeFiles/Export/a5fa801222042fc4c7b4f39ba4571669/export_diet_estimation_skill_serverExport.cmake")
    if(_cmake_export_file_changed)
      file(GLOB _cmake_old_config_files "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/diet_estimation_skill_server/cmake/export_diet_estimation_skill_serverExport-*.cmake")
      if(_cmake_old_config_files)
        string(REPLACE ";" ", " _cmake_old_config_files_text "${_cmake_old_config_files}")
        message(STATUS "Old export file \"$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/diet_estimation_skill_server/cmake/export_diet_estimation_skill_serverExport.cmake\" will be replaced.  Removing files [${_cmake_old_config_files_text}].")
        unset(_cmake_old_config_files_text)
        file(REMOVE ${_cmake_old_config_files})
      endif()
      unset(_cmake_old_config_files)
    endif()
    unset(_cmake_export_file_changed)
  endif()
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/diet_estimation_skill_server/cmake" TYPE FILE FILES "/home/joaopedro/ros2_ws/sandbox_ws/src/diet_estimation_skill/diet_estimation_skill_server/cmake-build-debug/CMakeFiles/Export/a5fa801222042fc4c7b4f39ba4571669/export_diet_estimation_skill_serverExport.cmake")
  if(CMAKE_INSTALL_CONFIG_NAME MATCHES "^([Dd][Ee][Bb][Uu][Gg])$")
    file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/diet_estimation_skill_server/cmake" TYPE FILE FILES "/home/joaopedro/ros2_ws/sandbox_ws/src/diet_estimation_skill/diet_estimation_skill_server/cmake-build-debug/CMakeFiles/Export/a5fa801222042fc4c7b4f39ba4571669/export_diet_estimation_skill_serverExport-debug.cmake")
  endif()
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/diet_estimation_skill_server/cmake" TYPE FILE FILES "/home/joaopedro/ros2_ws/sandbox_ws/src/diet_estimation_skill/diet_estimation_skill_server/cmake-build-debug/ament_cmake_export_targets/ament_cmake_export_targets-extras.cmake")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/diet_estimation_skill_server/cmake" TYPE FILE FILES "/home/joaopedro/ros2_ws/sandbox_ws/src/diet_estimation_skill/diet_estimation_skill_server/cmake-build-debug/ament_cmake_export_dependencies/ament_cmake_export_dependencies-extras.cmake")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/diet_estimation_skill_server/cmake" TYPE FILE FILES
    "/home/joaopedro/ros2_ws/sandbox_ws/src/diet_estimation_skill/diet_estimation_skill_server/cmake-build-debug/ament_cmake_core/diet_estimation_skill_serverConfig.cmake"
    "/home/joaopedro/ros2_ws/sandbox_ws/src/diet_estimation_skill/diet_estimation_skill_server/cmake-build-debug/ament_cmake_core/diet_estimation_skill_serverConfig-version.cmake"
    )
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/diet_estimation_skill_server" TYPE FILE FILES "/home/joaopedro/ros2_ws/sandbox_ws/src/diet_estimation_skill/diet_estimation_skill_server/package.xml")
endif()

string(REPLACE ";" "\n" CMAKE_INSTALL_MANIFEST_CONTENT
       "${CMAKE_INSTALL_MANIFEST_FILES}")
if(CMAKE_INSTALL_LOCAL_ONLY)
  file(WRITE "/home/joaopedro/ros2_ws/sandbox_ws/src/diet_estimation_skill/diet_estimation_skill_server/cmake-build-debug/install_local_manifest.txt"
     "${CMAKE_INSTALL_MANIFEST_CONTENT}")
endif()
if(CMAKE_INSTALL_COMPONENT)
  if(CMAKE_INSTALL_COMPONENT MATCHES "^[a-zA-Z0-9_.+-]+$")
    set(CMAKE_INSTALL_MANIFEST "install_manifest_${CMAKE_INSTALL_COMPONENT}.txt")
  else()
    string(MD5 CMAKE_INST_COMP_HASH "${CMAKE_INSTALL_COMPONENT}")
    set(CMAKE_INSTALL_MANIFEST "install_manifest_${CMAKE_INST_COMP_HASH}.txt")
    unset(CMAKE_INST_COMP_HASH)
  endif()
else()
  set(CMAKE_INSTALL_MANIFEST "install_manifest.txt")
endif()

if(NOT CMAKE_INSTALL_LOCAL_ONLY)
  file(WRITE "/home/joaopedro/ros2_ws/sandbox_ws/src/diet_estimation_skill/diet_estimation_skill_server/cmake-build-debug/${CMAKE_INSTALL_MANIFEST}"
     "${CMAKE_INSTALL_MANIFEST_CONTENT}")
endif()
