cmake_minimum_required(VERSION 3.17)
# macOS: one universal library, like MuJoCo's universal2 framework (before project()).
if(CMAKE_HOST_APPLE AND NOT CMAKE_OSX_ARCHITECTURES)
  set(CMAKE_OSX_ARCHITECTURES "arm64;x86_64" CACHE STRING "" FORCE)
endif()
if(CMAKE_HOST_APPLE AND NOT CMAKE_OSX_DEPLOYMENT_TARGET)
  set(CMAKE_OSX_DEPLOYMENT_TARGET "11.0" CACHE STRING "" FORCE)
endif()
project(godot_mujoco LANGUAGES CXX)

# Run thirdparty/fetch.sh first.
set(GODOTCPP_API_VERSION "4.7" CACHE STRING "" FORCE)
if(NOT GODOTCPP_TARGET)
  set(GODOTCPP_TARGET "template_debug" CACHE STRING "" FORCE)
endif()
add_subdirectory(thirdparty/godot-cpp EXCLUDE_FROM_ALL)

set(MUJOCO_DIR "${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/mujoco")
set(MUJOCO_VERSION "4.0.1")
add_library(mujoco SHARED IMPORTED)
set_target_properties(mujoco PROPERTIES INTERFACE_INCLUDE_DIRECTORIES "${MUJOCO_DIR}/include")
# Platform names as in Godot's .gdextension feature tags. thirdparty/fetch.sh lays MuJoCo out per platform.
if(WIN32)
  set(GM_PLATFORM "windows")
  set(GM_ARCH "x86_64")
  set(GM_LIB_PREFIX "")
  set(GM_LIB_SUFFIX ".dll")
  set_target_properties(mujoco PROPERTIES
    IMPORTED_LOCATION "${MUJOCO_DIR}/bin/mujoco.dll"
    IMPORTED_IMPLIB "${MUJOCO_DIR}/lib/mujoco.lib")
  set(GM_MUJOCO_RUNTIME "${MUJOCO_DIR}/bin/mujoco.dll")
elseif(APPLE)
  set(GM_PLATFORM "macos")
  set(GM_ARCH "universal")
  set(GM_LIB_PREFIX "lib")
  set(GM_LIB_SUFFIX ".dylib")
  file(GLOB GM_MUJOCO_DYLIB "${MUJOCO_DIR}/mujoco.framework/Versions/A/libmujoco*.dylib")
  if(NOT GM_MUJOCO_DYLIB)
    message(FATAL_ERROR "mujoco.framework not found in ${MUJOCO_DIR}: run thirdparty/fetch.sh")
  endif()
  set_target_properties(mujoco PROPERTIES IMPORTED_LOCATION "${GM_MUJOCO_DYLIB}")
  set(GM_MUJOCO_RUNTIME "${MUJOCO_DIR}/mujoco.framework")
else()
  set(GM_PLATFORM "linux")
  if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
    set(GM_ARCH "arm64")
  else()
    set(GM_ARCH "x86_64")
  endif()
  set(GM_LIB_PREFIX "lib")
  set(GM_LIB_SUFFIX ".so")
  set_target_properties(mujoco PROPERTIES
    IMPORTED_LOCATION "${MUJOCO_DIR}/lib/libmujoco.so.${MUJOCO_VERSION}"
    IMPORTED_SONAME "libmujoco.so.${MUJOCO_VERSION}")
  set(GM_MUJOCO_RUNTIME "${MUJOCO_DIR}/lib/libmujoco.so.${MUJOCO_VERSION}")
endif()

# Field tables for the spec-editing bindings, generated from the pinned mjspec.h (SPEC §5.6).
find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(GM_GEN_DIR "${CMAKE_CURRENT_BINARY_DIR}/gen")
add_custom_command(
  OUTPUT "${GM_GEN_DIR}/mjs_fields.gen.h"
  COMMAND ${CMAKE_COMMAND} -E make_directory "${GM_GEN_DIR}"
  COMMAND Python3::Interpreter "${CMAKE_CURRENT_SOURCE_DIR}/tools/gen_spec_fields.py"
          "${MUJOCO_DIR}/include/mujoco/mjspec.h" "${GM_GEN_DIR}/mjs_fields.gen.h"
  DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/tools/gen_spec_fields.py" "${MUJOCO_DIR}/include/mujoco/mjspec.h"
  COMMENT "Generating mjSpec field tables")

file(GLOB GM_SOURCES CONFIGURE_DEPENDS src/*.cpp)
add_library(godot_mujoco SHARED ${GM_SOURCES} "${GM_GEN_DIR}/mjs_fields.gen.h")
target_include_directories(godot_mujoco PRIVATE "${GM_GEN_DIR}")
target_compile_features(godot_mujoco PRIVATE cxx_std_17)
target_link_libraries(godot_mujoco PRIVATE godot::cpp mujoco)
# A MuJoCo version change must rebuild every translation unit (struct layouts change).
target_compile_definitions(godot_mujoco PRIVATE GM_MUJOCO_VERSION="${MUJOCO_VERSION}")
if(MSVC)
  target_compile_options(godot_mujoco PRIVATE /W3 /utf-8 /bigobj $<$<BOOL:${GM_DEBUG_INFO}>:/Zi>)
else()
  target_compile_options(godot_mujoco PRIVATE -Wall -Wno-unused-parameter $<$<BOOL:${GM_DEBUG_INFO}>:-g>)
endif()

# Class reference shown in the editor's help (F1), compiled into the library the editor loads.
# Release exports have no editor, so they leave it out. tools/check_docs.py keeps it complete.
if(NOT GODOTCPP_TARGET STREQUAL "template_release")
  file(GLOB GM_DOC_XML CONFIGURE_DEPENDS doc_classes/*.xml)
  target_doc_sources(godot_mujoco "${GM_DOC_XML}")
endif()

set(ADDON_BIN "${CMAKE_CURRENT_SOURCE_DIR}/addons/godot_mujoco/bin")
if(GM_PLATFORM STREQUAL "linux" AND GM_ARCH STREQUAL "arm64")
  # Its libmujoco.so has the x86_64 one's name: each Linux architecture keeps its MuJoCo in its own folder.
  set(ADDON_BIN "${ADDON_BIN}/linux_arm64")
endif()
if(APPLE)
  set(GM_RPATH "@loader_path")
else()
  set(GM_RPATH "$ORIGIN")
endif()
set_target_properties(godot_mujoco PROPERTIES
  OUTPUT_NAME "godot_mujoco.${GM_PLATFORM}.${GODOTCPP_TARGET}.${GM_ARCH}"
  PREFIX "${GM_LIB_PREFIX}"
  SUFFIX "${GM_LIB_SUFFIX}"
  LIBRARY_OUTPUT_DIRECTORY "${ADDON_BIN}"
  RUNTIME_OUTPUT_DIRECTORY "${ADDON_BIN}"            # Windows: the .dll
  ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}" # Windows: import library, kept out of the addon
  PDB_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}"
  BUILD_RPATH "${GM_RPATH}"
  INSTALL_RPATH "${GM_RPATH}"
  BUILD_WITH_INSTALL_RPATH ON
  CXX_VISIBILITY_PRESET hidden)
# Single-config generators only: the addon has one library per target, not per configuration.
foreach(cfg DEBUG RELEASE RELWITHDEBINFO MINSIZEREL)
  set_target_properties(godot_mujoco PROPERTIES
    LIBRARY_OUTPUT_DIRECTORY_${cfg} "${ADDON_BIN}"
    RUNTIME_OUTPUT_DIRECTORY_${cfg} "${ADDON_BIN}"
    ARCHIVE_OUTPUT_DIRECTORY_${cfg} "${CMAKE_CURRENT_BINARY_DIR}")
endforeach()

# Ship MuJoCo and its licence next to the extension (SPEC §11.3).
if(APPLE)
  # cp -R keeps the framework's symlinks (copy_directory would duplicate them and break its signature).
  add_custom_command(TARGET godot_mujoco POST_BUILD
    COMMAND rm -rf "${ADDON_BIN}/mujoco.framework"
    COMMAND cp -R "${GM_MUJOCO_RUNTIME}" "${ADDON_BIN}/mujoco.framework")
else()
  add_custom_command(TARGET godot_mujoco POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different "${GM_MUJOCO_RUNTIME}" "${ADDON_BIN}/")
endif()
add_custom_command(TARGET godot_mujoco POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E copy_if_different "${MUJOCO_DIR}/LICENSE" "${ADDON_BIN}/LICENSE.mujoco"
  COMMAND ${CMAKE_COMMAND} -E copy_if_different "${MUJOCO_DIR}/THIRD_PARTY_NOTICES" "${ADDON_BIN}/NOTICE.mujoco")
