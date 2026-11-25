cmake_minimum_required(VERSION 3.17)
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
set_target_properties(mujoco PROPERTIES
  IMPORTED_LOCATION "${MUJOCO_DIR}/lib/libmujoco.so.${MUJOCO_VERSION}"
  IMPORTED_SONAME "libmujoco.so.${MUJOCO_VERSION}"
  INTERFACE_INCLUDE_DIRECTORIES "${MUJOCO_DIR}/include")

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
target_compile_options(godot_mujoco PRIVATE -Wall -Wno-unused-parameter $<$<BOOL:${GM_DEBUG_INFO}>:-g>)

# Class reference shown in the editor's help (F1), compiled into the library the editor loads.
# Release exports have no editor, so they leave it out. tools/check_docs.py keeps it complete.
if(NOT GODOTCPP_TARGET STREQUAL "template_release")
  file(GLOB GM_DOC_XML CONFIGURE_DEPENDS doc_classes/*.xml)
  target_doc_sources(godot_mujoco "${GM_DOC_XML}")
endif()

set(ADDON_BIN "${CMAKE_CURRENT_SOURCE_DIR}/addons/godot_mujoco/bin")
set_target_properties(godot_mujoco PROPERTIES
  OUTPUT_NAME "godot_mujoco.linux.${GODOTCPP_TARGET}.x86_64"
  PREFIX "lib"
  LIBRARY_OUTPUT_DIRECTORY "${ADDON_BIN}"
  BUILD_RPATH "$ORIGIN"
  INSTALL_RPATH "$ORIGIN"
  BUILD_WITH_INSTALL_RPATH ON
  CXX_VISIBILITY_PRESET hidden)

# Ship libmujoco and its licence next to the extension (SPEC §11.3).
add_custom_command(TARGET godot_mujoco POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E copy_if_different "${MUJOCO_DIR}/lib/libmujoco.so.${MUJOCO_VERSION}" "${ADDON_BIN}/"
  COMMAND ${CMAKE_COMMAND} -E copy_if_different "${MUJOCO_DIR}/LICENSE" "${ADDON_BIN}/LICENSE.mujoco"
  COMMAND ${CMAKE_COMMAND} -E copy_if_different "${MUJOCO_DIR}/THIRD_PARTY_NOTICES" "${ADDON_BIN}/NOTICE.mujoco")
