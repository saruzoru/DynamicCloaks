cmake_minimum_required(VERSION 3.25)
project(DynamicCloaks VERSION 1.30.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>DLL")

set(DC_COMMONLIB_DIR "${CMAKE_CURRENT_SOURCE_DIR}/extern/CommonLibSSE-NG" CACHE PATH "CommonLibSSE-NG checkout")
set(DC_VCPKG_ROOT "$ENV{VCPKG_ROOT}" CACHE PATH "vcpkg checkout")

if(MSVC)
  file(TO_NATIVE_PATH "${DC_COMMONLIB_DIR}" DC_CLIB_NATIVE)
  file(TO_NATIVE_PATH "${CMAKE_CURRENT_SOURCE_DIR}" DC_SRC_NATIVE)
  add_compile_options(
    "/d1trimfile:${DC_CLIB_NATIVE}\\"
    "/d1trimfile:${DC_COMMONLIB_DIR}/"
  )
  if(DC_VCPKG_ROOT)
    file(TO_NATIVE_PATH "${DC_VCPKG_ROOT}" DC_PKGS_NATIVE)
    add_compile_options("/d1trimfile:${DC_PKGS_NATIVE}\\" "/d1trimfile:${DC_VCPKG_ROOT}/")
  endif()
  add_compile_options(
    "/d1trimfile:${DC_SRC_NATIVE}\\"
    "/d1trimfile:${CMAKE_CURRENT_SOURCE_DIR}/"
  )
endif()

add_library(cloth_sim STATIC
  src/face_contact.cpp
  src/torso_shell.cpp
  src/cloth_mesh.cpp
  src/cloth_sim.cpp
  src/rig_sim.cpp
  src/sheet_sim.cpp
  src/vb_handoff.cpp
)
target_include_directories(cloth_sim PUBLIC src)

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/tests/offline.cpp")
add_executable(cloak_offline tests/offline.cpp)
target_link_libraries(cloak_offline PRIVATE cloth_sim)
add_executable(turn_offline tests/turn_offline.cpp)
target_link_libraries(turn_offline PRIVATE cloth_sim)
add_executable(runtime_offline tests/runtime_offline.cpp)
target_link_libraries(runtime_offline PRIVATE cloth_sim)
add_executable(handoff_offline tests/handoff_offline.cpp)
target_link_libraries(handoff_offline PRIVATE cloth_sim)

add_executable(mv_offline tests/mv_offline.cpp src/cloak_mv.cpp)
target_include_directories(mv_offline PRIVATE src)
target_compile_definitions(mv_offline PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN)
target_link_libraries(mv_offline PRIVATE d3d11 d3dcompiler)

add_executable(guard_offline tests/guard_offline.cpp src/load_guard.cpp)
target_include_directories(guard_offline PRIVATE src)
target_compile_definitions(guard_offline PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN)

endif()

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/tests/cape_cut_offline.cpp")
add_executable(draw_offline tests/draw_offline.cpp)
target_include_directories(draw_offline PRIVATE src)
add_executable(cape_draw_offline tests/cape_draw_offline.cpp)
target_include_directories(cape_draw_offline PRIVATE src)
add_executable(collar_fit_offline tests/collar_fit_offline.cpp)
target_include_directories(collar_fit_offline PRIVATE src)
add_executable(point_fit_test tests/point_fit_test.cpp)
target_include_directories(point_fit_test PRIVATE src)
add_executable(point_text_offline tests/point_text_offline.cpp)
target_include_directories(point_text_offline PRIVATE src)
add_executable(preview_pick_offline tests/preview_pick_offline.cpp)
target_include_directories(preview_pick_offline PRIVATE src)
add_executable(cape_cut_offline tests/cape_cut_offline.cpp)
target_include_directories(cape_cut_offline PRIVATE src)

endif()

option(DC_BUILD_PLUGIN "Build the SKSE plugin (needs CommonLibSSE-NG)" ON)
if(DC_BUILD_PLUGIN)
  set(BUILD_TESTS OFF CACHE BOOL "" FORCE)
  set(ENABLE_SKYRIM_SE ON CACHE BOOL "" FORCE)
  set(ENABLE_SKYRIM_AE ON CACHE BOOL "" FORCE)
  set(ENABLE_SKYRIM_VR ON CACHE BOOL "" FORCE)
  set(COMMONLIB_ENABLE_IPO OFF CACHE BOOL "" FORCE)
  set(SKSE_SUPPORT_PATCH_SAFETY OFF CACHE BOOL "" FORCE)
  add_subdirectory("${DC_COMMONLIB_DIR}" CommonLib EXCLUDE_FROM_ALL)

  if(TARGET runtime_offline)
    target_sources(runtime_offline PRIVATE src/config.cpp)
    target_link_libraries(runtime_offline PRIVATE CommonLibSSE::CommonLibSSE)
    target_compile_definitions(runtime_offline PRIVATE DC_TEST_CONFIG NOMINMAX WIN32_LEAN_AND_MEAN)
  endif()

  add_library(DynamicCloaks SHARED
    src/main.cpp
    src/cape_export.cpp
    src/config.cpp
    src/cloak_detect.cpp
    src/vb_bridge.cpp
    src/render_hook.cpp
    src/cloak_mv.cpp
    src/mv_game.cpp
    src/shell_game.cpp
    src/world.cpp
    src/menu.cpp
    src/menu_ui.cpp
    src/preview_sim.cpp
    src/preview_draw.cpp
    src/preview_run.cpp
    src/preview_game.cpp
    src/load_guard.cpp
    src/load_guard_game.cpp
  )
  target_link_libraries(DynamicCloaks PRIVATE cloth_sim CommonLibSSE::CommonLibSSE d3d11 version)
  target_precompile_headers(DynamicCloaks PRIVATE src/pch.h)
  target_compile_definitions(DynamicCloaks PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN)
  if(MSVC)
    target_link_options(DynamicCloaks PRIVATE "/PDBALTPATH:DynamicCloaks.pdb" "/MAP:$<TARGET_FILE_DIR:DynamicCloaks>/DynamicCloaks.map")
  endif()
endif()
