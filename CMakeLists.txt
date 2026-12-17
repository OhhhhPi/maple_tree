cmake_minimum_required(VERSION 3.16)

# The version is defined once, in maple_tree.h.
file(STRINGS ${CMAKE_CURRENT_SOURCE_DIR}/maple_tree.h _mt_version
  REGEX "^#define MAPLE_TREE_VERSION_STRING")
string(REGEX MATCH "[0-9]+\\.[0-9]+\\.[0-9]+" _mt_version "${_mt_version}")
project(maple_tree VERSION ${_mt_version} LANGUAGES C)
file(STRINGS ${CMAKE_CURRENT_SOURCE_DIR}/maple_tree.h _mt_linux
  REGEX "^#define MAPLE_TREE_LINUX_VERSION")
string(REGEX MATCH "[0-9]+\\.[0-9]+" MAPLE_TREE_LINUX_VERSION "${_mt_linux}")

# Tests are built by default only when this is the top-level project, not when
# it is pulled in with add_subdirectory() or FetchContent.
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  set(MAPLE_TREE_IS_TOP_LEVEL ON)
else()
  set(MAPLE_TREE_IS_TOP_LEVEL OFF)
endif()

# ---------------------------------------------------------------------------
# Options
# ---------------------------------------------------------------------------
option(MAPLE_TREE_DEBUG
  "Build the library with CONFIG_DEBUG_MAPLE_TREE (mt_dump, mt_validate, MT_BUG_ON)" OFF)
option(MAPLE_TREE_TESTS "Build the test programs" ${MAPLE_TREE_IS_TOP_LEVEL})
option(MAPLE_TREE_SANITIZE "Build the tests with AddressSanitizer and UBSan" ON)
option(MAPLE_TREE_FETCH_URCU
  "Download and build liburcu when it is not found on the system" ON)
set(URCU_ROOT "" CACHE PATH "Install prefix of liburcu (headers and library)")
# BUILD_SHARED_LIBS (default OFF) selects a shared or a static library.

if(MAPLE_TREE_IS_TOP_LEVEL AND NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
endif()

find_package(Threads REQUIRED)
include(GNUInstallDirs)

# ---------------------------------------------------------------------------
# liburcu
# ---------------------------------------------------------------------------
find_path(URCU_INCLUDE_DIR urcu.h HINTS ${URCU_ROOT}/include)
find_library(URCU_LIBRARY NAMES urcu HINTS ${URCU_ROOT}/lib)
find_library(URCU_COMMON_LIBRARY NAMES urcu-common HINTS ${URCU_ROOT}/lib)

add_library(maple_tree_urcu INTERFACE)
if(URCU_INCLUDE_DIR AND URCU_LIBRARY AND URCU_COMMON_LIBRARY)
  set(MAPLE_TREE_URCU_EXTERNAL ON)
  message(STATUS "liburcu: ${URCU_LIBRARY}")
  target_include_directories(maple_tree_urcu INTERFACE ${URCU_INCLUDE_DIR})
  target_link_libraries(maple_tree_urcu INTERFACE ${URCU_LIBRARY} ${URCU_COMMON_LIBRARY}
    Threads::Threads)
elseif(MAPLE_TREE_FETCH_URCU)
  set(MAPLE_TREE_URCU_EXTERNAL OFF)
  message(STATUS "liburcu: not found, building userspace-rcu 0.14.0 from source")
  include(ExternalProject)
  set(URCU_PREFIX ${CMAKE_CURRENT_BINARY_DIR}/urcu)
  ExternalProject_Add(maple_tree_urcu_ext
    URL https://lttng.org/files/urcu/userspace-rcu-0.14.0.tar.bz2
    URL_HASH SHA256=ca43bf261d4d392cff20dfae440836603bf009fce24fdc9b2697d837a2239d4f
    DOWNLOAD_EXTRACT_TIMESTAMP ON
    CONFIGURE_COMMAND <SOURCE_DIR>/configure --prefix=${URCU_PREFIX}
      --disable-shared --enable-static --with-pic
    BUILD_COMMAND make
    INSTALL_COMMAND make install
    BUILD_BYPRODUCTS ${URCU_PREFIX}/lib/liburcu.a ${URCU_PREFIX}/lib/liburcu-common.a)
  file(MAKE_DIRECTORY ${URCU_PREFIX}/include)
  add_dependencies(maple_tree_urcu maple_tree_urcu_ext)
  target_include_directories(maple_tree_urcu INTERFACE ${URCU_PREFIX}/include)
  target_link_libraries(maple_tree_urcu INTERFACE ${URCU_PREFIX}/lib/liburcu.a
    ${URCU_PREFIX}/lib/liburcu-common.a Threads::Threads)
else()
  message(FATAL_ERROR "liburcu not found: install liburcu-dev, set URCU_ROOT, "
    "or enable MAPLE_TREE_FETCH_URCU")
endif()

# ---------------------------------------------------------------------------
# Library
# ---------------------------------------------------------------------------
add_library(maple_tree maple_tree.c)
add_library(maple_tree::maple_tree ALIAS maple_tree)
target_include_directories(maple_tree PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
target_link_libraries(maple_tree PUBLIC maple_tree_urcu)
# GNU C: statement expressions and typeof in the implementation.  PIC so that
# the static library can be linked into shared objects.
set_target_properties(maple_tree PROPERTIES
  C_STANDARD 11 C_EXTENSIONS ON
  POSITION_INDEPENDENT_CODE ON
  VERSION ${PROJECT_VERSION}
  SOVERSION ${PROJECT_VERSION_MAJOR}.${PROJECT_VERSION_MINOR})
target_compile_options(maple_tree PRIVATE -Wall)
if(MAPLE_TREE_DEBUG)
  target_compile_definitions(maple_tree PUBLIC CONFIG_DEBUG_MAPLE_TREE)
endif()

# ---------------------------------------------------------------------------
# Tests
# ---------------------------------------------------------------------------
if(MAPLE_TREE_TESTS)
  enable_testing()

  # The tests rely on assert(); never let the build type define NDEBUG.
  set(MAPLE_TEST_FLAGS -UNDEBUG)
  if(MAPLE_TREE_SANITIZE)
    list(APPEND MAPLE_TEST_FLAGS
      -fsanitize=address,undefined -fno-omit-frame-pointer)
  endif()

  # The kernel test-suite.  tests/maple.c includes maple_tree.c itself (it
  # calls internal functions) and then tests/test_maple_tree.c.
  add_executable(maple_test tests/maple.c)
  target_link_libraries(maple_test PRIVATE maple_tree_urcu)
  set_target_properties(maple_test PROPERTIES C_STANDARD 11 C_EXTENSIONS ON)
  target_compile_options(maple_test PRIVATE -Wall ${MAPLE_TEST_FLAGS})
  target_link_options(maple_test PRIVATE ${MAPLE_TEST_FLAGS})
  add_test(NAME maple_test COMMAND maple_test)
  # A failed check prints "BUG at" and aborts; leaked nodes print
  # "nr_allocated = N" at exit; the exit status is checked as well.
  set_tests_properties(maple_test PROPERTIES
    FAIL_REGULAR_EXPRESSION "BUG at|WARN at|WARNING at|nr_allocated = ")

  # The library used through maple_tree.h only, as a program would.
  add_executable(api_test tests/api_test.c)
  target_link_libraries(api_test PRIVATE maple_tree::maple_tree)
  set_target_properties(api_test PROPERTIES C_STANDARD 11 C_EXTENSIONS ON)
  target_compile_options(api_test PRIVATE -Wall ${MAPLE_TEST_FLAGS})
  target_link_options(api_test PRIVATE ${MAPLE_TEST_FLAGS})
  add_test(NAME api_test COMMAND api_test)

  # Randomised operations checked against a model, in the shipped
  # configuration, for every combination of tree flags.
  add_executable(stress_test tests/stress_test.c)
  target_link_libraries(stress_test PRIVATE maple_tree::maple_tree)
  set_target_properties(stress_test PROPERTIES C_STANDARD 11 C_EXTENSIONS ON)
  target_compile_options(stress_test PRIVATE -Wall ${MAPLE_TEST_FLAGS})
  target_link_options(stress_test PRIVATE ${MAPLE_TEST_FLAGS})
  add_test(NAME stress_test COMMAND stress_test)
endif()

# ---------------------------------------------------------------------------
# Installation: library, header, CMake package and pkg-config file
# ---------------------------------------------------------------------------
# The installed package refers to liburcu where it was found, so installing
# needs a liburcu that stays in place: a system one or URCU_ROOT.
if(MAPLE_TREE_URCU_EXTERNAL)
  set(_mt_install_default ${MAPLE_TREE_IS_TOP_LEVEL})
else()
  set(_mt_install_default OFF)
endif()
option(MAPLE_TREE_INSTALL "Generate the install target" ${_mt_install_default})

if(MAPLE_TREE_INSTALL)
  if(NOT MAPLE_TREE_URCU_EXTERNAL)
    message(FATAL_ERROR "MAPLE_TREE_INSTALL needs an installed liburcu "
      "(system package or URCU_ROOT), not the one built by MAPLE_TREE_FETCH_URCU")
  endif()
  include(CMakePackageConfigHelpers)
  set(_mt_cmake_dir ${CMAKE_INSTALL_LIBDIR}/cmake/maple_tree)

  install(TARGETS maple_tree maple_tree_urcu EXPORT maple_treeTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
  install(FILES maple_tree.h DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
  install(FILES LICENSE README.md README.zh-CN.md CHANGELOG.md
    DESTINATION ${CMAKE_INSTALL_DOCDIR})
  install(EXPORT maple_treeTargets NAMESPACE maple_tree::
    DESTINATION ${_mt_cmake_dir})

  configure_package_config_file(cmake/maple_treeConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/maple_treeConfig.cmake
    INSTALL_DESTINATION ${_mt_cmake_dir})
  # 0.x releases may change the API in any minor version.
  write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/maple_treeConfigVersion.cmake
    COMPATIBILITY SameMinorVersion)
  install(FILES ${CMAKE_CURRENT_BINARY_DIR}/maple_treeConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/maple_treeConfigVersion.cmake
    DESTINATION ${_mt_cmake_dir})

  configure_file(cmake/maple_tree.pc.in
    ${CMAKE_CURRENT_BINARY_DIR}/maple_tree.pc @ONLY)
  install(FILES ${CMAKE_CURRENT_BINARY_DIR}/maple_tree.pc
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/pkgconfig)
endif()
