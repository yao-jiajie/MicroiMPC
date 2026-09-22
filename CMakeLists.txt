# microi_mpc - Real-time position-level MPC for JBT C12A Copyright (c) 2026
# Micro-I
#
# Engineering conventions follow microi_ruckig (MIR).

cmake_minimum_required(VERSION 3.18)

project(microi_mpc VERSION 0.4.0 LANGUAGES CXX)

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_CONFIGURATION_TYPES AND NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

# --- Build options ---
option(MICROI_MPC_BUILD_TESTS "Build unit tests" ON)
option(MICROI_MPC_BUILD_EXAMPLES "Build examples" ON)
option(MICROI_MPC_BUILD_PYTHON_MODULE "Build Python wrapper with pybind11" OFF)
option(MICROI_MPC_INSTALL_CPP
       "Install C++ library/headers (also when building Python module)" OFF
)
option(
    MICROI_MPC_BUILD_VIZ
    "Build the offline OSG scene viewer (needs MORA built with INCLUDE_OSG=ON)"
    ON
)
option(MICROI_MPC_ENABLE_SANITIZERS "Enable ASan and UBSan" OFF)
option(
    MICROI_MPC_BUNDLE_RUNTIME_LIBS
    "Copy MORA/OSQP and non-distro shared deps next to the Python module (local wheels)"
    OFF
)

# --- Dependencies ---
#
# MORA and microi_ruckig are hard requirements: the robot model, the collision /
# CBF geometry and the MIR reference trajectory all go through them, so a build
# without them would not be the same product. There is deliberately no option to
# turn either off -- an unconditional dependency is one code path instead of two.
find_package(Eigen3 3.4 REQUIRED)

# --- Third-party QP solvers --------------------------------------------------
#
# OSQP and Clarabel are vendored under thirdparty/ so a fresh clone builds
# without system packages or network. OSQP is built static (no runtime .so to
# bundle); Clarabel is a Rust static library built through cargo against the
# committed vendor/ tree. Set MICROI_MPC_USE_BUNDLED_DEPS=OFF to go back to
# system packages (find_package(osqp), MICROI_MPC_CLARABEL_DIR).
option(MICROI_MPC_USE_BUNDLED_DEPS
       "Build OSQP/Clarabel from the in-tree thirdparty/ trees" ON
)
set(_MICROI_MPC_BUNDLED_OSQP "${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/osqp")
set(_MICROI_MPC_BUNDLED_CLARABEL
    "${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/Clarabel.cpp"
)

if(MICROI_MPC_USE_BUNDLED_DEPS AND EXISTS "${_MICROI_MPC_BUNDLED_OSQP}/CMakeLists.txt")
    set(OSQP_BUILD_SHARED_LIB OFF CACHE BOOL "" FORCE)
    set(OSQP_BUILD_STATIC_LIB ON CACHE BOOL "" FORCE)
    set(OSQP_BUILD_DEMO_EXE OFF CACHE BOOL "" FORCE)
    set(OSQP_BUILD_UNITTESTS OFF CACHE BOOL "" FORCE)
    # OSQP pulls QDLDL v0.1.8 with FetchContent; point it at the vendored copy
    # so configuring never touches the network.
    set(FETCHCONTENT_SOURCE_DIR_QDLDL
        "${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/qdldl"
        CACHE PATH "Vendored QDLDL for the bundled OSQP build" FORCE
    )
    add_subdirectory("${_MICROI_MPC_BUNDLED_OSQP}" EXCLUDE_FROM_ALL)
    if(NOT TARGET osqp::osqp)
        if(TARGET osqpstatic)
            add_library(osqp::osqp ALIAS osqpstatic)
        elseif(TARGET osqp)
            add_library(osqp::osqp ALIAS osqp)
        else()
            message(FATAL_ERROR "microi_mpc: bundled osqp built no usable target")
        endif()
    endif()
    message(STATUS "microi_mpc: using bundled OSQP")
else()
    find_package(osqp REQUIRED)
    # vcpkg OSQP 1.0 often exports only osqp::osqpstatic; the official
    # prefix may export osqp::osqp. Keep one link name.
    if(NOT TARGET osqp::osqp)
        if(TARGET osqp::osqpstatic)
            add_library(osqp::osqp ALIAS osqp::osqpstatic)
        elseif(TARGET osqp::osqpshared)
            add_library(osqp::osqp ALIAS osqp::osqpshared)
        else()
            message(
                FATAL_ERROR "microi_mpc: osqp found but no usable imported target"
            )
        endif()
    endif()
endif()
find_package(Threads REQUIRED)
find_package(MORA REQUIRED)

target_compile_definitions(Eigen3::Eigen INTERFACE EIGEN_MPL2_ONLY)

# --- Clarabel QP backend (required; see docs/clarabel.md) ---
#
# The solver is a C++ wrapper over the Rust Clarabel crate. The vendored tree
# ships the generated headers and a `cargo vendor` of every locked crate, so
# building it needs only `cargo build --release --locked` in rust_wrapper/ --
# no cbindgen, no network. The runtime selects the backend through
# MpcConfig::qp_backend; both solvers are always compiled in. A system
# Clarabel.cpp tree still works through MICROI_MPC_CLARABEL_DIR when
# MICROI_MPC_USE_BUNDLED_DEPS=OFF.
set(MICROI_MPC_CLARABEL_DIR
    "${_MICROI_MPC_BUNDLED_CLARABEL}"
    CACHE PATH "Clarabel.cpp source tree (with rust_wrapper/ and Clarabel.rs)"
)
if(NOT MICROI_MPC_CLARABEL_DIR AND MICROI_MPC_USE_BUNDLED_DEPS)
    set(MICROI_MPC_CLARABEL_DIR "${_MICROI_MPC_BUNDLED_CLARABEL}")
endif()
if(NOT EXISTS "${MICROI_MPC_CLARABEL_DIR}/rust_wrapper/Cargo.toml")
    message(
        FATAL_ERROR
            "microi_mpc: Clarabel sources not found. Point "
            "MICROI_MPC_CLARABEL_DIR at a Clarabel.cpp tree with rust_wrapper/, "
            "or keep MICROI_MPC_USE_BUNDLED_DEPS=ON for the in-tree copy."
    )
endif()
find_program(CARGO_EXECUTABLE cargo)
find_program(RUSTC_EXECUTABLE rustc)
if(NOT CARGO_EXECUTABLE)
    message(
        FATAL_ERROR
            "microi_mpc: Clarabel needs the Rust toolchain (rustc >= 1.70). "
            "Install it (https://rustup.rs) and re-run cmake."
    )
endif()
if(RUSTC_EXECUTABLE)
    execute_process(
        COMMAND ${RUSTC_EXECUTABLE} --version
        OUTPUT_VARIABLE _MICROI_MPC_RUSTC_VERSION
        OUTPUT_STRIP_TRAILING_WHITESPACE
    )
    if(_MICROI_MPC_RUSTC_VERSION MATCHES "rustc ([0-9]+)\\.([0-9]+)")
        if(CMAKE_MATCH_1 EQUAL 0 OR (CMAKE_MATCH_1 EQUAL 1
                                     AND CMAKE_MATCH_2 LESS 70)
        )
            message(
                FATAL_ERROR
                    "microi_mpc: Clarabel needs rustc >= 1.70, found "
                    "${_MICROI_MPC_RUSTC_VERSION}"
            )
        endif()
    endif()
    message(STATUS "microi_mpc: ${_MICROI_MPC_RUSTC_VERSION} for Clarabel")
endif()
if(EXISTS "${MICROI_MPC_CLARABEL_DIR}/rust_wrapper/vendor")
    message(STATUS "microi_mpc: Clarabel Rust deps are vendored (offline build)")
endif()
if(CMAKE_BUILD_TYPE MATCHES "[Rr]elease")
    set(MICROI_MPC_CLARABEL_CARGO_FLAGS --release)
    set(MICROI_MPC_CLARABEL_LIB_DIR
        "${MICROI_MPC_CLARABEL_DIR}/rust_wrapper/target/release"
    )
else()
    set(MICROI_MPC_CLARABEL_CARGO_FLAGS "")
    set(MICROI_MPC_CLARABEL_LIB_DIR
        "${MICROI_MPC_CLARABEL_DIR}/rust_wrapper/target/debug"
    )
endif()
add_custom_target(
    microi_mpc_clarabel_cargo
    COMMAND ${CARGO_EXECUTABLE} build ${MICROI_MPC_CLARABEL_CARGO_FLAGS}
            --locked
    WORKING_DIRECTORY "${MICROI_MPC_CLARABEL_DIR}/rust_wrapper"
    # Ninja needs the produced archive declared, or a tree without a previous
    # cargo run (an sdist, a fresh clone) fails with "missing and no known
    # rule to make it" on the link step.
    BYPRODUCTS "${MICROI_MPC_CLARABEL_LIB_DIR}/libclarabel_c.a"
    COMMENT "Building the Clarabel Rust static library"
    VERBATIM
)
add_library(microi_mpc_clarabel STATIC IMPORTED GLOBAL)
set_target_properties(
    microi_mpc_clarabel
    PROPERTIES IMPORTED_LOCATION
               "${MICROI_MPC_CLARABEL_LIB_DIR}/libclarabel_c.a"
)
add_dependencies(microi_mpc_clarabel microi_mpc_clarabel_cargo)
target_include_directories(
    microi_mpc_clarabel INTERFACE "${MICROI_MPC_CLARABEL_DIR}/include"
)
target_link_libraries(
    microi_mpc_clarabel INTERFACE Threads::Threads ${CMAKE_DL_LIBS} m
)

if(MICROI_MPC_BUILD_VIZ)
    get_target_property(_mora_includes MORA::MORA INTERFACE_INCLUDE_DIRECTORIES)
    find_file(MICROI_MPC_MORA_OSG_HEADER
              NAMES mora/tools/osg_helper/osg_helper.h HINTS ${_mora_includes}
                                                             NO_CACHE
    )
    if(NOT MICROI_MPC_MORA_OSG_HEADER)
        message(
            FATAL_ERROR
                "microi_mpc: MICROI_MPC_BUILD_VIZ=ON but the installed MORA has "
                "no OSG visualization headers. Rebuild MORA with -DINCLUDE_OSG=ON "
                "(needs libopenscenegraph-dev) and reinstall it."
        )
    endif()
    find_package(
        OpenSceneGraph REQUIRED COMPONENTS osgViewer osgGA osgText osgDB
                                           osgUtil
    )
    message(STATUS "microi_mpc: building the offline OSG scene viewer")
endif()

# Agilebot realtime client: TCP :5604 / UDP :5605 by default. nng is still
# linked for optional use_rpc (ws://:5600). Prefer a system nng, otherwise
# fetch v1.8. The TCP/UDP path is POSIX sockets.
find_package(nng CONFIG QUIET)
if(NOT TARGET nng::nng AND NOT TARGET nng)
    find_path(NNG_INCLUDE_DIR nng/nng.h)
    find_library(NNG_LIBRARY nng)
    if(NNG_INCLUDE_DIR AND NNG_LIBRARY)
        add_library(nng::nng UNKNOWN IMPORTED)
        set_target_properties(
            nng::nng
            PROPERTIES IMPORTED_LOCATION "${NNG_LIBRARY}"
                       INTERFACE_INCLUDE_DIRECTORIES "${NNG_INCLUDE_DIR}"
        )
    endif()
endif()
if(NOT TARGET nng::nng AND NOT TARGET nng)
    include(FetchContent)
    set(NNG_TESTS OFF CACHE BOOL "" FORCE)
    set(NNG_TOOLS OFF CACHE BOOL "" FORCE)
    set(NNG_ENABLE_NNGCAT OFF CACHE BOOL "" FORCE)
    set(NNG_ENABLE_TLS OFF CACHE BOOL "" FORCE)
    fetchcontent_declare(
        nng GIT_REPOSITORY https://github.com/nanomsg/nng.git GIT_TAG v1.8.0
    )
    fetchcontent_makeavailable(nng)
endif()
if(TARGET nng::nng)
    set(MICROI_MPC_NNG nng::nng)
elseif(TARGET nng)
    set(MICROI_MPC_NNG nng)
else()
    message(FATAL_ERROR "microi_mpc: nng is required for the Agilebot client "
                        "(install libnng-dev or allow FetchContent)"
    )
endif()

find_package(microi_ruckig 1.3 REQUIRED)
# MIR exports only the shared target; keep a stable alias so the link lines
# below do not depend on how MIR was packaged.
if(NOT TARGET microi_ruckig::microi_ruckig)
    if(TARGET microi_ruckig::microi_ruckig_shared)
        add_library(
            microi_ruckig::microi_ruckig ALIAS
            microi_ruckig::microi_ruckig_shared
        )
    else()
        message(FATAL_ERROR "microi_mpc: microi_ruckig found but no usable "
                            "imported target"
        )
    endif()
endif()

if(MICROI_MPC_BUILD_PYTHON_MODULE)
    set(PYBIND11_FINDPYTHON ON)
    find_package(Python REQUIRED COMPONENTS Interpreter Development.Module)
    # Prefer the pybind11 that belongs to the active Python environment
    # (pip/scikit-build), then fall back to system packages.
    if(NOT pybind11_DIR OR pybind11_DIR STREQUAL "pybind11_DIR-NOTFOUND")
        unset(pybind11_DIR CACHE)
        execute_process(
            COMMAND "${Python_EXECUTABLE}" -c
                    "import pybind11; print(pybind11.get_cmake_dir())"
            OUTPUT_VARIABLE _MICROI_MPC_PYBIND11_DIR
            OUTPUT_STRIP_TRAILING_WHITESPACE
            RESULT_VARIABLE _MICROI_MPC_PYBIND11_STATUS
            ERROR_VARIABLE _MICROI_MPC_PYBIND11_ERROR
        )
        if(_MICROI_MPC_PYBIND11_STATUS EQUAL 0
           AND EXISTS "${_MICROI_MPC_PYBIND11_DIR}"
        )
            set(pybind11_DIR "${_MICROI_MPC_PYBIND11_DIR}"
                CACHE PATH "pybind11 CMake package directory" FORCE
            )
            message(STATUS "microi_mpc: using pybind11 from ${pybind11_DIR}")
        else()
            message(
                WARNING
                    "microi_mpc: failed to locate pip pybind11 via Python "
                    "(${_MICROI_MPC_PYBIND11_STATUS}): ${_MICROI_MPC_PYBIND11_ERROR}"
            )
        endif()
    endif()
    find_package(pybind11 3.0.4 CONFIG REQUIRED)
endif()

if(MICROI_MPC_ENABLE_SANITIZERS)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        add_compile_options(
            -fsanitize=address,undefined -fno-omit-frame-pointer
        )
        add_link_options(-fsanitize=address,undefined)
    endif()
endif()

# --- Source list ---
set(MICROI_MPC_SOURCES
    src/error.cpp
    src/types.cpp
    src/robot_model/robot_model_adapter.cpp
    src/robot_model/jbt_c12a_limits.cpp
    src/robot_model/joint_limit.cpp
    src/estimation/state_estimator.cpp
    src/estimation/delay_estimate.cpp
    src/reference/reference_buffer.cpp
    src/reference/mir_p2p.cpp
    src/reference/trajectory_csv.cpp
    src/reference/regulate_setpoint.cpp
    src/reference/nominal_reference.cpp
    src/reference/nominal_source.cpp
    src/reference/mir_realtime_source.cpp
    src/reference/target_reference.cpp
    src/mpc/mpc_solver.cpp
    src/mpc/osqp_solver.cpp
    src/mpc/clarabel_solver.cpp
    src/cbf/cbf_constraint_builder.cpp
    src/cbf/cbf_row.cpp
    src/safety/safety_limiter.cpp
    src/safety/analytic_limits.cpp
    src/runtime/microi_mpc.cpp
    src/collision/scene_loader.cpp
    src/collision/collision_query.cpp
    src/collision/dynamic_obstacles.cpp
    src/planner/cell_planner_base.cpp
    src/planner/workspace_planner.cpp
    src/planner/rrt_planner.cpp
    src/planner/rrt_walk.cpp
    src/transport/agilebot_codec.cpp
    src/transport/agilebot_client.cpp
    src/runtime/realtime_loop.cpp
)

set(MICROI_MPC_LINK_LIBS Eigen3::Eigen osqp::osqp Threads::Threads MORA::MORA
                         microi_ruckig::microi_ruckig microi_mpc_clarabel
)

# --- Shared library ---
add_library(microi_mpc_shared SHARED ${MICROI_MPC_SOURCES})
add_library(microi_mpc::microi_mpc ALIAS microi_mpc_shared)
target_compile_definitions(
    microi_mpc_shared PUBLIC EIGEN_MPL2_ONLY
)
target_include_directories(
    microi_mpc_shared
    PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
           $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_link_libraries(
    microi_mpc_shared PUBLIC ${MICROI_MPC_LINK_LIBS} PRIVATE ${MICROI_MPC_NNG}
)
set_target_properties(microi_mpc_shared PROPERTIES OUTPUT_NAME microi_mpc)

# --- Static library ---
add_library(microi_mpc_static STATIC ${MICROI_MPC_SOURCES})
target_compile_definitions(
    microi_mpc_static PUBLIC EIGEN_MPL2_ONLY
)
target_include_directories(
    microi_mpc_static
    PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
           $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_link_libraries(
    microi_mpc_static PUBLIC ${MICROI_MPC_LINK_LIBS} PRIVATE ${MICROI_MPC_NNG}
)
set_target_properties(microi_mpc_static PROPERTIES OUTPUT_NAME microi_mpc)

# --- Python bindings ---
if(MICROI_MPC_BUILD_PYTHON_MODULE)
    pybind11_add_module(microi_mpc_python src/bindings.cpp)
    target_compile_definitions(microi_mpc_python PRIVATE EIGEN_MPL2_ONLY)
    target_link_libraries(
        microi_mpc_python PRIVATE microi_mpc_static ${MICROI_MPC_NNG}
    )
    target_include_directories(
        microi_mpc_python PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include
    )

    # Prefer libraries shipped beside the extension (see BUNDLE_RUNTIME_LIBS).
    set_target_properties(
        microi_mpc_python
        PROPERTIES OUTPUT_NAME microi_mpc
                   INSTALL_RPATH "$ORIGIN"
                   BUILD_RPATH "$ORIGIN"
                   INSTALL_RPATH_USE_LINK_PATH TRUE
                   BUILD_WITH_INSTALL_RPATH FALSE
                   SKIP_BUILD_RPATH FALSE
    )

    # --- Stub generate (POST_BUILD), same layout as microi_ruckig ---
    # Wheel root gets microi_mpc*.so plus a stub-only package
    # microi_mpc/__init__.pyi for IDE completion (PEP 561).
    set(MICROI_MPC_STUB_GEN_SCRIPT
        "${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_stubs_with_docs.py"
    )
    set(MICROI_MPC_STUB_OUTPUT_DIR "${CMAKE_CURRENT_BINARY_DIR}/stubs")
    set(MICROI_MPC_MODULE_DIR $<TARGET_FILE_DIR:microi_mpc_python>)

    # Stubgen imports the extension; make sure MORA/OSQP/MIR are visible before
    # the install-time bundler copies them next to the .so.
    set(_MICROI_MPC_STUB_LIB_DIRS "")
    foreach(_tgt IN ITEMS MORA::MORA osqp::osqp osqp::osqpshared
                          microi_ruckig::microi_ruckig
    )
        if(TARGET "${_tgt}")
            get_target_property(_stub_loc "${_tgt}" IMPORTED_LOCATION)
            if(NOT _stub_loc)
                get_target_property(
                    _stub_loc "${_tgt}" IMPORTED_LOCATION_RELEASE
                )
            endif()
            if(NOT _stub_loc)
                get_target_property(
                    _stub_loc "${_tgt}" IMPORTED_LOCATION_NOCONFIG
                )
            endif()
            if(_stub_loc)
                get_filename_component(_stub_dir "${_stub_loc}" DIRECTORY)
                list(APPEND _MICROI_MPC_STUB_LIB_DIRS "${_stub_dir}")
            endif()
        endif()
    endforeach()
    list(REMOVE_DUPLICATES _MICROI_MPC_STUB_LIB_DIRS)
    string(JOIN ":" _MICROI_MPC_STUB_LD_PATH ${_MICROI_MPC_STUB_LIB_DIRS})

    add_custom_command(
        TARGET microi_mpc_python
        POST_BUILD
        COMMAND
            ${CMAKE_COMMAND} -E env
            "MICROI_MPC_MODULE_DIR=${MICROI_MPC_MODULE_DIR}"
            "LD_LIBRARY_PATH=${_MICROI_MPC_STUB_LD_PATH}:$ENV{LD_LIBRARY_PATH}"
            ${Python_EXECUTABLE} ${MICROI_MPC_STUB_GEN_SCRIPT} microi_mpc
            ${MICROI_MPC_STUB_OUTPUT_DIR}
        COMMENT "Generating Python stub files..."
        VERBATIM
    )

    # scikit-build-core installs into the wheel root.
    install(TARGETS microi_mpc_python LIBRARY DESTINATION .
            RUNTIME DESTINATION .
    )
    install(DIRECTORY ${MICROI_MPC_STUB_OUTPUT_DIR}/microi_mpc/
            DESTINATION microi_mpc FILES_MATCHING PATTERN "*.pyi"
    )

    if(MICROI_MPC_BUNDLE_RUNTIME_LIBS)
        set(_MICROI_MPC_BUNDLE_ROOTS "")

        # Helper: resolve IMPORTED_LOCATION(_<CONFIG>) for a shared imported target.
        function(_microi_mpc_imported_location out_var target_name)
            set(_loc "")
            if(TARGET "${target_name}")
                get_target_property(_loc "${target_name}" IMPORTED_LOCATION)
                if(NOT _loc)
                    get_target_property(
                        _loc "${target_name}" IMPORTED_LOCATION_RELEASE
                    )
                endif()
                if(NOT _loc)
                    get_target_property(
                        _loc "${target_name}" IMPORTED_LOCATION_NOCONFIG
                    )
                endif()
                if(NOT _loc)
                    get_target_property(
                        _loc "${target_name}"
                        IMPORTED_LOCATION_${CMAKE_BUILD_TYPE}
                    )
                endif()
            endif()
            set(${out_var} "${_loc}" PARENT_SCOPE)
        endfunction()

        _microi_mpc_imported_location(_mora_lib MORA::MORA)
        if(_mora_lib)
            list(APPEND _MICROI_MPC_BUNDLE_ROOTS "${_mora_lib}")
        else()
            message(
                WARNING
                    "microi_mpc: MICROI_MPC_BUNDLE_RUNTIME_LIBS=ON but MORA::MORA "
                    "location was not found"
            )
        endif()

        _microi_mpc_imported_location(_osqp_lib osqp::osqp)
        if(NOT _osqp_lib AND TARGET osqp::osqpshared)
            _microi_mpc_imported_location(_osqp_lib osqp::osqpshared)
        endif()
        if(_osqp_lib AND NOT _osqp_lib MATCHES "\\.(a|lib)$")
            list(APPEND _MICROI_MPC_BUNDLE_ROOTS "${_osqp_lib}")
        endif()

        if(_MICROI_MPC_BUNDLE_ROOTS)
            # Prefer the active Python used by pybind11 / scikit-build.
            if(NOT Python_EXECUTABLE)
                find_package(Python REQUIRED COMPONENTS Interpreter)
            endif()
            set(_bundle_script
                "${CMAKE_CURRENT_SOURCE_DIR}/scripts/bundle_runtime_libs.py"
            )
            set(_roots_args "")
            foreach(_root IN LISTS _MICROI_MPC_BUNDLE_ROOTS)
                string(APPEND _roots_args " \"${_root}\"")
            endforeach()
            message(
                STATUS
                    "microi_mpc: bundling runtime libs into Python package:${_roots_args}"
            )
            install(
                CODE "
          execute_process(
            COMMAND \"${Python_EXECUTABLE}\" \"${_bundle_script}\"
                    --dest \"\${CMAKE_INSTALL_PREFIX}\"
                    --roots ${_roots_args}
            RESULT_VARIABLE _bundle_status
            ERROR_VARIABLE _bundle_error
            OUTPUT_VARIABLE _bundle_output
            OUTPUT_STRIP_TRAILING_WHITESPACE
            ERROR_STRIP_TRAILING_WHITESPACE)
          message(STATUS \"\${_bundle_output}\")
          if(NOT _bundle_status EQUAL 0)
            message(FATAL_ERROR
              \"Failed to bundle runtime libraries (status=\${_bundle_status}):\n\${_bundle_error}\")
          endif()
        "
            )
        else()
            message(
                WARNING
                    "microi_mpc: MICROI_MPC_BUNDLE_RUNTIME_LIBS=ON but no root .so found"
            )
        endif()
    endif()
endif()

# --- Install C++ package (skipped for scikit-build Python wheels by default)
# ---
if(NOT MICROI_MPC_BUILD_PYTHON_MODULE OR MICROI_MPC_INSTALL_CPP)
    install(
        TARGETS microi_mpc_shared microi_mpc_static
        EXPORT MicroiMPCTargets
        RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
        LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
        ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    )
    install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})

    install(EXPORT MicroiMPCTargets FILE MicroiMPCTargets.cmake
            NAMESPACE microi_mpc::
            DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/microi_mpc
    )

    configure_package_config_file(
        "${CMAKE_CURRENT_SOURCE_DIR}/cmake/microi_mpc-config.cmake.in"
        "${CMAKE_CURRENT_BINARY_DIR}/microi_mpc-config.cmake"
        INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/microi_mpc
    )
    write_basic_package_version_file(
        "${CMAKE_CURRENT_BINARY_DIR}/microi_mpc-config-version.cmake"
        VERSION ${PROJECT_VERSION} COMPATIBILITY SameMajorVersion
    )
    install(FILES "${CMAKE_CURRENT_BINARY_DIR}/microi_mpc-config.cmake"
                  "${CMAKE_CURRENT_BINARY_DIR}/microi_mpc-config-version.cmake"
            DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/microi_mpc
    )
endif()

# --- CPack (mirrors MicroiRuckig) ---
# The package ships the C++ SDK (shared/static lib, headers, CMake package
# files), i.e. the install() rules above. Configure without the Python module
# (the default) or with -DMICROI_MPC_INSTALL_CPP=ON, then from the build
# directory:
#   cpack              -> TGZ + DEB
#   cpack -G DEB       -> Debian package only
set(CPACK_PACKAGE_NAME "microi_mpc")
set(CPACK_PACKAGE_VENDOR "Micro-I")
set(CPACK_PACKAGE_DESCRIPTION_SUMMARY
    "Window jerk MPC with tracking-layer CBF for hand-eye joint-space motion (JBT C12A)"
)
set(CPACK_PACKAGE_DESCRIPTION
    "microi_mpc: stoppable-goal regulation (SGR) with CBF, shipping 1 ms "
    "joint position streams to the Agilebot GBT C12A over the realtime protocol."
)
set(CPACK_PACKAGE_CONTACT "zhaowen.zhang@micro-i.com.cn")
set(CPACK_PACKAGE_VERSION "${PROJECT_VERSION}")
set(CPACK_PACKAGE_FILE_NAME
    "${CPACK_PACKAGE_NAME}-${CPACK_PACKAGE_VERSION}-${CMAKE_SYSTEM_NAME}-${CMAKE_SYSTEM_PROCESSOR}"
)
set(CPACK_DEBIAN_PACKAGE_SECTION "science")
set(CPACK_DEBIAN_PACKAGE_PRIORITY "optional")
set(CPACK_ARCHIVE_COMPONENT_INSTALL OFF)

if(WIN32)
    set(CPACK_PACKAGING_INSTALL_PREFIX "/")
    set(CPACK_GENERATOR "ZIP")
elseif(APPLE)
    set(CPACK_PACKAGING_INSTALL_PREFIX "${CMAKE_INSTALL_PREFIX}")
    set(CPACK_GENERATOR "TGZ;DragNDrop")
else()
    set(CPACK_PACKAGING_INSTALL_PREFIX "${CMAKE_INSTALL_PREFIX}")
    set(CPACK_GENERATOR "TGZ;DEB")
endif()

include(CPack)

# --- Tests ---
if(MICROI_MPC_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

# --- Examples ---
if(MICROI_MPC_BUILD_EXAMPLES)
    add_subdirectory(example)
endif()
