# Native solver dependency; does not link OCS2 or its adapters.
set(MICROI_MPC_HPIPM_ROOT "" CACHE PATH "HPIPM/BLASFEO installation prefix")
set(_hpipm_hints "${MICROI_MPC_HPIPM_ROOT}"
    "${CMAKE_CURRENT_LIST_DIR}/../build-deps/ocs2-test/install")
find_path(HPIPM_INCLUDE_DIR hpipm_d_ocp_qp.h HINTS ${_hpipm_hints} PATH_SUFFIXES include)
find_path(BLASFEO_INCLUDE_DIR blasfeo_common.h HINTS ${_hpipm_hints} PATH_SUFFIXES include)
find_library(HPIPM_LIBRARY NAMES hpipm HINTS ${_hpipm_hints} PATH_SUFFIXES lib lib64)
find_library(BLASFEO_LIBRARY NAMES blasfeo HINTS ${_hpipm_hints} PATH_SUFFIXES lib lib64)
include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(HPIPM REQUIRED_VARS HPIPM_INCLUDE_DIR BLASFEO_INCLUDE_DIR HPIPM_LIBRARY BLASFEO_LIBRARY)
if(HPIPM_FOUND AND NOT TARGET HPIPM::hpipm)
    add_library(HPIPM::hpipm UNKNOWN IMPORTED)
    set_target_properties(HPIPM::hpipm PROPERTIES IMPORTED_LOCATION "${HPIPM_LIBRARY}"
        INTERFACE_INCLUDE_DIRECTORIES "${HPIPM_INCLUDE_DIR};${BLASFEO_INCLUDE_DIR}"
        INTERFACE_LINK_LIBRARIES "${BLASFEO_LIBRARY};m")
endif()
mark_as_advanced(HPIPM_INCLUDE_DIR BLASFEO_INCLUDE_DIR HPIPM_LIBRARY BLASFEO_LIBRARY)

# Test both the header and the linked library: mixed old/new prefixes must not
# silently enable a hot-start API with an incompatible argument layout.
include(CheckCXXSourceCompiles)
set(CMAKE_REQUIRED_INCLUDES "${HPIPM_INCLUDE_DIR};${BLASFEO_INCLUDE_DIR}")
set(CMAKE_REQUIRED_LIBRARIES "${HPIPM_LIBRARY};${BLASFEO_LIBRARY};m")
check_cxx_source_compiles("extern \"C\" {\n#include <hpipm_d_ocp_qp_ipm.h>\n}\nint main() { d_ocp_qp_ipm_arg a{}; double v=1e-9; d_ocp_qp_ipm_arg_set_lam0_min(&v,&a); d_ocp_qp_ipm_arg_set_t0_min(&v,&a); }"
    MICROI_MPC_HPIPM_HAS_HOT_START)
check_cxx_source_compiles("extern \"C\" {\n#include <hpipm_d_part_cond.h>\n}\nint main() { d_part_cond_qp_expand_sol(nullptr,nullptr,nullptr,nullptr,nullptr); }"
    MICROI_MPC_HPIPM_EXPAND_FIVE_ARGS)
unset(CMAKE_REQUIRED_INCLUDES)
unset(CMAKE_REQUIRED_LIBRARIES)
if(MICROI_MPC_HPIPM_HAS_HOT_START)
    set_property(TARGET HPIPM::hpipm APPEND PROPERTY INTERFACE_COMPILE_DEFINITIONS MICROI_MPC_HPIPM_HAS_HOT_START=1)
endif()
if(MICROI_MPC_HPIPM_EXPAND_FIVE_ARGS)
    set_property(TARGET HPIPM::hpipm APPEND PROPERTY INTERFACE_COMPILE_DEFINITIONS MICROI_MPC_HPIPM_EXPAND_FIVE_ARGS=1)
endif()
