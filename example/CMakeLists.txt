# Examples for microi_mpc

include_directories(${CMAKE_CURRENT_SOURCE_DIR})

# The direct point-to-point avoidance case: the readable, canonical deep-reach
# CBF reproduction (bare reference penetrates; the barrier is the only thing
# that bends the command). Sweeps for docs/collision_avoidance_cbf.md were
# made with the removed flag-heavy demo.
add_executable(microi_mpc_direct_p2p_cbf direct_p2p_cbf.cpp)
target_link_libraries(microi_mpc_direct_p2p_cbf PRIVATE microi_mpc_shared)

# Regulate on the Agilebot realtime wire (or --dry-run).
add_executable(microi_mpc_regulate_realtime regulate_realtime.cpp)
target_link_libraries(microi_mpc_regulate_realtime PRIVATE microi_mpc_shared)

# Offline RRT plan walked through the SCM fast layer (0.2.0 slow/fast split,
# no thread, no mailbox).
add_executable(microi_mpc_rrt_regulate rrt_regulate.cpp)
target_link_libraries(microi_mpc_rrt_regulate PRIVATE microi_mpc_shared)

# Controlled six-axis experiment: direct SGR versus the experimental
# nullspace goal bias on the park-to-load obstacle case.
add_executable(
    microi_mpc_nullspace_escape_experiment nullspace_escape_experiment.cpp
)
target_link_libraries(
    microi_mpc_nullspace_escape_experiment PRIVATE microi_mpc_shared
)

# Finite-obstacle experiment: what the nullspace mechanisms are locally
# useful for (synthetic box on an otherwise clear line, direction sweep).
add_executable(microi_mpc_nullspace_finite_obstacle nullspace_finite_obstacle.cpp)
target_link_libraries(microi_mpc_nullspace_finite_obstacle PRIVATE microi_mpc_shared)

# Offline scene / trajectory viewer. Debug only: OSG blocks the calling thread,
# so this deliberately stays out of the library and off by default.
if(MICROI_MPC_BUILD_VIZ)
    add_executable(microi_mpc_scene_viz scene_viz.cpp)
    target_compile_definitions(microi_mpc_scene_viz PRIVATE MORA_HAS_OSG)
    target_include_directories(
        microi_mpc_scene_viz PRIVATE ${OPENSCENEGRAPH_INCLUDE_DIRS}
    )
    target_link_libraries(
        microi_mpc_scene_viz PRIVATE microi_mpc_shared
                                     ${OPENSCENEGRAPH_LIBRARIES}
    )
endif()
