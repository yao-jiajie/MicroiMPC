# Tests for microi_mpc

find_package(GTest QUIET)

if(NOT GTest_FOUND)
    include(FetchContent)
    set(MICROI_MPC_GOOGLETEST_GIT_REPOSITORY
        "https://github.com/google/googletest.git"
        CACHE STRING "googletest Git repository"
    )
    set(MICROI_MPC_GOOGLETEST_GIT_TAG "release-1.12.1" CACHE STRING
                                                             "googletest tag"
    )
    fetchcontent_declare(
        googletest GIT_REPOSITORY ${MICROI_MPC_GOOGLETEST_GIT_REPOSITORY}
        GIT_TAG ${MICROI_MPC_GOOGLETEST_GIT_TAG}
    )
    set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
    fetchcontent_makeavailable(googletest)
    set(GTEST_TARGETS gtest_main gtest)
else()
    set(GTEST_TARGETS GTest::gtest_main GTest::gtest)
endif()

add_executable(
    microi_mpc_tests
    test_state_estimator.cpp
    test_servo_feedback.cpp
    test_safety_limiter.cpp
    test_analytic_limits.cpp
    test_mpc_solver.cpp
    test_qp_backends.cpp
    test_hpipm_prediction.cpp
    test_piqp_solver.cpp
    test_osqp_solver.cpp
    test_cbf_mpc.cpp
    test_collision_query.cpp
    test_microi_mpc.cpp
    test_mir_p2p.cpp
    test_regulate_setpoint.cpp
    test_nominal_reference.cpp
    test_track_mode.cpp
    test_microi_mpc_track.cpp
    test_nullspace_cost.cpp
    test_workspace_planner.cpp
    test_rrt_planner.cpp
    test_rrt_regulate_walk.cpp
    test_agilebot_codec.cpp
    test_realtime_loop.cpp
    test_joint_limit.cpp
    test_robot_model_limits.cpp
    test_delay_estimate.cpp
    test_logger.cpp
    test_dynamic_obstacles.cpp
    test_dual_arm_scene.cpp
    test_dual_arm_12d.cpp
)

target_include_directories(
    microi_mpc_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}
                             ${CMAKE_CURRENT_SOURCE_DIR}/..
)
target_compile_definitions(
    microi_mpc_tests PRIVATE MICROI_MPC_SOURCE_DIR="${CMAKE_SOURCE_DIR}"
)
target_link_libraries(
    microi_mpc_tests PRIVATE microi_mpc_shared ${GTEST_TARGETS}
)

add_test(NAME microi_mpc_tests COMMAND microi_mpc_tests)
