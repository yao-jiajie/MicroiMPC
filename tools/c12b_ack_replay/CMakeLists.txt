cmake_minimum_required(VERSION 3.18)
project(c12b_ack_replay LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(microi_mpc CONFIG REQUIRED)
find_package(nlohmann_json CONFIG REQUIRED)
find_package(Threads REQUIRED)
find_library(NNG_LIBRARY NAMES nng REQUIRED)
find_path(NNG_INCLUDE_DIR nng/nng.h REQUIRED)
find_program(PATCH_EXECUTABLE patch REQUIRED)
# Isolate the diagnostic receive fix; retain the frozen successful sender
# and product library. This binary is never installed as the hardware entry.
set(_transport_source "${CMAKE_CURRENT_SOURCE_DIR}/../../src/transport/agilebot_client.cpp")
set(_transport_patched "${CMAKE_CURRENT_BINARY_DIR}/agilebot_client_diagnostic.cpp")
file(SHA256 "${_transport_source}" _transport_hash)
if(NOT _transport_hash STREQUAL "689bcafecbac2e53cac30abb87bc41a97d5c3e6109b34c4cb5d3e7fdf4f83283")
  message(FATAL_ERROR "Review the diagnostic patch against the changed transport source first")
endif()
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
  "${_transport_source}" "${CMAKE_CURRENT_SOURCE_DIR}/cabinet_error.patch")
execute_process(COMMAND "${PATCH_EXECUTABLE}" --batch --fuzz=0
  --output "${_transport_patched}" "${_transport_source}"
  "${CMAKE_CURRENT_SOURCE_DIR}/cabinet_error.patch"
  RESULT_VARIABLE _patch_status OUTPUT_VARIABLE _patch_output ERROR_VARIABLE _patch_error)
if(NOT _patch_status EQUAL 0)
  message(FATAL_ERROR "Diagnostic patch did not apply: ${_patch_output} ${_patch_error}")
endif()
add_executable(c12b_ack_error_test ../agilebot_comm/main.cpp
  "${_transport_patched}")
target_include_directories(c12b_ack_error_test PRIVATE "${NNG_INCLUDE_DIR}")
target_link_libraries(c12b_ack_error_test PRIVATE microi_mpc::microi_mpc_shared
  nlohmann_json::nlohmann_json Threads::Threads "${NNG_LIBRARY}")

# A nonvirtual deadline-aware receive method is private to this experiment.
# The generated declaration changes no object fields/vtable and is never
# installed into the verified product prefix.
set(_overlay "${CMAKE_CURRENT_BINARY_DIR}/support")
file(MAKE_DIRECTORY "${_overlay}/microi_mpc/transport")
file(READ "${CMAKE_CURRENT_SOURCE_DIR}/../../include/microi_mpc/transport/agilebot_client.h" _header)
set(_ack_declaration "        [[nodiscard]] Result<void> waitAck(std::uint32_t seq) override;")
string(FIND "${_header}" "${_ack_declaration}" _ack_position)
if(_ack_position LESS 0)
  message(FATAL_ERROR "Review the experimental ACK deadline declaration")
endif()
string(REPLACE "${_ack_declaration}" "${_ack_declaration}\n        [[nodiscard]] Result<void> waitAckWithin(std::uint32_t seq, double timeout_s);\n        [[nodiscard]] Result<std::string> receiveObservedAck();" _header "${_header}")
file(WRITE "${_overlay}/microi_mpc/transport/agilebot_client.h" "${_header}")
file(READ "${_transport_patched}" _window_client)
string(APPEND _window_client [=[
namespace microi_mpc::transport {
Result<std::string> AgilebotRealtimeClient::receiveObservedAck() {
    return recvAckText();
}
Result<void> AgilebotRealtimeClient::waitAckWithin(std::uint32_t seq, double timeout_s) {
    if (!(timeout_s > 0 && timeout_s <= .052))
        return Result<void>::failure(ErrorCode::kTimeout, "absolute data ACK deadline expired");
    if (!tcp_ || tcp_->fd < 0)
        return Result<void>::failure(ErrorCode::kNotConnected, "trajectory TCP is not connected");
    auto text = recvAckUntil(tcp_->fd, ack_buffer_, ackDeadline(timeout_s));
    if (!text) return Result<void>::failure(text.code, std::move(text.message));
    const auto ack = parseAck(text.value);
    if (!ack.ok || ack.is_stop || ack.seq != seq)
        return Result<void>::failure(ErrorCode::kProtocolError,
            "expected ACK" + std::to_string(seq) + ", got " + text.value);
    return Result<void>::success();
}}
]=])
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/window_client.cpp" "${_window_client}")
file(READ "${CMAKE_CURRENT_SOURCE_DIR}/../agilebot_comm/main.cpp" _legacy)
string(FIND "${_legacy}" "\nnamespace\n{" _helper_begin)
string(FIND "${_legacy}" "\nint main(" _helper_end)
if(_helper_begin LESS 0 OR _helper_end LESS _helper_begin)
  message(FATAL_ERROR "Review the frozen communication freshness helper extraction")
endif()
math(EXPR _helper_size "${_helper_end}-${_helper_begin}")
string(SUBSTRING "${_legacy}" ${_helper_begin} ${_helper_size} _helper)
file(WRITE "${_overlay}/comm_support.h" "${_helper}")
add_executable(c12b_hold_window hold_window.cpp "${CMAKE_CURRENT_BINARY_DIR}/window_client.cpp")
target_include_directories(c12b_hold_window BEFORE PRIVATE "${_overlay}" "${NNG_INCLUDE_DIR}")
target_link_libraries(c12b_hold_window PRIVATE microi_mpc::microi_mpc_shared
  nlohmann_json::nlohmann_json Threads::Threads "${NNG_LIBRARY}")
