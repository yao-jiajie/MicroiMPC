"""Wire codec checks. The fixed 1 ms GBT send loop stays in C++."""

from __future__ import annotations

import pytest

import microi_mpc


def test_ack_parse():
    ok, is_stop, seq = microi_mpc.parse_ack("ACK12")
    assert ok and not is_stop and seq == 12
    ok, is_stop, seq = microi_mpc.parse_ack("ACK")
    assert ok and is_stop


def test_rpc_method_from_path():
    assert (
        microi_mpc.rpc_method_from_path(
            "/rpc_motion_control_axis_group_enterTrajectoryControl"
        )
        == "rpc_motion_control_axis_group_enterTrajectoryControl"
    )


def test_tcp_frame_roundtrip_prefix():
    payload = microi_mpc.encode_stop_segment()
    frame = microi_mpc.frame_tcp(payload, True)
    assert frame[:4] == b"\xff\xff\xff\xff"
    assert frame[4:] == payload


def test_trajectory_segment_matches_sdk_if_present():
    pytest.importorskip(
        "Agilebot.IR.A.controller_proto_pb2.message_type.motion_trajectory_pb2"
    )
    from Agilebot.IR.A.controller_proto_pb2.message_type.motion_trajectory_pb2 import (
        TrajectorySegment,
    )

    q = [0.1, -0.2, 0.3, 0.0, 0.0, 0.0]
    payload = microi_mpc.encode_trajectory_segment(
        q, seq=3, last_fragment=False, wire_degrees=True
    )
    seg = TrajectorySegment()
    seg.ParseFromString(payload)
    assert seg.seq == 3
    assert seg.total_points == 1
    assert seg.last_fragment == 0
    pos = list(seg.point_list.data[0].position_list.data)
    assert pos[0] == pytest.approx(microi_mpc.rad2deg(0.1))
    assert pos[1] == pytest.approx(microi_mpc.rad2deg(-0.2))
    assert pos[2] == pytest.approx(microi_mpc.rad2deg(0.3))
