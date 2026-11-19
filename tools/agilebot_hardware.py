"""Read-only cabinet inspection, outside the C++ control/send loop.

The web proxy cannot serialize ParamInfo byte values on some development
versions. Read that one list through NNG instead; no SDK connection, ownership
request, mode change, subscription or trajectory connection is performed.
"""
from __future__ import annotations

import argparse
import ctypes
import ipaddress
import json
import math
from pathlib import Path
import struct
import time
import urllib.parse
import urllib.request


READ_RPCS = frozenset({
    "/rpc/motion_control/getAxisGroupInfoList",
    "/rpc/param_manager/getDH",
    "/rpc/controller/getServoStatus",
    "/rpc/controller/getCtrlStatus",
    "/rpc/controller/getRobotStatus",
    "/rpc/controller/getOperationStatus",
    "/rpc/motion_control/axis_group/getCurrentPayload",
    "/rpc/motion_control/axis_group/getInstallAngle",
    "/rpc/motion_control/axis_group/getJointsFeedBack",
    "/rpc/motion_control/axis_group/getFcpBasePose",
    "/rpc/motion_control/axis_group/convertJointToCart",
})
READ_PAGES = frozenset({
    "/main_page/get_controller_model_info",
    "/main_page/get_application_model_info",
    "/main_page/get_controller_version",
    "/main_page/_get_tp_software_version",
    "/main_page/get_general_version",
})


def finite(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError("expected a finite number")
    return float(value)


def proto_fields(data: bytes):
    """Decode bounded protobuf fields without interpreting opaque value bytes."""
    position = 0

    def varint():
        nonlocal position
        value = 0
        for shift in range(0, 70, 7):
            if position >= len(data):
                raise ValueError("truncated protobuf varint")
            byte = data[position]
            position += 1
            if shift == 63 and byte > 1:
                raise ValueError("protobuf varint exceeds uint64")
            value |= (byte & 127) << shift
            if byte < 128:
                return value
        raise ValueError("oversized protobuf varint")

    result = []
    while position < len(data):
        key = varint()
        tag, wire = key >> 3, key & 7
        if not tag:
            raise ValueError("zero protobuf field number")
        if wire == 0:
            value = varint()
        elif wire in (1, 2, 5):
            size = varint() if wire == 2 else 8 if wire == 1 else 4
            if size > len(data) - position:
                raise ValueError("truncated protobuf field")
            value = data[position:position + size]
            position += size
        else:
            raise ValueError("unsupported protobuf wire type")
        result.append((tag, wire, value))
    return result


def one_field(data, number, wire):
    values = [value for tag, kind, value in proto_fields(data) if tag == number and kind == wire]
    if len(values) != 1:
        raise ValueError(f"missing or repeated protobuf field {number}")
    return values[0]


def rpc_data(payload):
    header = one_field(payload, 1, 2)
    if one_field(header, 3, 0) != 0 or one_field(one_field(payload, 3, 2), 1, 0) != 0:
        raise ValueError("cabinet RPC returned an error")
    return one_field(payload, 4, 2)


def decode_rpc_table(payload):
    entries = []
    for tag, wire, item in proto_fields(rpc_data(payload)):
        if (tag, wire) != (1, 2):
            continue
        entries.append({"path": one_field(item, 1, 2).decode("utf-8"),
                        "hash": one_field(item, 2, 0),
                        "request_type": one_field(item, 3, 2).decode("utf-8"),
                        "response_type": one_field(item, 4, 2).decode("utf-8")})
    paths = [item["path"] for item in entries]
    hashes = [item["hash"] for item in entries]
    if not entries or len(set(paths)) != len(paths) or len(set(hashes)) != len(hashes):
        raise ValueError("empty or ambiguous cabinet RPC table")
    return entries


def decode_parameters(payload):
    result = []
    for tag, wire, item in proto_fields(rpc_data(payload)):
        if (tag, wire) != (1, 2):
            continue
        name = one_field(item, 1, 2).decode("utf-8")
        kind = one_field(item, 2, 0)
        raw = one_field(item, 3, 2)
        if kind == 0 and len(raw) == 4:
            value = struct.unpack("<i", raw)[0]
        elif kind == 1 and len(raw) == 8:
            value = finite(struct.unpack("<d", raw)[0])
        elif kind == 2 and len(raw) == 1 and raw[0] in (0, 1):
            value = bool(raw[0])
        else:
            raise ValueError(f"unsupported ParamInfo type/size for {name}")
        result.append({"index": len(result), "name": name, "type": kind,
                       "value": value, "value_bytes_hex": raw.hex()})
    names = [item["name"] for item in result]
    if not result or len(set(names)) != len(names):
        raise ValueError("empty or ambiguous parameter list")
    return result


class _NngSocket(ctypes.Structure):
    _fields_ = [("id", ctypes.c_uint32)]


class ReadOnlyNng:
    """Only two wire requests are available: the table and motion parameters."""

    def __init__(self, address, timeout_ms=3000):
        self.address = str(ipaddress.IPv4Address(address))
        self.timeout_ms = timeout_ms
        self.library = ctypes.CDLL("libnng.so")
        signatures = {
            "nng_req0_open": [ctypes.POINTER(_NngSocket)],
            "nng_socket_set_ms": [_NngSocket, ctypes.c_char_p, ctypes.c_int32],
            "nng_dial": [_NngSocket, ctypes.c_char_p, ctypes.c_void_p, ctypes.c_int],
            "nng_send": [_NngSocket, ctypes.c_void_p, ctypes.c_size_t, ctypes.c_int],
            "nng_recv": [_NngSocket, ctypes.c_void_p, ctypes.POINTER(ctypes.c_size_t), ctypes.c_int],
            "nng_close": [_NngSocket],
            "nng_strerror": [ctypes.c_int],
        }
        for name, arguments in signatures.items():
            getattr(self.library, name).argtypes = arguments
        self.library.nng_strerror.restype = ctypes.c_char_p

    def _check(self, code):
        if code:
            raise OSError(self.library.nng_strerror(code).decode())

    def _exchange(self, socket, method_hash, body):
        request = struct.pack("<I", method_hash) + body
        sent = ctypes.create_string_buffer(request)
        self._check(self.library.nng_send(socket, sent, len(request), 0))
        received = ctypes.create_string_buffer(1 << 20)
        size = ctypes.c_size_t(len(received))
        self._check(self.library.nng_recv(socket, received, ctypes.byref(size), 0))
        if size.value < 4 or size.value > len(received):
            raise ValueError("invalid NNG response size")
        response = received.raw[:size.value]
        if struct.unpack("<I", response[:4])[0] != method_hash:
            raise ValueError("NNG response hash mismatch")
        return response[4:]

    def inspect(self):
        socket = _NngSocket()
        self._check(self.library.nng_req0_open(ctypes.byref(socket)))
        try:
            for option in (b"send-timeout", b"recv-timeout"):
                self._check(self.library.nng_socket_set_ms(socket, option, self.timeout_ms))
            self._check(self.library.nng_dial(socket, f"ws://{self.address}:5600".encode(), None, 0))
            # Header timestamp zero; authority PC=1. No control ownership request.
            envelope = bytes.fromhex("0a02080012020801")
            table = decode_rpc_table(self._exchange(socket, 0x4FA5, envelope))
            method = next((item for item in table
                           if item["path"] == "/rpc/param_manager/getParamInfoList"), None)
            if method is None or method["request_type"] != "RequestMessageType.Int32":
                raise ValueError("unsupported motion-parameter RPC signature")
            parameters = decode_parameters(self._exchange(socket, method["hash"],
                                                         envelope + bytes.fromhex("1a020801")))
            return table, parameters
        finally:
            self.library.nng_close(socket)


class _NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        raise ValueError("cabinet inspection refuses HTTP redirects")


class ReadOnlyWeb:
    def __init__(self, base_url, timeout=4):
        parsed = urllib.parse.urlsplit(base_url)
        if parsed.scheme != "http" or parsed.username or parsed.password or parsed.query or parsed.fragment or parsed.path not in ("", "/"):
            raise ValueError("use an explicit http://IPv4:port web origin")
        ipaddress.IPv4Address(parsed.hostname)
        if parsed.port is None:
            raise ValueError("provide the web port explicitly")
        self.base_url = base_url.rstrip("/")
        self.timeout = timeout
        self.opener = urllib.request.build_opener(urllib.request.ProxyHandler({}), _NoRedirect())
        self.responses = []

    def _request(self, path, payload=None):
        data = None if payload is None else json.dumps(payload, allow_nan=False).encode()
        request = urllib.request.Request(self.base_url + path, data=data,
                                        headers={"Content-Type": "application/json",
                                                 "User-Agent": "MicroiMPC-ReadOnlyInspection/1.0"})
        with self.opener.open(request, timeout=self.timeout) as response:
            raw = response.read((2 << 20) + 1)
        if len(raw) > 2 << 20:
            raise ValueError("cabinet response exceeds inspection limit")
        result = json.loads(raw)
        self.responses.append({"path": path, "request": payload, "response": result})
        if result.get("statusCode") != 1000:
            raise ValueError(f"cabinet read failed: {result}")
        value = result["param"]["result"]
        if isinstance(value, dict) and "error_code" in value:
            if value["error_code"]["data"] != 0 or value.get("header", {}).get("error_code", 0) != 0:
                raise ValueError(f"controller read failed: {value}")
        return value

    def page(self, path):
        if path not in READ_PAGES:
            raise ValueError("page is outside the read-only inspection allowlist")
        return self._request(path)

    def rpc(self, path, parameter=None):
        if path not in READ_RPCS:
            raise ValueError("RPC is outside the read-only inspection allowlist")
        return self._request("/controller_rpc/", {"cmd": path, "param": parameter or {}})

    def limits(self, manufacturer=False):
        command = "get_manu_soft_limit_with_unit" if manufacturer else "get_user_soft_limit_with_unit"
        return self._request("/limit", {"cmd": command, "param": {"id": 1}})


def normalized_limits(user_limits, parameters):
    values = {item["name"]: item["value"] for item in parameters}
    result = {"dof": 6, "position_min": [], "position_max": [],
              "velocity_max": [], "acceleration_max": [], "jerk_max": []}
    for axis in range(6):
        lower = user_limits["negative_list"][axis]
        upper = user_limits["positive_list"][axis]
        if lower["unit"] != "deg" or upper["unit"] != "deg":
            raise ValueError("unsupported controller position unit")
        low, high = math.radians(finite(lower["data"])), math.radians(finite(upper["data"]))
        if low >= high:
            raise ValueError("unordered controller position limits")
        result["position_min"].append(low)
        result["position_max"].append(high)
        prefix = f"axis{axis + 1} - "
        for field, suffix in (("velocity_max", "omega max"), ("acceleration_max", "alpha max")):
            result[field].append(finite(values[prefix + suffix]))
        # One symmetric jerk box respects acceleration, running and braking phases.
        result["jerk_max"].append(min(finite(values[prefix + "beta max " + phase])
                                      for phase in ("acc", "running", "dec")))
    if any(value <= 0 for field in ("velocity_max", "acceleration_max", "jerk_max") for value in result[field]):
        raise ValueError("nonpositive controller derivative limits")
    return result


def inspect(web: ReadOnlyWeb, controller_ip: str):
    model = web.page("/main_page/get_controller_model_info")
    cabinet = web.page("/main_page/get_application_model_info")
    group = web.rpc("/rpc/motion_control/getAxisGroupInfoList")["data"]["info_list"]
    if len(group) != 1 or group[0]["group_id"] != 1 or group[0]["axis_number"] != 6:
        raise ValueError("this cabinet adaptation requires one six-axis group")
    if [axis["axis_id"] for axis in group[0]["axis_info_list"][:6]] != list(range(1, 7)):
        raise ValueError("unsupported controller joint numbering")
    dh = web.rpc("/rpc/param_manager/getDH", {"data": {"data": 1}})["data"]["DH_Info"]
    if len(dh) != 7 or [row["id"] for row in dh] != list(range(7)):
        raise ValueError("unsupported DH table")
    dh_values = [[finite(value) for value in row["param"]["data"]] for row in dh]
    if any(len(row) != 4 for row in dh_values):
        raise ValueError("DH rows require d/a/alpha/offset")
    table, parameters = ReadOnlyNng(controller_ip).inspect()
    user = web.limits()["data"]
    manufacturer = web.limits(manufacturer=True)["data"]
    profile = {
        "schema": "microimpc.agilebot-hardware.v1", "observed_unix_s": time.time(),
        "read_only": True, "web_origin": web.base_url,
        "controller_ip": str(ipaddress.IPv4Address(controller_ip)),
        "robot": model, "cabinet": cabinet, "axis_group": group[0],
        "controller_version": web.page("/main_page/get_controller_version"),
        "web_version": web.page("/main_page/_get_tp_software_version"),
        "general_version": web.page("/main_page/get_general_version"),
        "dh_source_units": ["mm", "mm", "rad", "rad"], "dh": dh_values,
        "limits": normalized_limits(user, parameters),
        "limit_units": {"position": "rad", "velocity": "rad/s", "acceleration": "rad/s^2", "jerk": "rad/s^3"},
        "raw_user_limits": user, "raw_manufacturer_limits": manufacturer,
        "parameters": parameters, "rpc_table": table,
    }
    for name, command in (("servo_status", "/rpc/controller/getServoStatus"),
                          ("control_status", "/rpc/controller/getCtrlStatus"),
                          ("robot_status", "/rpc/controller/getRobotStatus"),
                          ("operation_status", "/rpc/controller/getOperationStatus")):
        profile[name] = web.rpc(command)["data"]["data"]
    profile["raw_web_responses"] = web.responses.copy()
    return profile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--web-url", required=True)
    parser.add_argument("--controller-ip", required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    profile = inspect(ReadOnlyWeb(args.web_url), args.controller_ip)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(profile, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
    print(json.dumps({"robot": profile["robot"], "cabinet": profile["cabinet"],
                      "limits": profile["limits"], "control_status": profile["control_status"],
                      "output": str(args.output)}, ensure_ascii=False))


if __name__ == "__main__":
    main()
