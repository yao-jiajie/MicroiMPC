#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "microi_mpc/constants.h"
#include "microi_mpc/transport/agilebot_client.h"
#include "microi_mpc/transport/agilebot_codec.h"
#include "microi_mpc/types.h"

using microi_mpc::JointPosition;
using microi_mpc::transport::AckParse;
using microi_mpc::transport::decodeFeedback;
using microi_mpc::transport::decodeRpcTableResponse;
using microi_mpc::transport::decodeTrajectorySegment;
using microi_mpc::transport::decodeUint64Response;
using microi_mpc::transport::encodeFeedback;
using microi_mpc::transport::encodeRpcInt32Request;
using microi_mpc::transport::encodeRpcVoidRequest;
using microi_mpc::transport::encodeStopSegment;
using microi_mpc::transport::encodeTrajectorySegment;
using microi_mpc::transport::frameTcp;
using microi_mpc::transport::JointFeedback;
using microi_mpc::transport::jointsFromWire;
using microi_mpc::transport::jointsToWire;
using microi_mpc::transport::JointWireUnit;
using microi_mpc::transport::parseAck;
using microi_mpc::transport::popAck;
using microi_mpc::transport::RealtimeCommand;
using microi_mpc::transport::rpcMethodFromPath;
using microi_mpc::transport::unframeTcp;
using microi_mpc::transport::unwrapRpc;
using microi_mpc::transport::wrapRpc;

namespace
{
    std::string hexOf(const std::string& bytes)
    {
        static const char kHex[] = "0123456789abcdef";
        std::string out;
        out.resize(bytes.size() * 2);
        for (size_t i = 0; i < bytes.size(); ++i)
        {
            const auto b = static_cast<unsigned char>(bytes[i]);
            out[2 * i] = kHex[b >> 4];
            out[2 * i + 1] = kHex[b & 0x0f];
        }
        return out;
    }

    /// Just enough proto2 to read a TrajectorySegment back without pulling in
    /// libprotobuf, which the RT path deliberately does not link.
    class Walker
    {
       public:
        explicit Walker(std::string_view bytes) : bytes_(bytes) {}

        [[nodiscard]] bool next(std::uint32_t* field, int* wire)
        {
            if (at_ >= bytes_.size())
            {
                return false;
            }
            const auto key = varint();
            *field = static_cast<std::uint32_t>(key >> 3);
            *wire = static_cast<int>(key & 0x7u);
            return true;
        }

        [[nodiscard]] std::uint64_t varint()
        {
            std::uint64_t value = 0;
            int shift = 0;
            while (at_ < bytes_.size())
            {
                const auto byte = static_cast<unsigned char>(bytes_[at_++]);
                value |= static_cast<std::uint64_t>(byte & 0x7fu) << shift;
                if ((byte & 0x80u) == 0)
                {
                    break;
                }
                shift += 7;
            }
            return value;
        }

        [[nodiscard]] std::string_view lengthDelimited()
        {
            const auto len = static_cast<size_t>(varint());
            const auto out = bytes_.substr(at_, len);
            at_ += len;
            return out;
        }

        [[nodiscard]] double fixed64()
        {
            double value = 0.0;
            std::memcpy(&value, bytes_.data() + at_, sizeof(value));
            at_ += sizeof(value);
            return value;
        }

       private:
        std::string_view bytes_;
        size_t at_ = 0;
    };

    struct WirePoint
    {
        double time_from_start_s = 0.0;
        std::vector<double> position;
        std::vector<double> velocity;
    };

    struct WireSegment
    {
        std::vector<WirePoint> points;
        std::uint32_t total_points = 0;
        std::uint32_t seq = 0;
        bool last_fragment = false;
    };

    std::vector<double> readDoubleList(std::string_view bytes)
    {
        std::vector<double> out;
        Walker w(bytes);
        std::uint32_t field = 0;
        int wire = 0;
        while (w.next(&field, &wire))
        {
            if (wire == 1)
            {
                out.push_back(w.fixed64());
            }
        }
        return out;
    }

    WirePoint readPoint(std::string_view bytes)
    {
        WirePoint point;
        Walker w(bytes);
        std::uint32_t field = 0;
        int wire = 0;
        while (w.next(&field, &wire))
        {
            if (wire != 2)
            {
                static_cast<void>(w.varint());
                continue;
            }
            const auto body = w.lengthDelimited();
            if (field == 1)
            {
                Walker t(body);
                std::uint32_t sub = 0;
                int sub_wire = 0;
                std::uint64_t sec = 0;
                std::uint64_t nsec = 0;
                while (t.next(&sub, &sub_wire))
                {
                    const auto value = t.varint();
                    if (sub == 1)
                    {
                        sec = value;
                    }
                    else if (sub == 2)
                    {
                        nsec = value;
                    }
                }
                point.time_from_start_s = static_cast<double>(sec) + static_cast<double>(nsec) * 1e-9;
            }
            else if (field == 2)
            {
                point.position = readDoubleList(body);
            }
            else if (field == 3)
            {
                point.velocity = readDoubleList(body);
            }
        }
        return point;
    }

    WireSegment readSegment(std::string_view bytes)
    {
        WireSegment segment;
        Walker w(bytes);
        std::uint32_t field = 0;
        int wire = 0;
        while (w.next(&field, &wire))
        {
            if (wire == 2)
            {
                const auto body = w.lengthDelimited();
                if (field == 1)
                {
                    Walker list(body);
                    std::uint32_t sub = 0;
                    int sub_wire = 0;
                    while (list.next(&sub, &sub_wire))
                    {
                        if (sub == 1 && sub_wire == 2)
                        {
                            segment.points.push_back(readPoint(list.lengthDelimited()));
                        }
                    }
                }
                continue;
            }
            const auto value = w.varint();
            if (field == 2)
            {
                segment.total_points = static_cast<std::uint32_t>(value);
            }
            else if (field == 3)
            {
                segment.seq = static_cast<std::uint32_t>(value);
            }
            else if (field == 4)
            {
                segment.last_fragment = (value != 0);
            }
        }
        return segment;
    }
}  // namespace

TEST(AgilebotCodec, GbtWireSampleIsFixedAtOneMillisecond)
{
    EXPECT_DOUBLE_EQ(microi_mpc::constants::kAgilebotSamplePeriodSeconds, 0.001);
    EXPECT_EQ(microi_mpc::constants::kAgilebotPointsPerSegment, 16);
    EXPECT_DOUBLE_EQ(microi_mpc::constants::kAgilebotSegmentPeriodSeconds, 0.016);
}

TEST(AgilebotCodec, RpcPathMatchesSdkTransform)
{
    EXPECT_EQ(rpcMethodFromPath("/rpc_motion_control_axis_group_enterTrajectoryControl"),
              "rpc_motion_control_axis_group_enterTrajectoryControl");
    EXPECT_EQ(rpcMethodFromPath("/rpc/motionControl/axisGroup/enterTrajectoryControl"),
              "rpc_motionControl_axisGroup_enterTrajectoryControl");
}

TEST(AgilebotCodec, JointWireDegreesRoundTrip)
{
    JointPosition rad{};
    rad[0] = microi_mpc::deg2rad(30.0);
    rad[1] = microi_mpc::deg2rad(-90.0);
    const auto wire = jointsToWire(rad, JointWireUnit::Degrees);
    EXPECT_NEAR(wire[0], 30.0, 1e-12);
    EXPECT_NEAR(wire[1], -90.0, 1e-12);
    const auto back = jointsFromWire(wire, JointWireUnit::Degrees);
    EXPECT_NEAR(back[0], rad[0], 1e-12);
    EXPECT_NEAR(back[1], rad[1], 1e-12);
}

TEST(AgilebotCodec, TcpFrameNormalAndStopPrefix)
{
    const std::string payload = "abc";
    const auto normal = frameTcp(payload, false);
    ASSERT_EQ(normal.size(), 7u);
    EXPECT_EQ(static_cast<unsigned char>(normal[0]), 0);
    EXPECT_EQ(static_cast<unsigned char>(normal[3]), 3);
    auto parsed = unframeTcp(normal);
    ASSERT_TRUE(parsed);
    EXPECT_FALSE(parsed.value.stop_prefix);
    EXPECT_EQ(parsed.value.payload, payload);

    const auto stop = frameTcp(encodeStopSegment(), true);
    std::int32_t marker = 0;
    std::memcpy(&marker, stop.data(), 4);
    EXPECT_EQ(marker, -1);
    auto stop_parsed = unframeTcp(stop);
    ASSERT_TRUE(stop_parsed);
    EXPECT_TRUE(stop_parsed.value.stop_prefix);
}

TEST(AgilebotCodec, ParseAck)
{
    const auto seq = parseAck("ACK12");
    EXPECT_TRUE(seq.ok);
    EXPECT_FALSE(seq.is_stop);
    EXPECT_EQ(seq.seq, 12u);

    const auto stop = parseAck("ACK");
    EXPECT_TRUE(stop.ok);
    EXPECT_TRUE(stop.is_stop);

    const auto padded = parseAck("ACK0\n");
    EXPECT_TRUE(padded.ok);
    EXPECT_EQ(padded.seq, 0u);

    EXPECT_FALSE(parseAck("NAK0").ok);
    EXPECT_FALSE(parseAck("ACK12x").ok);
}

TEST(AgilebotCodec, PopsCoalescedAcksWithoutLosingTheTail)
{
    std::string buffer = "ACK0ACK1\nACK2";
    auto ack = popAck(buffer);
    ASSERT_TRUE(ack.has_value());
    EXPECT_EQ(*ack, "ACK0");
    EXPECT_EQ(buffer, "ACK1\nACK2");

    ack = popAck(buffer);
    ASSERT_TRUE(ack.has_value());
    EXPECT_EQ(*ack, "ACK1\n");
    EXPECT_EQ(buffer, "ACK2");

    ack = popAck(buffer);
    ASSERT_TRUE(ack.has_value());
    EXPECT_EQ(*ack, "ACK2");
    EXPECT_TRUE(buffer.empty());
}

TEST(AgilebotCodec, TrajectorySegmentRoundTripThroughFeedbackShape)
{
    RealtimeCommand cmd;
    cmd.position_rad[0] = 0.2;
    cmd.position_rad[1] = -0.4;
    cmd.velocity_rad_s[0] = 0.01;
    cmd.seq = 7;
    cmd.last_fragment = false;
    cmd.time_from_start_s = 0.012;
    const auto bytes = encodeTrajectorySegment(cmd, JointWireUnit::Degrees);
    EXPECT_FALSE(bytes.empty());
    const auto frame = frameTcp(bytes, false);
    auto parsed = unframeTcp(frame);
    ASSERT_TRUE(parsed);
    EXPECT_EQ(parsed.value.payload, bytes);
}

TEST(AgilebotCodec, FeedbackRoundTripDegrees)
{
    JointFeedback fb;
    fb.position_rad[0] = microi_mpc::deg2rad(12.5);
    fb.position_rad[2] = microi_mpc::deg2rad(-3.0);
    fb.velocity_rad_s[0] = microi_mpc::deg2rad(1.0);
    fb.has_velocity = true;
    fb.time_stamp.sec = 4;
    fb.time_stamp.nsec = 500000000;
    const auto bytes = encodeFeedback(fb, JointWireUnit::Degrees);
    auto back = decodeFeedback(bytes, JointWireUnit::Degrees);
    ASSERT_TRUE(back) << back.message;
    EXPECT_NEAR(back.value.position_rad[0], fb.position_rad[0], 1e-12);
    EXPECT_NEAR(back.value.position_rad[2], fb.position_rad[2], 1e-12);
    EXPECT_TRUE(back.value.has_velocity);
    EXPECT_NEAR(back.value.velocity_rad_s[0], fb.velocity_rad_s[0], 1e-12);
    EXPECT_EQ(back.value.time_stamp.sec, 4u);
    EXPECT_EQ(back.value.time_stamp.nsec, 500000000u);
}

TEST(AgilebotCodec, RpcWrapIsLittleEndianHash)
{
    const auto body = encodeRpcInt32Request(0);
    const auto framed = wrapRpc(0x00004FA5u, body);
    ASSERT_GE(framed.size(), 4u);
    std::uint32_t hash = 0;
    std::memcpy(&hash, framed.data(), 4);
    EXPECT_EQ(hash, 0x00004FA5u);
    auto unwrapped = unwrapRpc(framed, 0x00004FA5u);
    ASSERT_TRUE(unwrapped);
    EXPECT_EQ(unwrapped.value, body);
    EXPECT_FALSE(unwrapRpc(framed, 1u));
}

TEST(AgilebotCodec, RpcRequestsMatchSdk)
{
    EXPECT_EQ(hexOf(encodeRpcVoidRequest()), "0a02080012020803");
    EXPECT_EQ(hexOf(encodeRpcInt32Request(0)), "0a020800120208031a020800");
}

TEST(AgilebotCodec, TrajectorySegmentMatchesSdk)
{
    RealtimeCommand cmd;
    // Wire numbers from the IR.A SDK (degrees). Radians unit skips conversion
    // so this is a bit-exact proto2 compare, not a rad2deg check.
    cmd.position_rad[0] = 11.459155902616466;
    cmd.position_rad[1] = -22.91831180523293;
    cmd.velocity_rad_s[0] = 0.5729577951308232;
    cmd.seq = 7;
    cmd.time_from_start_s = 0.012;
    const auto bytes = encodeTrajectorySegment(cmd, JointWireUnit::Radians);
    EXPECT_EQ(hexOf(bytes),
              "0afd010afa010a0708001080b6dc051236099401837b16eb2640099301837b16eb36c009000000000000000009"
              "00000000000000000900000000000000000900000000000000001a3609a9670296ab55e23f090000000000000000"
              "09000000000000000009000000000000000009000000000000000009000000000000000022360900000000000000"
              "00090000000000000000090000000000000000090000000000000000090000000000000000090000000000000000"
              "2a360900000000000000000900000000000000000900000000000000000900000000000000000900000000000000"
              "00090000000000000000320f0a0d08ffffffffffffffffff0110001001180720002a0408001000");
}

TEST(AgilebotCodec, MultiPointSegmentWritesTotalPoints)
{
    RealtimeCommand a;
    RealtimeCommand b;
    a.position_rad[0] = 0.1;
    b.position_rad[0] = 0.2;
    a.seq = b.seq = 3;
    a.time_from_start_s = 0.0;
    b.time_from_start_s = microi_mpc::constants::kAgilebotSamplePeriodSeconds;
    const auto bytes = encodeTrajectorySegment(std::vector<RealtimeCommand>{a, b}, JointWireUnit::Radians);
    const auto one = encodeTrajectorySegment(a, JointWireUnit::Radians);
    EXPECT_GT(bytes.size(), one.size());

    size_t i = 0;
    auto takeVarint = [&]() -> std::uint64_t
    {
        std::uint64_t value = 0;
        int shift = 0;
        while (i < bytes.size())
        {
            const auto byte = static_cast<unsigned char>(bytes[i++]);
            value |= static_cast<std::uint64_t>(byte & 0x7fu) << shift;
            if ((byte & 0x80u) == 0)
            {
                return value;
            }
            shift += 7;
        }
        return 0;
    };
    EXPECT_EQ(takeVarint(), (1u << 3) | 2u);
    i += static_cast<size_t>(takeVarint());
    EXPECT_EQ(takeVarint(), (2u << 3) | 0u);
    EXPECT_EQ(takeVarint(), 2u);
    EXPECT_EQ(takeVarint(), (3u << 3) | 0u);
    EXPECT_EQ(takeVarint(), 3u);
}

TEST(AgilebotCodec, FullSixteenPointSegmentIsOneSeqOnTheOneMsAxis)
{
    const int n = microi_mpc::constants::kAgilebotPointsPerSegment;
    const double sample = microi_mpc::constants::kAgilebotSamplePeriodSeconds;
    const std::uint32_t seq = 3;
    std::vector<RealtimeCommand> points(static_cast<size_t>(n));
    for (int i = 0; i < n; ++i)
    {
        auto& cmd = points[static_cast<size_t>(i)];
        cmd.seq = seq;
        // The wire time axis is global: seq 3 owns samples 48..63.
        cmd.time_from_start_s = static_cast<double>(static_cast<int>(seq) * n + i) * sample;
        cmd.position_rad[0] = 0.1 + 0.001 * static_cast<double>(i);
        cmd.velocity_rad_s[0] = 0.25;
    }
    points.back().last_fragment = true;

    const auto segment = readSegment(encodeTrajectorySegment(points, JointWireUnit::Radians));
    ASSERT_EQ(segment.points.size(), static_cast<size_t>(n));
    EXPECT_EQ(segment.total_points, static_cast<std::uint32_t>(n));
    // seq and last_fragment are segment-level: one ACK covers all 16 samples.
    EXPECT_EQ(segment.seq, seq);
    EXPECT_TRUE(segment.last_fragment);
    for (int i = 0; i < n; ++i)
    {
        const auto& wire = segment.points[static_cast<size_t>(i)];
        EXPECT_NEAR(wire.time_from_start_s, static_cast<double>(static_cast<int>(seq) * n + i) * sample, 1e-9)
            << "sample " << i;
        ASSERT_EQ(wire.position.size(), microi_mpc::constants::kNumArmAxes);
        EXPECT_NEAR(wire.position[0], 0.1 + 0.001 * static_cast<double>(i), 1e-12) << "sample " << i;
        EXPECT_NEAR(wire.velocity[0], 0.25, 1e-12) << "sample " << i;
    }
}

TEST(AgilebotCodec, SegmentJointUnitConversionAppliesToEverySample)
{
    std::vector<RealtimeCommand> points(2);
    points[0].position_rad[0] = 0.5;
    points[1].position_rad[0] = 0.75;
    points[0].velocity_rad_s[1] = 0.25;
    points[1].velocity_rad_s[1] = 0.25;

    const auto radians = readSegment(encodeTrajectorySegment(points, JointWireUnit::Radians));
    const auto degrees = readSegment(encodeTrajectorySegment(points, JointWireUnit::Degrees));
    ASSERT_EQ(radians.points.size(), 2u);
    ASSERT_EQ(degrees.points.size(), 2u);
    for (size_t i = 0; i < 2; ++i)
    {
        EXPECT_NEAR(radians.points[i].position[0], points[i].position_rad[0], 1e-12);
        EXPECT_NEAR(degrees.points[i].position[0], microi_mpc::rad2deg(points[i].position_rad[0]), 1e-9);
        EXPECT_NEAR(degrees.points[i].velocity[1], microi_mpc::rad2deg(points[i].velocity_rad_s[1]), 1e-9);
    }
    EXPECT_FALSE(radians.last_fragment);
}

TEST(AgilebotCodec, TrajectorySegmentDecodeRoundTrip)
{
    const int n = microi_mpc::constants::kAgilebotPointsPerSegment;
    const double sample = microi_mpc::constants::kAgilebotSamplePeriodSeconds;
    std::vector<RealtimeCommand> points(static_cast<size_t>(n));
    for (int i = 0; i < n; ++i)
    {
        auto& cmd = points[static_cast<size_t>(i)];
        cmd.seq = 4;
        cmd.time_from_start_s = static_cast<double>(4 * n + i) * sample;
        cmd.position_rad[0] = 0.2 + 0.002 * static_cast<double>(i);
        cmd.velocity_rad_s[1] = -0.15;
        cmd.acceleration_rad_s2[2] = 0.4;
    }
    points.back().last_fragment = true;

    const auto decoded =
        decodeTrajectorySegment(encodeTrajectorySegment(points, JointWireUnit::Radians), JointWireUnit::Radians);
    ASSERT_TRUE(decoded) << decoded.message;
    EXPECT_EQ(decoded.value.seq, 4u);
    EXPECT_TRUE(decoded.value.last_fragment);
    ASSERT_EQ(decoded.value.points.size(), static_cast<size_t>(n));
    EXPECT_EQ(decoded.value.total_points, static_cast<std::uint32_t>(n));
    for (int i = 0; i < n; ++i)
    {
        const auto& got = decoded.value.points[static_cast<size_t>(i)];
        const auto& want = points[static_cast<size_t>(i)];
        EXPECT_EQ(got.seq, 4u);
        EXPECT_EQ(got.last_fragment, i + 1 == n);
        EXPECT_NEAR(got.time_from_start_s, want.time_from_start_s, 1e-9);
        EXPECT_NEAR(got.position_rad[0], want.position_rad[0], 1e-12);
        EXPECT_NEAR(got.velocity_rad_s[1], want.velocity_rad_s[1], 1e-12);
        EXPECT_NEAR(got.acceleration_rad_s2[2], want.acceleration_rad_s2[2], 1e-12);
    }

    const auto stop = decodeTrajectorySegment(encodeStopSegment(), JointWireUnit::Radians);
    ASSERT_TRUE(stop) << stop.message;
    EXPECT_TRUE(stop.value.points.empty());
    EXPECT_EQ(stop.value.seq, 0u);
    EXPECT_FALSE(stop.value.last_fragment);
}

TEST(AgilebotCodec, DecodeUint64Response)
{
    // header, property, data{data=0} — encode via the request envelope shape
    // and a one-field Uint64 message in field 3.
    std::string data;
    data.push_back(static_cast<char>(8));  // field 1 varint
    data.push_back(static_cast<char>(0));
    std::string payload;
    payload.push_back(static_cast<char>((3 << 3) | 2));
    payload.push_back(static_cast<char>(data.size()));
    payload += data;
    auto decoded = decodeUint64Response(payload);
    ASSERT_TRUE(decoded) << decoded.message;
    EXPECT_EQ(decoded.value, 0u);
}

TEST(AgilebotCodec, DecodeRpcTable)
{
    // data field 4 = RpcTable { element { path="/rpc_foo", hash=42 } }
    // path
    std::string elem;
    const std::string path = "/rpc_foo";
    elem.push_back(static_cast<char>((1 << 3) | 2));
    elem.push_back(static_cast<char>(path.size()));
    elem += path;
    elem.push_back(static_cast<char>((2 << 3) | 0));
    elem.push_back(static_cast<char>(42));

    std::string table;
    table.push_back(static_cast<char>((1 << 3) | 2));
    table.push_back(static_cast<char>(elem.size()));
    table += elem;

    std::string err;
    err.push_back(static_cast<char>(8));
    err.push_back(static_cast<char>(0));

    std::string payload;
    payload.push_back(static_cast<char>((3 << 3) | 2));
    payload.push_back(static_cast<char>(err.size()));
    payload += err;
    payload.push_back(static_cast<char>((4 << 3) | 2));
    payload.push_back(static_cast<char>(table.size()));
    payload += table;

    auto decoded = decodeRpcTableResponse(payload);
    ASSERT_TRUE(decoded) << decoded.message;
    ASSERT_EQ(decoded.value.size(), 1u);
    EXPECT_EQ(decoded.value[0].method, "rpc_foo");
    EXPECT_EQ(decoded.value[0].hash, 42u);
}
