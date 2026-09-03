#include "microi_mpc/transport/agilebot_codec.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <limits>

namespace microi_mpc::transport
{
    namespace
    {
        constexpr int kWireVarint = 0;
        constexpr int kWire64 = 1;
        constexpr int kWireBytes = 2;
        constexpr int kWire32 = 5;
        constexpr int kAuthorityAdministrator = 3;

        void writeVarint(std::string* out, std::uint64_t value)
        {
            while (value >= 0x80u)
            {
                out->push_back(static_cast<char>(static_cast<unsigned char>((value & 0x7fu) | 0x80u)));
                value >>= 7;
            }
            out->push_back(static_cast<char>(static_cast<unsigned char>(value)));
        }

        void writeKey(std::string* out, std::uint32_t field, int wire)
        {
            writeVarint(out, (static_cast<std::uint64_t>(field) << 3) | static_cast<std::uint64_t>(wire));
        }

        void writeFixed64(std::string* out, std::uint64_t value)
        {
            for (int i = 0; i < 8; ++i)
            {
                out->push_back(static_cast<char>(static_cast<unsigned char>(value & 0xffu)));
                value >>= 8;
            }
        }

        void writeDouble(std::string* out, double value)
        {
            std::uint64_t bits = 0;
            static_assert(sizeof(double) == 8, "IEEE754 double");
            std::memcpy(&bits, &value, sizeof(bits));
            writeFixed64(out, bits);
        }

        void writeInt32(std::string* out, std::int32_t value)
        {
            writeVarint(out, static_cast<std::uint64_t>(static_cast<std::int64_t>(value)));
        }

        void writeUint32(std::string* out, std::uint32_t value) { writeVarint(out, value); }

        void writeUint64(std::string* out, std::uint64_t value) { writeVarint(out, value); }

        void writeBytes(std::string* out, std::string_view bytes)
        {
            writeVarint(out, bytes.size());
            out->append(bytes.data(), bytes.size());
        }

        void writeMessage(std::string* out, std::uint32_t field, const std::string& inner)
        {
            writeKey(out, field, kWireBytes);
            writeBytes(out, inner);
        }

        class Reader
        {
           public:
            explicit Reader(std::string_view bytes)
                : p_(reinterpret_cast<const unsigned char*>(bytes.data())), end_(p_ + bytes.size())
            {
            }

            [[nodiscard]] bool empty() const noexcept { return p_ >= end_; }

            bool varint(std::uint64_t* value)
            {
                std::uint64_t result = 0;
                int shift = 0;
                while (p_ < end_)
                {
                    const unsigned char byte = *p_++;
                    result |= static_cast<std::uint64_t>(byte & 0x7fu) << shift;
                    if ((byte & 0x80u) == 0)
                    {
                        *value = result;
                        return true;
                    }
                    shift += 7;
                    if (shift > 63)
                    {
                        return false;
                    }
                }
                return false;
            }

            bool next(std::uint32_t* field, int* wire)
            {
                std::uint64_t key = 0;
                if (!varint(&key))
                {
                    return false;
                }
                *field = static_cast<std::uint32_t>(key >> 3);
                *wire = static_cast<int>(key & 7u);
                return true;
            }

            bool skip(int wire)
            {
                switch (wire)
                {
                    case kWireVarint:
                    {
                        std::uint64_t unused = 0;
                        return varint(&unused);
                    }
                    case kWire64:
                        if (end_ - p_ < 8)
                        {
                            return false;
                        }
                        p_ += 8;
                        return true;
                    case kWire32:
                        if (end_ - p_ < 4)
                        {
                            return false;
                        }
                        p_ += 4;
                        return true;
                    case kWireBytes:
                    {
                        std::uint64_t len = 0;
                        if (!varint(&len) || static_cast<std::uint64_t>(end_ - p_) < len)
                        {
                            return false;
                        }
                        p_ += static_cast<std::size_t>(len);
                        return true;
                    }
                    default:
                        return false;
                }
            }

            bool fixed64(std::uint64_t* value)
            {
                if (end_ - p_ < 8)
                {
                    return false;
                }
                std::uint64_t bits = 0;
                for (int i = 0; i < 8; ++i)
                {
                    bits |= static_cast<std::uint64_t>(*p_++) << (8 * i);
                }
                *value = bits;
                return true;
            }

            bool lengthDelimited(std::string_view* out)
            {
                std::uint64_t len = 0;
                if (!varint(&len) || static_cast<std::uint64_t>(end_ - p_) < len)
                {
                    return false;
                }
                *out = std::string_view(reinterpret_cast<const char*>(p_), static_cast<std::size_t>(len));
                p_ += static_cast<std::size_t>(len);
                return true;
            }

           private:
            const unsigned char* p_;
            const unsigned char* end_;
        };

        std::string encodeTrajTime(const TrajTime& t)
        {
            std::string out;
            writeKey(&out, 1, kWireVarint);
            writeUint32(&out, t.sec);
            writeKey(&out, 2, kWireVarint);
            writeUint32(&out, t.nsec);
            return out;
        }

        std::string encodeDoubleList(const JointPosition& values)
        {
            std::string out;
            for (size_t i = 0; i < constants::kNumArmAxes; ++i)
            {
                writeKey(&out, 1, kWire64);
                writeDouble(&out, values[i]);
            }
            return out;
        }

        bool decodeDoubleList(std::string_view bytes, std::vector<double>* out)
        {
            Reader r(bytes);
            while (!r.empty())
            {
                std::uint32_t field = 0;
                int wire = 0;
                if (!r.next(&field, &wire))
                {
                    return false;
                }
                if (field == 1 && wire == kWire64)
                {
                    std::uint64_t bits = 0;
                    if (!r.fixed64(&bits))
                    {
                        return false;
                    }
                    double value = 0.0;
                    std::memcpy(&value, &bits, sizeof(value));
                    out->push_back(value);
                }
                else if (field == 1 && wire == kWireBytes)
                {
                    std::string_view packed;
                    if (!r.lengthDelimited(&packed) || (packed.size() % 8) != 0)
                    {
                        return false;
                    }
                    for (size_t i = 0; i < packed.size(); i += 8)
                    {
                        std::uint64_t bits = 0;
                        std::memcpy(&bits, packed.data() + i, 8);
                        double value = 0.0;
                        std::memcpy(&value, &bits, sizeof(value));
                        out->push_back(value);
                    }
                }
                else if (!r.skip(wire))
                {
                    return false;
                }
            }
            return true;
        }

        bool fillJoints(const std::vector<double>& src, JointPosition* dst)
        {
            if (src.size() < constants::kNumArmAxes)
            {
                return false;
            }
            for (size_t i = 0; i < constants::kNumArmAxes; ++i)
            {
                if (!std::isfinite(src[i]))
                {
                    return false;
                }
                (*dst)[i] = src[i];
            }
            return true;
        }

        bool decodeTrajTime(std::string_view bytes, TrajTime* out)
        {
            Reader r(bytes);
            while (!r.empty())
            {
                std::uint32_t field = 0;
                int wire = 0;
                if (!r.next(&field, &wire))
                {
                    return false;
                }
                if (wire != kWireVarint)
                {
                    if (!r.skip(wire))
                    {
                        return false;
                    }
                    continue;
                }
                std::uint64_t value = 0;
                if (!r.varint(&value))
                {
                    return false;
                }
                if (field == 1)
                {
                    out->sec = static_cast<std::uint32_t>(value);
                }
                else if (field == 2)
                {
                    out->nsec = static_cast<std::uint32_t>(value);
                }
            }
            return true;
        }

        bool decodePoint(std::string_view bytes, JointWireUnit unit, RealtimeCommand* out)
        {
            Reader r(bytes);
            std::vector<double> position;
            std::vector<double> velocity;
            std::vector<double> acceleration;
            TrajTime stamp;
            bool saw_time = false;
            while (!r.empty())
            {
                std::uint32_t field = 0;
                int wire = 0;
                if (!r.next(&field, &wire))
                {
                    return false;
                }
                if (wire != kWireBytes)
                {
                    if (!r.skip(wire))
                    {
                        return false;
                    }
                    continue;
                }
                std::string_view inner;
                if (!r.lengthDelimited(&inner))
                {
                    return false;
                }
                if (field == 1)
                {
                    if (!decodeTrajTime(inner, &stamp))
                    {
                        return false;
                    }
                    saw_time = true;
                }
                else if (field == 2)
                {
                    if (!decodeDoubleList(inner, &position))
                    {
                        return false;
                    }
                }
                else if (field == 3)
                {
                    if (!decodeDoubleList(inner, &velocity))
                    {
                        return false;
                    }
                }
                else if (field == 4)
                {
                    if (!decodeDoubleList(inner, &acceleration))
                    {
                        return false;
                    }
                }
            }
            JointPosition wire{};
            if (!fillJoints(position, &wire))
            {
                return false;
            }
            out->position_rad = jointsFromWire(wire, unit);
            if (velocity.size() >= constants::kNumArmAxes)
            {
                JointPosition vwire{};
                fillJoints(velocity, &vwire);
                out->velocity_rad_s = jointsFromWire(vwire, unit);
            }
            if (acceleration.size() >= constants::kNumArmAxes)
            {
                JointPosition awire{};
                fillJoints(acceleration, &awire);
                out->acceleration_rad_s2 = jointsFromWire(awire, unit);
            }
            if (saw_time)
            {
                out->time_from_start_s = trajTimeToSeconds(stamp);
            }
            return true;
        }

        std::string encodeTrajIoList()
        {
            std::string io;
            writeKey(&io, 1, kWireVarint);
            writeInt32(&io, -1);
            writeKey(&io, 2, kWireVarint);
            writeInt32(&io, 0);
            std::string list;
            writeMessage(&list, 1, io);
            return list;
        }

        std::string encodePoint(const RealtimeCommand& cmd, JointWireUnit unit)
        {
            std::string point;
            writeMessage(&point, 1, encodeTrajTime(secondsToTrajTime(cmd.time_from_start_s)));
            writeMessage(&point, 2, encodeDoubleList(jointsToWire(cmd.position_rad, unit)));
            writeMessage(&point, 3, encodeDoubleList(jointsToWire(cmd.velocity_rad_s, unit)));
            writeMessage(&point, 4, encodeDoubleList(jointsToWire(cmd.acceleration_rad_s2, unit)));
            writeMessage(&point, 5, encodeDoubleList(JointPosition{}));
            writeMessage(&point, 6, encodeTrajIoList());
            return point;
        }

        std::string encodeHeader()
        {
            std::string header;
            writeKey(&header, 1, kWireVarint);
            writeUint64(&header, 0);
            return header;
        }

        std::string encodeProperty()
        {
            std::string property;
            writeKey(&property, 1, kWireVarint);
            writeInt32(&property, kAuthorityAdministrator);
            return property;
        }

        std::string encodeRpcEnvelope(const std::string* data_field)
        {
            std::string out;
            writeMessage(&out, 1, encodeHeader());
            writeMessage(&out, 2, encodeProperty());
            if (data_field != nullptr)
            {
                writeMessage(&out, 3, *data_field);
            }
            return out;
        }

        bool decodeUint64Message(std::string_view bytes, std::uint64_t* value)
        {
            Reader r(bytes);
            bool saw = false;
            while (!r.empty())
            {
                std::uint32_t field = 0;
                int wire = 0;
                if (!r.next(&field, &wire))
                {
                    return false;
                }
                if (field == 1 && wire == kWireVarint)
                {
                    if (!r.varint(value))
                    {
                        return false;
                    }
                    saw = true;
                }
                else if (!r.skip(wire))
                {
                    return false;
                }
            }
            return saw;
        }

        std::string_view trimView(std::string_view text)
        {
            while (!text.empty() && std::isspace(static_cast<unsigned char>(text.front())))
            {
                text.remove_prefix(1);
            }
            while (!text.empty() && (std::isspace(static_cast<unsigned char>(text.back())) || text.back() == '\0'))
            {
                text.remove_suffix(1);
            }
            return text;
        }
    }  // namespace

    std::string rpcMethodFromPath(std::string_view path)
    {
        if (path.empty())
        {
            return {};
        }
        std::string out(path.substr(1));
        std::replace(out.begin(), out.end(), '/', '_');
        return out;
    }

    JointPosition jointsToWire(const JointPosition& rad, JointWireUnit unit) noexcept
    {
        return (unit == JointWireUnit::Degrees) ? radToDeg(rad) : rad;
    }

    JointPosition jointsFromWire(const JointPosition& wire, JointWireUnit unit) noexcept
    {
        return (unit == JointWireUnit::Degrees) ? degToRad(wire) : wire;
    }

    TrajTime secondsToTrajTime(double seconds) noexcept
    {
        TrajTime t;
        if (!std::isfinite(seconds) || seconds <= 0.0)
        {
            return t;
        }
        const double sec = std::floor(seconds);
        t.sec = static_cast<std::uint32_t>(sec);
        t.nsec = static_cast<std::uint32_t>(std::llround((seconds - sec) * 1.0e9));
        if (t.nsec >= 1000000000u)
        {
            ++t.sec;
            t.nsec = 0;
        }
        return t;
    }

    double trajTimeToSeconds(const TrajTime& t) noexcept
    {
        return static_cast<double>(t.sec) + static_cast<double>(t.nsec) * 1.0e-9;
    }

    std::string encodeTrajectorySegment(const RealtimeCommand& cmd, JointWireUnit unit)
    {
        return encodeTrajectorySegment(std::vector<RealtimeCommand>{cmd}, unit);
    }

    std::string encodeTrajectorySegment(const std::vector<RealtimeCommand>& points, JointWireUnit unit)
    {
        if (points.empty())
        {
            return encodeStopSegment();
        }
        std::string list;
        for (const auto& cmd : points)
        {
            writeMessage(&list, 1, encodePoint(cmd, unit));
        }
        const auto& head = points.front();
        std::string seg;
        writeMessage(&seg, 1, list);
        writeKey(&seg, 2, kWireVarint);
        writeUint32(&seg, static_cast<std::uint32_t>(points.size()));
        writeKey(&seg, 3, kWireVarint);
        writeUint32(&seg, head.seq);
        writeKey(&seg, 4, kWireVarint);
        writeUint32(&seg, points.back().last_fragment ? 1u : 0u);
        writeMessage(&seg, 5, encodeTrajTime(head.trajectory_time_stamp));
        return seg;
    }

    std::string encodeStopSegment()
    {
        std::string seg;
        writeMessage(&seg, 1, std::string{});
        writeKey(&seg, 2, kWireVarint);
        writeUint32(&seg, 0);
        writeKey(&seg, 3, kWireVarint);
        writeUint32(&seg, 0);
        writeKey(&seg, 4, kWireVarint);
        writeUint32(&seg, 0);
        writeMessage(&seg, 5, encodeTrajTime({}));
        return seg;
    }

    Result<DecodedSegment> decodeTrajectorySegment(std::string_view bytes, JointWireUnit unit)
    {
        DecodedSegment seg;
        Reader r(bytes);
        while (!r.empty())
        {
            std::uint32_t field = 0;
            int wire = 0;
            if (!r.next(&field, &wire))
            {
                return Result<DecodedSegment>::failure(ErrorCode::kProtocolError, "truncated TrajectorySegment");
            }
            if (wire == kWireBytes)
            {
                std::string_view inner;
                if (!r.lengthDelimited(&inner))
                {
                    return Result<DecodedSegment>::failure(ErrorCode::kProtocolError, "bad TrajectorySegment length");
                }
                if (field == 1)
                {
                    Reader list(inner);
                    while (!list.empty())
                    {
                        std::uint32_t sub = 0;
                        int sub_wire = 0;
                        if (!list.next(&sub, &sub_wire))
                        {
                            return Result<DecodedSegment>::failure(ErrorCode::kProtocolError, "truncated point_list");
                        }
                        if (sub == 1 && sub_wire == kWireBytes)
                        {
                            std::string_view point;
                            if (!list.lengthDelimited(&point))
                            {
                                return Result<DecodedSegment>::failure(ErrorCode::kProtocolError,
                                                                       "bad TrajectoryPoint");
                            }
                            RealtimeCommand cmd;
                            if (!decodePoint(point, unit, &cmd))
                            {
                                return Result<DecodedSegment>::failure(ErrorCode::kProtocolError,
                                                                       "TrajectoryPoint needs 6 finite positions");
                            }
                            seg.points.push_back(cmd);
                        }
                        else if (!list.skip(sub_wire))
                        {
                            return Result<DecodedSegment>::failure(ErrorCode::kProtocolError, "bad point_list field");
                        }
                    }
                }
                else if (field == 5)
                {
                    if (!decodeTrajTime(inner, &seg.trajectory_time_stamp))
                    {
                        return Result<DecodedSegment>::failure(ErrorCode::kProtocolError, "bad trajectory_time_stamp");
                    }
                }
                continue;
            }
            if (wire != kWireVarint)
            {
                if (!r.skip(wire))
                {
                    return Result<DecodedSegment>::failure(ErrorCode::kProtocolError, "bad TrajectorySegment field");
                }
                continue;
            }
            std::uint64_t value = 0;
            if (!r.varint(&value))
            {
                return Result<DecodedSegment>::failure(ErrorCode::kProtocolError, "bad TrajectorySegment varint");
            }
            if (field == 2)
            {
                seg.total_points = static_cast<std::uint32_t>(value);
            }
            else if (field == 3)
            {
                seg.seq = static_cast<std::uint32_t>(value);
            }
            else if (field == 4)
            {
                seg.last_fragment = (value != 0);
            }
        }
        if (seg.total_points == 0)
        {
            seg.total_points = static_cast<std::uint32_t>(seg.points.size());
        }
        for (auto& cmd : seg.points)
        {
            cmd.seq = seg.seq;
            cmd.last_fragment = false;
            cmd.trajectory_time_stamp = seg.trajectory_time_stamp;
        }
        if (!seg.points.empty())
        {
            seg.points.back().last_fragment = seg.last_fragment;
        }
        return Result<DecodedSegment>::success(std::move(seg));
    }

    std::string frameTcp(const std::string& payload, bool stop_prefix)
    {
        std::string frame;
        frame.resize(4 + payload.size());
        if (stop_prefix)
        {
            const std::int32_t marker = -1;
            std::memcpy(frame.data(), &marker, 4);
        }
        else
        {
            const auto n = static_cast<std::uint32_t>(payload.size());
            frame[0] = static_cast<char>(static_cast<unsigned char>((n >> 24) & 0xffu));
            frame[1] = static_cast<char>(static_cast<unsigned char>((n >> 16) & 0xffu));
            frame[2] = static_cast<char>(static_cast<unsigned char>((n >> 8) & 0xffu));
            frame[3] = static_cast<char>(static_cast<unsigned char>(n & 0xffu));
        }
        std::memcpy(frame.data() + 4, payload.data(), payload.size());
        return frame;
    }

    Result<TcpFrame> unframeTcp(std::string_view frame)
    {
        if (frame.size() < 4)
        {
            return Result<TcpFrame>::failure(ErrorCode::kProtocolError, "TCP frame shorter than length prefix");
        }
        TcpFrame out;
        std::int32_t le = 0;
        std::memcpy(&le, frame.data(), 4);
        if (le == -1)
        {
            out.stop_prefix = true;
            out.payload.assign(frame.substr(4));
            return Result<TcpFrame>::success(std::move(out));
        }
        const auto n = (static_cast<std::uint32_t>(static_cast<unsigned char>(frame[0])) << 24) |
                       (static_cast<std::uint32_t>(static_cast<unsigned char>(frame[1])) << 16) |
                       (static_cast<std::uint32_t>(static_cast<unsigned char>(frame[2])) << 8) |
                       static_cast<std::uint32_t>(static_cast<unsigned char>(frame[3]));
        if (frame.size() != 4u + n)
        {
            return Result<TcpFrame>::failure(ErrorCode::kProtocolError, "TCP frame length mismatch");
        }
        out.payload.assign(frame.substr(4));
        return Result<TcpFrame>::success(std::move(out));
    }

    AckParse parseAck(std::string_view text)
    {
        AckParse out;
        const auto trimmed = trimView(text);
        if (trimmed.size() < 3 || trimmed.substr(0, 3) != "ACK")
        {
            return out;
        }
        if (trimmed.size() == 3)
        {
            out.ok = true;
            out.is_stop = true;
            return out;
        }
        std::uint64_t seq = 0;
        for (size_t i = 3; i < trimmed.size(); ++i)
        {
            const unsigned char c = static_cast<unsigned char>(trimmed[i]);
            if (!std::isdigit(c))
            {
                return {};
            }
            seq = seq * 10u + static_cast<std::uint64_t>(c - '0');
            if (seq > std::numeric_limits<std::uint32_t>::max())
            {
                return {};
            }
        }
        out.ok = true;
        out.seq = static_cast<std::uint32_t>(seq);
        return out;
    }

    std::optional<std::string> popAck(std::string& buffer)
    {
        while (!buffer.empty() && std::isspace(static_cast<unsigned char>(buffer.front())))
        {
            buffer.erase(buffer.begin());
        }
        if (buffer.size() < 3 || buffer.compare(0, 3, "ACK") != 0)
        {
            return std::nullopt;
        }

        size_t end = buffer.find("ACK", 3);
        if (end == std::string::npos)
        {
            end = 3;
            while (end < buffer.size() && !std::isspace(static_cast<unsigned char>(buffer[end])))
            {
                ++end;
            }
            if (end == buffer.size() && !parseAck(buffer).ok)
            {
                return std::nullopt;
            }
        }

        std::string token = buffer.substr(0, end);
        if (!parseAck(token).ok)
        {
            return std::nullopt;
        }
        buffer.erase(0, end);
        while (!buffer.empty() && std::isspace(static_cast<unsigned char>(buffer.front())))
        {
            buffer.erase(buffer.begin());
        }
        return token;
    }

    std::string encodeFeedback(const JointFeedback& fb, JointWireUnit unit)
    {
        std::string out;
        writeMessage(&out, 1, encodeDoubleList(jointsToWire(fb.position_rad, unit)));
        writeMessage(&out, 2, encodeDoubleList(jointsToWire(fb.velocity_rad_s, unit)));
        writeMessage(&out, 3, encodeDoubleList(fb.effort));
        writeMessage(&out, 4, encodeTrajTime(fb.time_stamp));
        return out;
    }

    Result<JointFeedback> decodeFeedback(std::string_view bytes, JointWireUnit unit)
    {
        Reader r(bytes);
        std::vector<double> position;
        std::vector<double> velocity;
        std::vector<double> effort;
        TrajTime stamp;
        bool saw_stamp = false;
        while (!r.empty())
        {
            std::uint32_t field = 0;
            int wire = 0;
            if (!r.next(&field, &wire))
            {
                return Result<JointFeedback>::failure(ErrorCode::kProtocolError, "truncated FeedbackJointState");
            }
            if (wire != kWireBytes)
            {
                if (!r.skip(wire))
                {
                    return Result<JointFeedback>::failure(ErrorCode::kProtocolError, "bad FeedbackJointState field");
                }
                continue;
            }
            std::string_view inner;
            if (!r.lengthDelimited(&inner))
            {
                return Result<JointFeedback>::failure(ErrorCode::kProtocolError, "bad FeedbackJointState length");
            }
            if (field == 1)
            {
                if (!decodeDoubleList(inner, &position))
                {
                    return Result<JointFeedback>::failure(ErrorCode::kProtocolError, "bad position_list");
                }
            }
            else if (field == 2)
            {
                if (!decodeDoubleList(inner, &velocity))
                {
                    return Result<JointFeedback>::failure(ErrorCode::kProtocolError, "bad velocity_list");
                }
            }
            else if (field == 3)
            {
                if (!decodeDoubleList(inner, &effort))
                {
                    return Result<JointFeedback>::failure(ErrorCode::kProtocolError, "bad acceleration_list");
                }
            }
            else if (field == 4)
            {
                Reader tr(inner);
                while (!tr.empty())
                {
                    std::uint32_t tf = 0;
                    int tw = 0;
                    if (!tr.next(&tf, &tw))
                    {
                        return Result<JointFeedback>::failure(ErrorCode::kProtocolError, "bad time_stamp");
                    }
                    if (tw != kWireVarint)
                    {
                        if (!tr.skip(tw))
                        {
                            return Result<JointFeedback>::failure(ErrorCode::kProtocolError, "bad time_stamp wire");
                        }
                        continue;
                    }
                    std::uint64_t v = 0;
                    if (!tr.varint(&v))
                    {
                        return Result<JointFeedback>::failure(ErrorCode::kProtocolError, "bad time_stamp varint");
                    }
                    if (tf == 1)
                    {
                        stamp.sec = static_cast<std::uint32_t>(v);
                    }
                    else if (tf == 2)
                    {
                        stamp.nsec = static_cast<std::uint32_t>(v);
                    }
                }
                saw_stamp = true;
            }
        }

        JointFeedback fb;
        JointPosition wire{};
        if (!fillJoints(position, &wire))
        {
            return Result<JointFeedback>::failure(ErrorCode::kProtocolError, "feedback position needs 6 finite values");
        }
        fb.position_rad = jointsFromWire(wire, unit);
        if (velocity.size() >= constants::kNumArmAxes)
        {
            JointPosition vwire{};
            fillJoints(velocity, &vwire);
            fb.velocity_rad_s = jointsFromWire(vwire, unit);
            fb.has_velocity = true;
        }
        if (effort.size() >= constants::kNumArmAxes)
        {
            fillJoints(effort, &fb.effort);
        }
        if (saw_stamp)
        {
            fb.time_stamp = stamp;
        }
        return Result<JointFeedback>::success(fb);
    }

    std::string encodeRpcVoidRequest() { return encodeRpcEnvelope(nullptr); }

    std::string encodeRpcInt32Request(std::int32_t data)
    {
        std::string inner;
        writeKey(&inner, 1, kWireVarint);
        writeInt32(&inner, data);
        return encodeRpcEnvelope(&inner);
    }

    std::string encodeRpcStringRequest(std::string_view data)
    {
        std::string inner;
        writeKey(&inner, 1, kWireBytes);
        writeBytes(&inner, data);
        return encodeRpcEnvelope(&inner);
    }

    std::string wrapRpc(std::uint32_t hash, const std::string& payload)
    {
        std::string out;
        out.resize(4 + payload.size());
        std::memcpy(out.data(), &hash, 4);
        std::memcpy(out.data() + 4, payload.data(), payload.size());
        return out;
    }

    Result<std::string> unwrapRpc(std::string_view framed, std::uint32_t expected_hash)
    {
        if (framed.size() < 4)
        {
            return Result<std::string>::failure(ErrorCode::kProtocolError, "RPC frame shorter than hash");
        }
        std::uint32_t hash = 0;
        std::memcpy(&hash, framed.data(), 4);
        if (hash != expected_hash)
        {
            return Result<std::string>::failure(ErrorCode::kProtocolError, "RPC response hash mismatch");
        }
        return Result<std::string>::success(std::string(framed.substr(4)));
    }

    Result<std::vector<RpcTableEntry>> decodeRpcTableResponse(std::string_view payload)
    {
        Reader r(payload);
        std::uint64_t error_code = 0;
        bool saw_error = false;
        std::vector<RpcTableEntry> table;
        while (!r.empty())
        {
            std::uint32_t field = 0;
            int wire = 0;
            if (!r.next(&field, &wire))
            {
                return Result<std::vector<RpcTableEntry>>::failure(ErrorCode::kProtocolError, "truncated rpc table");
            }
            if (wire != kWireBytes)
            {
                if (!r.skip(wire))
                {
                    return Result<std::vector<RpcTableEntry>>::failure(ErrorCode::kProtocolError,
                                                                       "bad rpc table field");
                }
                continue;
            }
            std::string_view inner;
            if (!r.lengthDelimited(&inner))
            {
                return Result<std::vector<RpcTableEntry>>::failure(ErrorCode::kProtocolError, "bad rpc table length");
            }
            if (field == 3)
            {
                if (!decodeUint64Message(inner, &error_code))
                {
                    return Result<std::vector<RpcTableEntry>>::failure(ErrorCode::kProtocolError,
                                                                       "bad rpc table error_code");
                }
                saw_error = true;
            }
            else if (field == 4)
            {
                Reader table_reader(inner);
                while (!table_reader.empty())
                {
                    std::uint32_t tf = 0;
                    int tw = 0;
                    if (!table_reader.next(&tf, &tw))
                    {
                        return Result<std::vector<RpcTableEntry>>::failure(ErrorCode::kProtocolError,
                                                                           "truncated RpcTable");
                    }
                    if (tf != 1 || tw != kWireBytes)
                    {
                        if (!table_reader.skip(tw))
                        {
                            return Result<std::vector<RpcTableEntry>>::failure(ErrorCode::kProtocolError,
                                                                               "bad RpcTable field");
                        }
                        continue;
                    }
                    std::string_view elem;
                    if (!table_reader.lengthDelimited(&elem))
                    {
                        return Result<std::vector<RpcTableEntry>>::failure(ErrorCode::kProtocolError,
                                                                           "bad RpcTableElement");
                    }
                    Reader er(elem);
                    RpcTableEntry entry;
                    std::string path;
                    while (!er.empty())
                    {
                        std::uint32_t ef = 0;
                        int ew = 0;
                        if (!er.next(&ef, &ew))
                        {
                            return Result<std::vector<RpcTableEntry>>::failure(ErrorCode::kProtocolError,
                                                                               "truncated RpcTableElement");
                        }
                        if (ef == 1 && ew == kWireBytes)
                        {
                            std::string_view p;
                            if (!er.lengthDelimited(&p))
                            {
                                return Result<std::vector<RpcTableEntry>>::failure(ErrorCode::kProtocolError,
                                                                                   "bad rpc path");
                            }
                            path.assign(p);
                        }
                        else if (ef == 2 && ew == kWireVarint)
                        {
                            std::uint64_t h = 0;
                            if (!er.varint(&h))
                            {
                                return Result<std::vector<RpcTableEntry>>::failure(ErrorCode::kProtocolError,
                                                                                   "bad rpc hash");
                            }
                            entry.hash = static_cast<std::uint32_t>(h);
                        }
                        else if (!er.skip(ew))
                        {
                            return Result<std::vector<RpcTableEntry>>::failure(ErrorCode::kProtocolError,
                                                                               "bad RpcTableElement field");
                        }
                    }
                    entry.method = rpcMethodFromPath(path);
                    if (!entry.method.empty())
                    {
                        table.push_back(std::move(entry));
                    }
                }
            }
        }
        if (saw_error && error_code != 0)
        {
            return Result<std::vector<RpcTableEntry>>::failure(ErrorCode::kProtocolError,
                                                               "rpc table error_code=" + std::to_string(error_code));
        }
        if (table.empty())
        {
            return Result<std::vector<RpcTableEntry>>::failure(ErrorCode::kProtocolError, "empty rpc table");
        }
        return Result<std::vector<RpcTableEntry>>::success(std::move(table));
    }

    Result<std::uint64_t> decodeUint64Response(std::string_view payload)
    {
        Reader r(payload);
        std::uint64_t value = 0;
        bool saw = false;
        while (!r.empty())
        {
            std::uint32_t field = 0;
            int wire = 0;
            if (!r.next(&field, &wire))
            {
                return Result<std::uint64_t>::failure(ErrorCode::kProtocolError, "truncated Uint64 response");
            }
            if (field == 3 && wire == kWireBytes)
            {
                std::string_view inner;
                if (!r.lengthDelimited(&inner) || !decodeUint64Message(inner, &value))
                {
                    return Result<std::uint64_t>::failure(ErrorCode::kProtocolError, "bad Uint64 data");
                }
                saw = true;
            }
            else if (!r.skip(wire))
            {
                return Result<std::uint64_t>::failure(ErrorCode::kProtocolError, "bad Uint64 field");
            }
        }
        if (!saw)
        {
            return Result<std::uint64_t>::failure(ErrorCode::kProtocolError, "Uint64 response missing data");
        }
        return Result<std::uint64_t>::success(value);
    }

    Result<std::vector<double>> decodeDoubleListResponse(std::string_view payload)
    {
        Reader r(payload);
        std::uint64_t error_code = 0;
        bool saw_error = false;
        std::vector<double> values;
        bool saw_data = false;
        while (!r.empty())
        {
            std::uint32_t field = 0;
            int wire = 0;
            if (!r.next(&field, &wire))
            {
                return Result<std::vector<double>>::failure(ErrorCode::kProtocolError, "truncated DoubleList response");
            }
            if (wire != kWireBytes)
            {
                if (!r.skip(wire))
                {
                    return Result<std::vector<double>>::failure(ErrorCode::kProtocolError, "bad DoubleList field");
                }
                continue;
            }
            std::string_view inner;
            if (!r.lengthDelimited(&inner))
            {
                return Result<std::vector<double>>::failure(ErrorCode::kProtocolError, "bad DoubleList length");
            }
            if (field == 3)
            {
                if (!decodeUint64Message(inner, &error_code))
                {
                    return Result<std::vector<double>>::failure(ErrorCode::kProtocolError, "bad DoubleList error_code");
                }
                saw_error = true;
            }
            else if (field == 4)
            {
                if (!decodeDoubleList(inner, &values))
                {
                    return Result<std::vector<double>>::failure(ErrorCode::kProtocolError, "bad DoubleList data");
                }
                saw_data = true;
            }
        }
        if (saw_error && error_code != 0)
        {
            return Result<std::vector<double>>::failure(ErrorCode::kProtocolError,
                                                        "DoubleList error_code=" + std::to_string(error_code));
        }
        if (!saw_data)
        {
            return Result<std::vector<double>>::failure(ErrorCode::kProtocolError, "DoubleList response missing data");
        }
        return Result<std::vector<double>>::success(std::move(values));
    }

}  // namespace microi_mpc::transport
