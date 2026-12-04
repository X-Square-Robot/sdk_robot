#pragma once

#include "data_collection/replay.hpp"
#include "options.hpp"

namespace sdk_examples::v2 {

using StartLimits = std::map<std::string, double>;
inline StartLimits LoadStartLimits(const std::filesystem::path& path)
{
    StartLimits limits{{"joint_rad", .1}, {"position_m", .03}, {"orientation_rad", .1}, {"lift_m", .02},
                       {"gripper", .1}, {"chassis_position_m", .05}, {"chassis_yaw_rad", .1}, {"read_timeout_s", 3}};
    std::ifstream input(path);
    if (!input) throw std::runtime_error("cannot read start-check config: " + path.string());
    std::set<std::string> seen;
    bool section = false;
    std::string line;
    while (std::getline(input, line))
    {
        line = sdk_recording::Trim(line);
        if (line.empty() || line.front() == '#' || line.front() == ';') continue;
        if (line == "[start_check]" && !section) { section = true; continue; }
        const auto equal = line.find('=');
        if (!section || equal == std::string::npos) throw std::runtime_error("expected [start_check] and key=value");
        const auto key = sdk_recording::Trim(line.substr(0, equal));
        const auto text = sdk_recording::Trim(line.substr(equal + 1));
        if (!limits.count(key) || !seen.insert(key).second) throw std::runtime_error("unknown/duplicate start-check key: " + key);
        size_t parsed = 0;
        const double value = std::stod(text, &parsed);
        if (parsed != text.size() || !std::isfinite(value) || value <= 0)
            throw std::runtime_error("start-check limits must be finite and positive");
        limits.at(key) = value;
    }
    if (input.bad() || seen.size() != limits.size()) throw std::runtime_error("incomplete start-check configuration");
    if (limits.at("read_timeout_s") < .001 || limits.at("read_timeout_s") > 60)
        throw std::runtime_error("read_timeout_s must be between 0.001 and 60");
    return limits;
}

template <typename T>
inline T ReadStart(x2robot::sdk::SdkResult<T> result, const std::string& operation)
{
    if (!result.Ok()) throw std::runtime_error(operation + ": " + result.ErrorValue().error_message);
    return std::move(result.Value());
}

inline void FiniteStart(const std::vector<double>& values)
{
    if (values.empty() || !std::all_of(values.begin(), values.end(), [](double value) { return std::isfinite(value); }))
        throw std::runtime_error("expected nonempty finite values");
}

inline double RotationError(const geometry_msgs::Quaternion& a, const geometry_msgs::Quaternion& b)
{
    const std::vector<double> left{a.x(), a.y(), a.z(), a.w()}, right{b.x(), b.y(), b.z(), b.w()};
    FiniteStart(left); FiniteStart(right);
    const double aa = std::hypot(std::hypot(a.x(), a.y()), std::hypot(a.z(), a.w()));
    const double bb = std::hypot(std::hypot(b.x(), b.y()), std::hypot(b.z(), b.w()));
    if (!std::isfinite(aa+bb) || std::abs(aa-1) > .01 || std::abs(bb-1) > .01)
        throw std::runtime_error("orientation quaternion must be finite and approximately unit length");
    double dot = 0;
    for (size_t i = 0; i < 4; ++i) dot += (left[i]/aa)*(right[i]/bb);
    return 2 * std::acos(std::min(1.0, std::abs(dot)));
}

inline void ValidateAlignmentPose(const ReplayJointLimits& limits, const std::string& stream, const geometry_msgs::Pose& pose)
{
    const auto& p = pose.position();
    const auto& q = pose.orientation();
    const std::vector<double> values{p.x(), p.y(), p.z(), q.x(), q.y(), q.z(), q.w()};
    const auto norm = std::hypot(std::hypot(q.x(), q.y()), std::hypot(q.z(), q.w()));
    if (limits.Clamp(stream == "waist_end_pose" ? "waist_end_pose" : "arm_end_pose", values) != values || std::abs(norm-1.) > .001)
        throw std::runtime_error(stream + ": invalid quaternion or pose outside SDK command limits");
}

constexpr double kAlignmentPeriod = .05;

inline double AlignmentRate(const std::string& model, const std::string& name, size_t axis)
{
    if (name == "lift_joint_states" || (model == "quanta_x3" && name == "waist_joint_states" && axis == 0)) return .04;
    return .25;
}

inline void ProjectPose(const ReplayJointLimits& limits, const std::string& name, geometry_msgs::Pose& pose)
{
    const auto& p = pose.position();
    const auto& q = pose.orientation();
    std::vector<double> v{p.x(), p.y(), p.z(), q.x(), q.y(), q.z(), q.w()};
    FiniteStart(v);
    const double scale = std::max({std::abs(v[3]),std::abs(v[4]),std::abs(v[5]),std::abs(v[6])});
    if (scale == 0.) throw std::runtime_error(name + ": zero quaternion has no recorded orientation");
    for (size_t i=3; i<7; ++i) v[i] /= scale;
    const double norm = std::hypot(std::hypot(v[3],v[4]),std::hypot(v[5],v[6]));
    for (size_t i=3; i<7; ++i) v[i] /= norm;
    v = limits.Clamp(name == "waist_end_pose" ? "waist_end_pose" : "arm_end_pose", v);
    auto* pos = pose.mutable_position();
    pos->set_x(v[0]); pos->set_y(v[1]); pos->set_z(v[2]);
    auto* rot = pose.mutable_orientation();
    rot->set_x(v[3]); rot->set_y(v[4]); rot->set_z(v[5]); rot->set_w(v[6]);
    ValidateAlignmentPose(limits, name, pose);
}

inline void PlanRecordingPoses(ReplayEpisode& episode, const ReplayJointLimits& limits, bool joint_mode)
{
    if (joint_mode) return;
    size_t adjusted = 0;
    for (auto& record : episode.records) {
        if (ReplayPoseIndex(record.stream) < 0) continue;
        geometry_msgs::PoseStamped target;
        if (!target.ParseFromString(record.payload)) throw std::runtime_error(record.stream + ": invalid pose record");
        const auto before = target.pose().SerializeAsString();
        ProjectPose(limits, record.stream, *target.mutable_pose());
        if (target.pose().SerializeAsString() != before) {
            ++adjusted;
            record.payload = target.SerializeAsString();
        }
    }
    std::cout << "Pose plan: adjusted_records=" << adjusted << std::endl;
}

using StartRecords = std::map<std::string, const ReplayRecord*>;
inline StartRecords FirstRecords(const ReplayEpisode& episode, bool joint_mode)
{
    StartRecords first;
    for (const auto& record : episode.records)
        if (ReplayRecordApplies(record.stream, joint_mode)) first.emplace(record.stream, &record);
    return first;
}

inline bool IsManualArmStream(const std::string& name)
{
    return name == "left_arm_joint_states" || name == "right_arm_joint_states" ||
           name == "left_arm_end_pose" || name == "right_arm_end_pose";
}

inline bool ShowArmStartTargets(const StartRecords& first, const ReplayJointLimits& limits)
{
    bool has_arms = false;
    for (const auto& [name, record] : first) {
        if (!IsManualArmStream(name)) continue;
        has_arms = true;
        if (name == "left_arm_end_pose" || name == "right_arm_end_pose") {
            geometry_msgs::PoseStamped target;
            if (!target.ParseFromString(record->payload)) throw std::runtime_error(name + ": invalid pose");
            const auto& p = target.pose().position();
            const auto& q = target.pose().orientation();
            std::cout << name << " start: XYZ (m)=[" << p.x() << ", " << p.y() << ", " << p.z()
                      << "] quaternion (xyzw)=[" << q.x() << ", " << q.y() << ", " << q.z() << ", " << q.w()
                      << "] frame=" << target.header().frame_id() << std::endl;
        } else {
            sensor_msgs::JointState target;
            if (!target.ParseFromString(record->payload)) throw std::runtime_error(name + ": invalid joint state");
            const auto joints = limits.Clamp(name, {target.position().begin(), target.position().end()});
            std::cout << name << " start (rad): [";
            for (size_t i = 0; i < joints.size(); ++i) std::cout << (i ? ", " : "") << joints[i];
            std::cout << "]" << std::endl;
        }
    }
    return has_arms;
}

struct StartSample {
    std::vector<double> current, target;
    geometry_msgs::Pose current_pose, target_pose;
    double relative_error{0};
    bool passed{true};
};
using StartSamples = std::map<std::string, StartSample>;

// Use the SDK command order even for old recordings without joint names.
inline std::map<std::string, std::vector<double>> ReadX1StartPositions(
    x2robot::sdk::Robot& robot, const StartRecords& first, x2robot::sdk::Deadline deadline)
{
    static const std::map<std::string, std::vector<std::string>> groups{
        {"left_arm_joint_states", {"left_arm_joint1", "left_arm_joint2", "left_arm_joint3", "left_arm_joint4", "left_arm_joint5", "left_arm_joint6"}},
        {"right_arm_joint_states", {"right_arm_joint1", "right_arm_joint2", "right_arm_joint3", "right_arm_joint4", "right_arm_joint5", "right_arm_joint6"}},
        {"head_joint_states", {"head_pitch_joint", "head_yaw_joint"}},
        {"lift_joint_states", {"lift_joint"}},
    };
    std::map<std::string, std::vector<double>> snapshot;
    if (std::none_of(first.begin(), first.end(), [](const auto& record) { return groups.count(record.first); }))
        return snapshot;
    const auto state = ReadStart(robot.GetState().GetAllJointStates(deadline), "Replay start check failed: State.GetAllJointStates");
    if (state.name_size() != state.position_size()) throw std::runtime_error("invalid position count in /joint_states");
    std::map<std::string, double> by_name;
    for (int i = 0; i < state.name_size(); ++i) {
        if (state.name(i).empty() || !by_name.emplace(state.name(i), state.position(i)).second)
            throw std::runtime_error("empty or duplicate name in /joint_states");
    }
    for (const auto& [stream, names] : groups) {
        const auto record = first.find(stream);
        if (record == first.end()) continue;
        sensor_msgs::JointState target;
        if (!target.ParseFromString(record->second->payload)) throw std::runtime_error(stream + ": invalid joint record");
        if (target.name_size() && !std::equal(names.begin(), names.end(), target.name().begin(), target.name().end()))
            throw std::runtime_error(stream + ": recorded joint names/order differ from the SDK command order");
        for (const auto& name : names) {
            const auto position = by_name.find(name);
            if (position == by_name.end()) throw std::runtime_error(stream + ": missing from /joint_states: " + name);
            snapshot[stream].push_back(position->second);
        }
    }
    return snapshot;
}

inline StartSamples ReadStartState(x2robot::sdk::Robot& robot, const StartRecords& first, bool joint_mode,
                                   const StartLimits& limits, const ReplayJointLimits& joint_limits, bool verbose)
{
    StartSamples samples;
    std::vector<std::string> errors;
    const x2robot::sdk::Deadline deadline{static_cast<int64_t>(limits.at("read_timeout_s") * 1000)};
    std::map<std::string, std::vector<double>> x1_positions;
    if (joint_limits.Model() == "quanta_x1") x1_positions = ReadX1StartPositions(robot, first, deadline);
    const auto compare = [&](const std::string& name, const std::string& metric, double error, double limit) {
        if (!std::isfinite(error)) throw std::runtime_error("non-finite start error: " + name);
        const bool passed = error <= limit + std::max(1e-9, limit*1e-6);
        if (verbose) std::cout << "Start check: component=" << name << " metric=" << metric << " error=" << error
                  << " limit=" << limit << " " << (passed ? "OK" : "BLOCKED") << std::endl;
        if (IsManualArmStream(name) && !passed)
            errors.push_back(name + " " + metric + ": " + std::to_string(error) + " exceeds " +
                             std::to_string(limit) + "; manually position the arm and retry");
        auto& sample = samples[name];
        sample.passed = sample.passed && passed;
        sample.relative_error = std::max(sample.relative_error, error / limit);
    };
    const auto vector = [&](const std::string& name, const std::vector<double>& current,
                            const std::vector<double>& target, double limit) {
        FiniteStart(current); FiniteStart(target);
        if (current.size() != target.size()) throw std::runtime_error("current/recorded position count mismatch");
        if (!IsManualArmStream(name)) {
            const auto origin = joint_limits.Clamp(name, current);
            for (size_t i=0; i<current.size(); ++i) {
                if (std::abs(origin[i]-current[i]) > AlignmentRate(joint_limits.Model(), name, i) * kAlignmentPeriod)
                    throw std::runtime_error(name + ": feedback=" + std::to_string(current[i]) + " nearest legal=" +
                                             std::to_string(origin[i]) + "; no legal first step within slew limit");
            }
        }
        samples[name].current = current;
        samples[name].target = target;
        double error = 0;
        for (size_t i = 0; i < current.size(); ++i) error = std::max(error, std::abs(current[i]-target[i]));
        compare(name, "max_position_error", error, limit);
    };
    const auto pose = [&](const std::string& name, const geometry_msgs::Pose& current, const geometry_msgs::Pose& target) {
        ValidateAlignmentPose(joint_limits, name, target);
        if (!IsManualArmStream(name)) {
            auto origin = current;
            ProjectPose(joint_limits, name, origin);
            if (std::hypot(current.position().x()-origin.position().x(), current.position().y()-origin.position().y(),
                           current.position().z()-origin.position().z()) > .05 * kAlignmentPeriod)
                throw std::runtime_error(name + ": feedback position outside reachable first step");
        }
        samples[name].current_pose = current;
        samples[name].target_pose = target;
        const auto& c = current.position(); const auto& t = target.position();
        FiniteStart({c.x(), c.y(), c.z(), t.x(), t.y(), t.z()});
        compare(name, "translation_m", std::hypot(c.x()-t.x(), c.y()-t.y(), c.z()-t.z()), limits.at("position_m"));
        compare(name, "rotation_rad", RotationError(current.orientation(), target.orientation()), limits.at("orientation_rad"));
    };
    for (const auto& [name, record] : first)
    {
        try
        {
            if (name == "left_arm_end_pose" || name == "right_arm_end_pose" || name == "waist_end_pose")
            {
                geometry_msgs::PoseStamped target;
                if (!target.ParseFromString(record->payload)) throw std::runtime_error("invalid pose record");
                auto current = name == "waist_end_pose" ? ReadStart(robot.GetWaistController().GetEndPose(deadline), name) :
                    (name == "left_arm_end_pose" ? ReadStart(robot.GetLeftArmController().GetEndPose(deadline), name) :
                                                  ReadStart(robot.GetRightArmController().GetEndPose(deadline), name));
                if (!target.header().frame_id().empty() && !current.header().frame_id().empty() &&
                    target.header().frame_id() != current.header().frame_id())
                    throw std::runtime_error("recorded/current end-pose frames differ");
                pose(name, current.pose(), target.pose());
            }
            else if (name == "odometry")
            {
                nav_msgs::Odometry target;
                if (!target.ParseFromString(record->payload)) throw std::runtime_error("invalid odometry record");
                const auto current = ReadStart(robot.GetChassisController().GetOdometry(deadline), name);
                const auto& c = current.pose().pose(); const auto& t = target.pose().pose();
                FiniteStart({c.position().x(), c.position().y(), t.position().x(), t.position().y()});
                if (!target.header().frame_id().empty() && !current.header().frame_id().empty() &&
                    target.header().frame_id() != current.header().frame_id())
                    throw std::runtime_error("recorded/current odometry frames differ");
                RotationError(c.orientation(), t.orientation());
                samples[name].current = {c.position().x(), c.position().y(), QuaternionYaw(c.orientation())};
                samples[name].target = {t.position().x(), t.position().y(), QuaternionYaw(t.orientation())};
                if (verbose)
                    std::cout << "Odometry (x m, y m, yaw rad): current=[" << c.position().x() << ", " << c.position().y()
                              << ", " << QuaternionYaw(c.orientation()) << "], recorded=[" << t.position().x() << ", "
                              << t.position().y() << ", " << QuaternionYaw(t.orientation()) << "]" << std::endl;
                compare(name, "translation_m", std::hypot(c.position().x()-t.position().x(), c.position().y()-t.position().y()),
                        limits.at("chassis_position_m"));
                compare(name, "yaw_rad", std::abs(std::remainder(QuaternionYaw(c.orientation())-QuaternionYaw(t.orientation()),
                        2*std::acos(-1.0))), limits.at("chassis_yaw_rad"));
            }
            else if (IsGripperReplayStream(name))
            {
                double value;
                std::string error;
                if (!ReadReplayGripper(*record, &value, &error)) throw std::runtime_error(error);
                const double goal = joint_limits.Clamp(GripperPositionStream(name), {value}).front();
                if (verbose) std::cout << name << ": first playback position=" << goal << " (direct)" << std::endl;
            }
            else
            {
                sensor_msgs::JointState target;
                if (!target.ParseFromString(record->payload) || !target.position_size()) throw std::runtime_error("invalid/empty joint record");
                std::vector<double> positions(target.position().begin(), target.position().end());
                if (ReplayJointStream(name, joint_mode)) positions = joint_limits.Clamp(name, positions);
                const auto aggregate = x1_positions.find(name);
                if (aggregate != x1_positions.end())
                {
                    vector(name, aggregate->second, positions, limits.at(name == "lift_joint_states" ? "lift_m" : "joint_rad"));
                }
                else if (name == "head_joint_states")
                {
                    const auto current = ReadStart(robot.GetHeadController().GetPose(deadline), name);
                    vector(name, {current.pitch(), current.yaw()}, positions, limits.at("joint_rad"));
                }
                else if (name == "lift_joint_states")
                {
                    const auto current = ReadStart(robot.GetLiftController().GetLiftPosition(deadline), name);
                    vector(name, {current.position()}, positions, limits.at("lift_m"));
                }
                else
                {
                    const auto current = name == "waist_joint_states" ? ReadStart(robot.GetWaistController().GetJointStates(deadline), name) :
                        (name == "left_arm_joint_states" ? ReadStart(robot.GetLeftArmController().GetJointStates(deadline), name) :
                                                          ReadStart(robot.GetRightArmController().GetJointStates(deadline), name));
                    for (const auto* state : {&current, static_cast<const sensor_msgs::JointState*>(&target)})
                        if (state->name_size() && (state->name_size() != state->position_size() ||
                            std::set<std::string>(state->name().begin(), state->name().end()).size() != static_cast<size_t>(state->name_size())))
                            throw std::runtime_error("joint names must be unique and match the position count");
                    if (current.name_size() && target.name_size() &&
                        (current.name_size() != target.name_size() ||
                         !std::equal(current.name().begin(), current.name().end(), target.name().begin())))
                        throw std::runtime_error("joint names/order differ from the SDK command order");
                    vector(name, {current.position().begin(), current.position().end()}, positions, limits.at("joint_rad"));
                }
                if (verbose && name == "head_joint_states") {
                    const auto& current = samples.at(name).current;
                    std::cout << "Head start pitch/yaw (rad): feedback=[" << current.at(0) << ", " << current.at(1)
                              << "] planned=[" << positions.at(0) << ", " << positions.at(1) << "]" << std::endl;
                }
            }
        }
        catch (const std::exception& error)
        {
            errors.push_back(name + ": " + error.what());
            std::cerr << "Start check BLOCKED: " << errors.back() << std::endl;
        }
    }
    if (!errors.empty()) throw std::runtime_error("Replay start check failed: " + errors.front());
    return samples;
}

inline void RequireStartMatch(const StartSamples& samples)
{
    for (const auto& [name, sample] : samples)
        if (!sample.passed) throw std::runtime_error("Replay start check failed: " + name + " exceeds start tolerance");
    std::cout << "Start check passed: " << samples.size() << " feedback streams" << std::endl;
}
}  // namespace sdk_examples::v2
