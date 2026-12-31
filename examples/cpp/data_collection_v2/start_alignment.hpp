#pragma once

#include "start_check.hpp"
#include "interrupt.hpp"

namespace sdk_examples::v2 {

inline void SetAlignmentVelocity(x2robot::sdk::Robot& robot, ::xr::sdk::v2::ChassisVelocity velocity)
{
    FiniteStart({velocity.vel_x(), velocity.vel_y(), velocity.vel_yaw()});
    const double speed = std::hypot(velocity.vel_x(), velocity.vel_y());
    if (speed > .10) {
        const double scale = std::nextafter(.10, 0.) / speed;
        velocity.set_vel_x(velocity.vel_x() * scale);
        velocity.set_vel_y(velocity.vel_y() * scale);
    }
    velocity.set_vel_yaw(std::clamp(velocity.vel_yaw(), -.25, .25));
    auto result = robot.GetChassisController().SetVelocity(velocity, x2robot::sdk::Deadline{500});
    if (!result.Ok()) throw std::runtime_error("chassis alignment: " + result.ErrorValue().error_message);
}

// Quanta X1 is differential drive. Lock the forward/reverse choice using
// the measured start heading so odometry noise cannot flip the approach.
class DifferentialStartApproach {
public:
    explicit DifferentialStartApproach(const StartSample& start)
    {
        const auto& c = start.current;
        const auto& t = start.target;
        direction_ = (t[0]-c[0])*std::cos(c[2]) + (t[1]-c[1])*std::sin(c[2]) < 0 ? -1 : 1;
    }

    double Update(const StartSample& sample, const StartLimits& limits)
    {
        const auto& c = sample.current;
        const auto& t = sample.target;
        const double dx = t[0]-c[0], dy = t[1]-c[1], distance = std::hypot(dx, dy);
        const double tau = 2 * std::acos(-1.);
        double speed = 0., steering, progress_error;
        if (distance <= limits.at("chassis_position_m")) {
            phase = "final-yaw";
            steering = std::remainder(t[2]-c[2], tau);
            progress_error = std::abs(steering) / limits.at("chassis_yaw_rad");
        } else {
            steering = std::remainder(std::atan2(direction_*dy, direction_*dx)-c[2], tau);
            if (std::abs(steering) > (phase == "drive" ? .25 : .10)) {
                phase = "turn";
                progress_error = std::abs(steering) / limits.at("chassis_yaw_rad");
            } else {
                phase = "drive";
                progress_error = distance / limits.at("chassis_position_m");
                speed = direction_ * std::min(.10, distance) * std::cos(steering);
            }
        }
        const auto slew = [](double previous, double requested, double rate) {
            const double step = rate * kAlignmentPeriod;
            return previous + std::clamp(requested-previous, -step, step);
        };
        velocity.set_vel_x(speed == 0. ? 0. : slew(velocity.vel_x(), speed, .10));
        velocity.set_vel_yaw(slew(velocity.vel_yaw(), std::clamp(2*steering, -.25, .25), .25));
        return progress_error;
    }

    std::string Describe(const StartSample& sample) const
    {
        const auto& c = sample.current;
        const auto& t = sample.target;
        std::ostringstream detail;
        detail << "odometry phase=" << phase << " distance_m=" << std::hypot(t[0]-c[0], t[1]-c[1])
               << " yaw_error_rad=" << std::remainder(t[2]-c[2], 2*std::acos(-1.))
               << " cmd_vx=" << velocity.vel_x() << " cmd_wz=" << velocity.vel_yaw();
        return detail.str();
    }

    std::string phase{"turn"};
    ::xr::sdk::v2::ChassisVelocity velocity;
private:
    int direction_;
};

inline void AlignStep(x2robot::sdk::Robot& robot, const ReplayRecord& first, const StartSample& sample,
                      double ramp, const ReplayJointLimits& limits, const SendStartRecord& send)
{
    const auto& name = first.stream;
    const auto& c = sample.current;
    const auto& t = sample.target;
    const double dt = kAlignmentPeriod * ramp;
    ReplayRecord step{0, name, {}};
    if (name == "odometry") {
        const double dx = t[0] - c[0], dy = t[1] - c[1], yaw = c[2];
        const double scale = std::min(1., .10 * ramp / std::max(std::hypot(dx, dy), 1e-12));
        ::xr::sdk::v2::ChassisVelocity velocity;
        velocity.set_vel_x(scale * (dx * std::cos(yaw) + dy * std::sin(yaw)));
        velocity.set_vel_y(scale * (dy * std::cos(yaw) - dx * std::sin(yaw)));
        velocity.set_vel_yaw(std::clamp(std::remainder(t[2] - yaw, 2 * std::acos(-1.)), -.25 * ramp, .25 * ramp));
        SetAlignmentVelocity(robot, velocity);
        return;
    }
    if (name.find("_end_pose") != std::string::npos) {
        const auto& a = sample.current_pose;
        const auto& b = sample.target_pose;
        auto origin = a;
        ProjectPose(limits, name, origin);
        const auto& p = origin.position();
        const double to_box = std::hypot(p.x()-a.position().x(), p.y()-a.position().y(), p.z()-a.position().z());
        if (to_box > .05 * dt) return;  // Wait for the ramp to admit the first legal point.
        const auto& q = b.position();
        const double distance = std::hypot(p.x()-q.x(), p.y()-q.y(), p.z()-q.z());
        const double angle = RotationError(a.orientation(), b.orientation());
        ReplayPoseTimeline path;
        if (!path.Add(0, origin) || !path.Add(1, b)) throw std::runtime_error("invalid alignment pose: " + name);
        geometry_msgs::PoseStamped cmd;
        *cmd.mutable_pose() = path.At(std::min({.25, distance ? (.05*dt-to_box)/distance : .25, angle ? .25*dt/angle : .25}));
        ValidateAlignmentPose(limits, name, cmd.pose());
        step.payload = cmd.SerializeAsString();
    } else {
        const auto origin = limits.Clamp(name, c);
        double ratio = .25;
        for (size_t i = 0; i < c.size(); ++i) {
            const double remaining = AlignmentRate(robot.ModelName(), name, i)*dt - std::abs(origin[i]-c[i]);
            if (remaining < 0.) return;  // No command until both slew and absolute limits can be met.
            if (t[i] != origin[i]) ratio = std::min(ratio, remaining / std::abs(t[i]-origin[i]));
        }
        std::vector<double> values;
        for (size_t i = 0; i < c.size(); ++i) values.push_back(origin[i] + ratio*(t[i]-origin[i]));
        sensor_msgs::JointState state;
        for (double v : limits.Clamp(name, values)) state.add_position(v);
        step.payload = state.SerializeAsString();
    }
    send(step);
}

inline void AlignStart(x2robot::sdk::Robot& robot, const StartRecords& first,
                       bool joint_mode, const StartLimits& limits, const ReplayJointLimits& joint_limits,
                       const SendStartRecord& send)
{
    using Clock = std::chrono::steady_clock;
    const auto deadline = Clock::now() + std::chrono::seconds(90);
    const auto samples = ReadStartState(robot, first, joint_mode, limits, joint_limits, false);
    const auto stop_base = [&] {
        SetAlignmentVelocity(robot, {});
    };
    // Base and torso motion can affect subsequent arm feedback.
    const auto rank = [](const std::string& name) {
        if (name == "odometry") return 0;
        if (name.rfind("waist_", 0) == 0 || name == "lift_joint_states") return 1;
        return 2;
    };
    std::vector<std::string> order;
    // Arm feedback is checked, but arm commands start on the playback timeline.
    for (const auto& entry : samples)
        if (!IsManualArmStream(entry.first)) order.push_back(entry.first);
    std::stable_sort(order.begin(), order.end(), [&](const auto& a, const auto& b) { return rank(a) < rank(b); });
    for (const auto& name : order) {
        const auto* record = first.at(name);
        const auto initial = ReadStartState(robot, {{name, record}}, joint_mode, limits, joint_limits, false);
        double settle_limit = .25;
        std::optional<DifferentialStartApproach> differential;
        if (name == "odometry" && robot.ModelName() == "quanta_x1") {
            differential.emplace(initial.at(name));
            settle_limit = 1.;
        }
        if (initial.at(name).relative_error <= settle_limit) continue;
        std::cout << "Aligning " << name << " to its recorded start" << std::endl;
        const auto start = Clock::now();
        auto progress = start;
        auto last_report = start - std::chrono::seconds(1);
        std::map<std::string, double> best_by_phase;
        try {
            for (unsigned settled = 0; settled < 3;) {
                auto sample = ReadStartState(robot, {{name, record}}, joint_mode, limits, joint_limits, false).at(name);
                const auto now = Clock::now();
                const auto previous_phase = differential ? differential->phase : name;
                const double error = differential ? differential->Update(sample, limits) : sample.relative_error;
                const auto& phase = differential ? differential->phase : name;
                if (differential) {
                    if (sample.relative_error <= settle_limit) differential->velocity.Clear();
                    if (phase != previous_phase || now-last_report >= std::chrono::seconds(1)) {
                        std::cout << "Aligning " << differential->Describe(sample) << std::endl;
                        last_report = now;
                    }
                }
                auto [best, inserted] = best_by_phase.emplace(phase, error);
                if (inserted || error < best->second - .02) {
                    progress = now;
                    best->second = error;
                }
                if (x2robot::examples::ExitRequestedBySignal()) throw std::runtime_error("alignment interrupted");
                if (now >= deadline || now-progress > std::chrono::seconds(5)) {
                    const auto detail = differential ? differential->Describe(sample) : name;
                    throw std::runtime_error(detail + (now >= deadline ? ": start alignment exceeded 90 s"
                                                                       : ": stopped making progress for 5 s"));
                }
                if (sample.relative_error <= settle_limit) {
                    ++settled;
                    if (name == "odometry") stop_base();
                } else {
                    settled = 0;
                    const auto elapsed = std::chrono::duration<double>(now-start).count();
                    if (differential) SetAlignmentVelocity(robot, differential->velocity);
                    else AlignStep(robot, *record, sample, std::min(1., elapsed+kAlignmentPeriod), joint_limits, send);
                }
                std::this_thread::sleep_for(std::chrono::duration<double>(kAlignmentPeriod));
            }
        } catch (...) {
            if (name == "odometry") stop_base();
            throw;
        }
        if (name == "odometry") stop_base();
    }
    RequireStartMatch(ReadStartState(robot, first, joint_mode, limits, joint_limits, true));
}
}  // namespace sdk_examples::v2
