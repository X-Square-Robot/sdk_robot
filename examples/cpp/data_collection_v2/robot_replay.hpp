#pragma once
#include <cerrno>
#include <filesystem>
#include <iomanip>
#include <thread>

#include <spawn.h>
#include <sys/wait.h>

#include "data_collection_v2/options.hpp"
#include "interrupt.hpp"
#include "sdk_mode_cleanup.hpp"
#include "x2robot/sdk/file_integrity.hpp"
extern char** environ;
namespace sdk_examples::v2 {
template <class T>
T Checked(const x2robot::sdk::SdkResult<T>& result)
{
    if (!result.Ok()) throw std::runtime_error(result.ErrorValue().error_message);
    return result.Value();
}
inline void Checked(const x2robot::sdk::SdkResult<void>& result)
{
    if (!result.Ok()) throw std::runtime_error(result.ErrorValue().error_message);
}

inline void Package(std::string source,
                    const std::filesystem::path& dest,
                    const std::string& mode,
                    const std::vector<std::string>& streams,
                    const std::filesystem::path& limits)
{
    const auto tool = sdk_recording::Resource("examples/python/v2/data_collection_v2/robot_replay.py");
    std::vector<std::string> args{"python3", tool.string(), std::move(source), dest.string(), "--mode", mode};
    for (const auto& stream : streams)
    {
        args.push_back("--stream");
        args.push_back(stream);
    }
    if (!limits.empty())
    {
        args.push_back("--command-limits");
        args.push_back(limits.string());
    }
    std::vector<char*> argv;
    for (auto& arg : args) argv.push_back(arg.data());
    argv.push_back(nullptr);
    pid_t child;
    if (posix_spawnp(&child, argv[0], nullptr, nullptr, argv.data(), environ) != 0) throw std::runtime_error("could not start recording converter");
    int status;
    while (waitpid(child, &status, 0) < 0)
        if (errno != EINTR) throw std::runtime_error("cannot wait for converter");
    if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) throw std::runtime_error("trajectory conversion failed");
}

inline int RunRobotReplay(x2robot::sdk::Robot& robot,
                          std::string source,
                          const std::string& mode,
                          double speed,
                          bool yes,
                          bool stationary,
                          bool packaged,
                          const std::vector<std::string>& streams,
                          const std::filesystem::path& limits,
                          uint32_t alignment_timeout_s,
                          double alignment_speed)
{
    namespace api = ::xr::sdk::v2;
    namespace fs = std::filesystem;
    auto replay = robot.GetReplay();
    const auto caps = Checked(replay.GetReplayCapabilities({}));
    if (alignment_timeout_s && !caps.default_alignment_timeout_s())
        throw std::runtime_error("this robot does not support --alignment-timeout-s");
    if (alignment_speed && !caps.default_alignment_speed())
        throw std::runtime_error("this robot does not support --alignment-speed");
    if (!stationary && caps.default_alignment_timeout_s() && caps.default_alignment_speed())
        std::cout << "Alignment total timeout " << (alignment_timeout_s ? alignment_timeout_s : caps.default_alignment_timeout_s())
                  << " s, alignment speed " << (alignment_speed ? alignment_speed : caps.default_alignment_speed()) << "x, playback speed " << speed << "x\n";
    if (caps.model() != robot.ModelName()) throw std::runtime_error("replay model mismatch");
    const std::string id = x2robot::sdk::files::NewTransferId();
    auto scratch = fs::temp_directory_path() / ("sdk-replay-" + id);
    if (!fs::create_directory(scratch)) throw std::runtime_error("cannot create replay staging directory");
    struct Cleanup
    {
        fs::path dir;
        ~Cleanup()
        {
            std::error_code ec;
            fs::remove_all(dir, ec);
        }
    } cleanup{scratch};
    if (source.rfind("recordings:", 0) == 0)
    {
        auto raw = scratch / "recording.tar";
        Checked(robot.GetFiles().DownloadFile(source, raw.string()));
        source = raw.string();
    }
    auto path = scratch / "trajectory.tar";
    if (packaged)
        path = source;
    else
        Package(source, path, mode, streams, limits);
    auto receipt = Checked(robot.GetFiles().UploadFile(path.string(), "replay_uploads", id + ".tar", id));
    api::PrepareReplayRequest prepare;
    prepare.set_file_id(receipt.file_id());
    prepare.set_request_id(id);
    prepare.set_mode(mode);
    prepare.set_speed(speed);
    auto result = Checked(replay.PrepareReplay(prepare));
    api::ReplayTaskRequest task;
    task.set_replay_id(result.replay_id());
    std::cout << "replay_id=" << task.replay_id() << " file_id=" << receipt.file_id() << std::endl;
    auto wait = [&](const std::string& state) {
        for (;;)
        {
            auto status = Checked(replay.GetReplayStatus(task));
            if (status.state() == state) return status;
            if (status.state() == "FAILED" || status.state() == "CANCELLED") throw std::runtime_error(status.error_message());
            if (x2robot::examples::ExitRequestedBySignal()) throw std::runtime_error("replay interrupted");
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    };
    try
    {
        auto ready = wait("READY");
        bool arms = false, manipulator = false, chassis = false;
        for (const auto& part : ready.parts())
        {
            std::cout << part.ShortDebugString() << std::endl;
            arms |= part.stream().find("_arm_") != std::string::npos;
            manipulator |= arms || part.stream().rfind("waist_", 0) == 0;
            chassis |= part.stream() == "odometry";
        }
        if (chassis && !stationary)
            std::cout << "Chassis will align to the first recorded odometry pose, then follow the recorded path. "
                         "Check that the odometry coordinate system has not reset and the path is clear." << std::endl;
        if (arms || !yes)
        {
            std::cout << (arms ? "Confirm displayed arm starts (yes/no): " : "Press Enter to align and replay: ") << std::flush;
            std::string answer;
            if (!std::getline(std::cin, answer) || (arms && answer != "yes")) throw std::runtime_error("start declined");
        }
        api::RobotModeParam work;
        work.set_mode(api::SDK);
        if (!stationary) Checked(x2robot::examples::NoteWorkMode(work, robot.GetSystem().SetWorkMode(work, x2robot::sdk::Deadline{5000})));
        if (!stationary && manipulator)
        {
            api::ManipulatorControlModeParam cmd;
            cmd.set_mode(mode == "joint_pos" ? api::MANIPULATOR_JOINT_POSITIONS : api::MANIPULATOR_END_POSE);
            Checked(robot.GetRobotControl().SetManipulatorControlMode(cmd));
        }
        if (!stationary && chassis)
        {
            api::ChassisControlModeParam cmd;
            cmd.set_mode(api::VELOCITY);
            Checked(robot.GetChassisController().SetControlMode(cmd));
        }
        api::StartReplayRequest start;
        start.set_replay_id(task.replay_id());
        start.set_plan_digest(ready.plan_digest());
        start.set_confirm_start(arms);
        start.set_stationary_only(stationary);
        if (alignment_timeout_s) start.set_alignment_timeout_s(alignment_timeout_s);
        if (alignment_speed) start.set_alignment_speed(alignment_speed);
        Checked(replay.StartReplay(start));
        auto done = wait("COMPLETED");
        std::cout << done.DebugString();
        return 0;
    }
    catch (...)
    {
        Checked(replay.CancelReplay(task));
        auto end = std::chrono::steady_clock::now() + std::chrono::seconds(30);
        while (std::chrono::steady_clock::now() < end)
        {
            auto s = Checked(replay.GetReplayStatus(task)).state();
            if (s == "FAILED" || s == "CANCELLED" || s == "COMPLETED") break;
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        throw;
    }
}
}  // namespace sdk_examples::v2
