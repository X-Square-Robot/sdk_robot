#include <charconv>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>

#include "data_collection/replay.hpp"
#include "interrupt.hpp"
#include "robot_replay.hpp"
#include "sdk_mode_cleanup.hpp"
#include "start_alignment.hpp"

namespace {
double Number(const std::string& text, const std::string& option, bool zero_allowed)
{
    size_t size = 0;
    const auto value = std::stod(text, &size);
    if (size != text.size() || !std::isfinite(value) || value < 0 || (!zero_allowed && value == 0))
    {
        throw std::runtime_error(option + " must be finite and " + (zero_allowed ? "nonnegative" : "positive"));
    }
    return value;
}

void Usage()
{
    std::cout << "Usage: data_replay_v2 <parsed-session/replay> [--address HOST:PORT]\n"
                 "  --mode joint_pos|end_pose (default: joint_pos)\n"
                 "  --speed N       playback speed (default: 1)\n"
                 "  --max-lag-ms N  client executor: drop late commands; 0 never drops (default: 0)\n"
                 "  --dry-run       print per-stream counts without connecting to a robot\n"
                 "  --check-only    read current state and check start without motion\n"
                 "  --command-limits FILE  command bounds for this device (default: bundled)\n"
                 "  --start-check-config FILE  client execution or local checks: start tolerances\n"
                 "  --executor robot|client  use robot (default) or legacy replay\n"
                 "  --alignment-timeout-s N  total alignment timeout in whole seconds (default: 120 s)\n"
                 "  --alignment-speed N  alignment only, 0.1 to 1 (default: 1, use 0.5 for half speed)\n"
                 "                       Quanta X1 Pro at 1x: head 0.75 rad/s, lift 120 mm/s, base 0.30 m/s and 0.75 rad/s\n"
                 "                       Example: --alignment-speed 0.5 --speed 1\n"
                 "  --stream NAME   select a recorded part (repeatable)\n"
                 "  --package       upload an existing trajectory tar with all its parts\n"
                 "  --stationary-only  require unchanged joint targets matching live state\n"
                 "  --yes           skip general prompt; recorded arms require explicit confirmation\n"
                 "Reads stream_*.pb from the rosbag converter's --replay-format both output.\n";
}
}  // namespace

int main(int argc, char** argv)
{
    std::unique_ptr<x2robot::sdk::Robot> robot;
    int code = 0;
    try
    {
        if (argc < 2 || std::string(argv[1]) == "--help" || std::string(argv[1]) == "-h")
        {
            Usage();
            return argc < 2 ? 1 : 0;
        }
        std::string address = "127.0.0.1:55051", mode = "joint_pos";
        double speed = 1, alignment_speed = 0;
        uint32_t alignment_timeout_s = 0;
        std::optional<double> max_lag_ms;
        std::string executor = "robot";
        std::vector<std::string> streams;
        bool stationary = false, packaged = false;
        bool dry_run = false, yes = false, check_only = false;
        std::optional<std::filesystem::path> start_config;
        std::filesystem::path command_config;
        for (int i = 2; i < argc; ++i)
        {
            const std::string arg = argv[i];
            const auto value = [&]() -> std::string {
                if (i + 1 >= argc) throw std::runtime_error("missing value for " + arg);
                return argv[++i];
            };
            if (arg == "--address")
                address = value();
            else if (arg == "--executor")
                executor = value();
            else if (arg == "--alignment-timeout-s")
            {
                const auto text = value();
                const auto end = text.data() + text.size();
                const auto parsed = std::from_chars(text.data(), end, alignment_timeout_s);
                if (parsed.ec != std::errc{} || parsed.ptr != end || !alignment_timeout_s)
                    throw std::runtime_error("--alignment-timeout-s must be an integer from 1 to 4294967295");
            }
            else if (arg == "--alignment-speed")
            {
                const auto text = value();
                const auto end = text.data() + text.size();
                const auto parsed = std::from_chars(text.data(), end, alignment_speed);
                if (parsed.ec != std::errc{} || parsed.ptr != end || !std::isfinite(alignment_speed) || alignment_speed < .1 || alignment_speed > 1)
                    throw std::runtime_error("--alignment-speed must be a number from 0.1 to 1");
            }
            else if (arg == "--stream")
                streams.push_back(value());
            else if (arg == "--stationary-only")
                stationary = true;
            else if (arg == "--package")
                packaged = true;
            else if (arg == "--mode")
                mode = value();
            else if (arg == "--speed")
                speed = Number(value(), arg, false);
            else if (arg == "--max-lag-ms")
                max_lag_ms = Number(value(), arg, true);
            else if (arg == "--dry-run")
                dry_run = true;
            else if (arg == "--check-only")
                check_only = true;
            else if (arg == "--command-limits")
                command_config = value();
            else if (arg == "--start-check-config")
                start_config = value();
            else if (arg == "--yes")
                yes = true;
            else
                throw std::runtime_error("unknown option: " + arg);
        }
        if (mode != "joint_pos" && mode != "end_pose") throw std::runtime_error("mode must be joint_pos or end_pose");
        if (dry_run && check_only) throw std::runtime_error("--dry-run and --check-only are mutually exclusive");
        if (executor != "robot" && executor != "client") throw std::runtime_error("executor must be robot or client");
        if ((alignment_timeout_s || alignment_speed) && (executor != "robot" || dry_run || check_only || stationary))
            throw std::runtime_error("--alignment-timeout-s and --alignment-speed require robot replay with alignment enabled");
        if (executor == "robot" && !dry_run && !check_only)
        {
            if (packaged && !streams.empty())
                throw std::runtime_error("--package cannot be combined with --stream; select parts from the original recording");
            if (packaged && !command_config.empty())
                throw std::runtime_error("--package cannot be combined with --command-limits; apply limits when packaging the recording");
            if (start_config)
                throw std::runtime_error("--start-check-config requires --executor client or a local check; sdk_server applies its own start tolerances");
            if (max_lag_ms)
                throw std::runtime_error("--max-lag-ms requires --executor client or a local check");
            auto connection = x2robot::sdk::Robot::Create(address, true);
            if (!connection.Ok()) throw std::runtime_error(connection.ErrorValue().error_message);
            robot = std::move(connection.Value());
            code = sdk_examples::v2::RunRobotReplay(*robot, argv[1], mode, speed, yes, stationary, packaged, streams, command_config,
                                                    alignment_timeout_s, alignment_speed);
        }
        else
        {
            if (stationary || packaged || !streams.empty()) throw std::runtime_error("selected options require robot execution");
            if (!start_config) start_config = sdk_recording::Resource("examples/cpp/data_collection_v2/replay.conf");
            const auto start_limits = sdk_examples::v2::LoadStartLimits(*start_config);
            auto episode = sdk_examples::LoadEpisode(argv[1]);
            if (!episode) return 1;
            std::ifstream manifest(std::filesystem::path(argv[1]) / "episode.json");
            const std::string text((std::istreambuf_iterator<char>(manifest)), {});
            const auto recorded_model = sdk_examples::ManifestString(text, "model");
            if (dry_run)
            {
                const sdk_examples::ReplayJointLimits limits(recorded_model, command_config);
                sdk_examples::v2::PlanRecordingPoses(*episode, limits, mode == "joint_pos");
                sdk_examples::ValidateReplayJointCommands(*episode, limits, mode == "joint_pos");
                sdk_examples::PrintReplayPlan(sdk_examples::AnalyzeEpisode(*episode, mode == "joint_pos"), mode == "joint_pos", speed, max_lag_ms.value_or(0));
                return 0;
            }
            if (sdk_examples::AnalyzeEpisode(*episode, mode == "joint_pos").applicable == 0)
            {
                std::cout << "Nothing to replay for the selected mode; no connection or commands needed\n";
                return 0;
            }
            if (x2robot::examples::ExitRequestedBySignal()) return 130;
            auto connected = x2robot::sdk::Robot::Create(address, true);
            if (!connected.Ok()) throw std::runtime_error(connected.ErrorValue().error_message);
            robot = std::move(connected.Value());
            if (!recorded_model.empty() && recorded_model != robot->ModelName())
                throw std::runtime_error("recorded model differs from the connected robot");
            const bool joint_mode = mode == "joint_pos";
            const sdk_examples::ReplayJointLimits joint_limits(robot->ModelName(), command_config);
            sdk_examples::v2::PlanRecordingPoses(*episode, joint_limits, joint_mode);
            sdk_examples::ValidateReplayJointCommands(*episode, joint_limits, joint_mode, check_only);
            const auto first = sdk_examples::v2::FirstRecords(*episode, joint_mode);
            const bool has_arms = sdk_examples::v2::ShowArmStartTargets(first, joint_limits);
            const auto samples = sdk_examples::v2::ReadStartState(*robot, first, joint_mode, start_limits, joint_limits, true);
            if (check_only)
            {
                sdk_examples::v2::RequireStartMatch(samples);
                std::cout << "PASS: start check only; no motion commands sent\n";
            }
            else
            {
                if (has_arms)
                {
                    std::cout << "Are the recorded arms at the displayed start poses? Type yes to confirm and begin replay: " << std::flush;
                    std::string answer;
                    if (!std::getline(std::cin, answer) || sdk_recording::Trim(answer) != "yes")
                    {
                        std::cout << "Replay cancelled before motion." << std::endl;
                        return 1;
                    }
                }
                else if (!yes)
                {
                    std::cout << "Press Enter to align to the recorded start and replay "
                                 "(check clear travel and odometry origin; Ctrl+C to cancel)..."
                              << std::flush;
                    std::string line;
                    if (!std::getline(std::cin, line)) return 1;
                }
                if (has_arms || !yes) sdk_examples::v2::ReadStartState(*robot, first, joint_mode, start_limits, joint_limits, false);
                if (x2robot::examples::ExitRequestedBySignal()) return 130;
                const auto align_before_playback = [&](const sdk_examples::SendStartRecord& send) {
                    sdk_examples::v2::AlignStart(*robot, first, joint_mode, start_limits, joint_limits, send);
                };
                x2robot::examples::RegisterIdleRestoreOnCtrlC(robot);
                sdk_examples::ReplayBehavior options;
                options.velocity_chassis_tracking = true;
                options.warn_and_continue = true;
                options.recorded_parts_only = true;
                options.command_limits = joint_limits;
                sdk_examples::EpisodeReplayer replayer(*robot, options);
                code = replayer.Replay(*episode, mode, speed, &x2robot::examples::ExitRequested(), max_lag_ms.value_or(0), true, align_before_playback) ? 0 : 1;
            }
        }
    }
    catch (const std::exception& error)
    {
        std::cerr << "FAIL: " << error.what() << '\n';
        code = 1;
    }
    if (robot)
    {
        if (!x2robot::examples::RestoreIdleModeOnExit(robot)) code = 1;
        if (!robot->Close().Ok()) code = 1;
    }
    return code;
}
