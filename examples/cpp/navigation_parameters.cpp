#include "x2robot/sdk/robot.hpp"

#include <chrono>
#include <iostream>
#include <string>

namespace {
namespace v2 = ::xr::sdk::v2;
using namespace x2robot::sdk;

/// 输出 result 的 SDK 错误或完整导航响应；返回调用与导航业务是否都成功。
/// @tparam T 查询、修改或恢复的 protobuf 数据类型。
template <typename T>
bool Print(const SdkResult<T>& result)
{
    if (!result.Ok())
    {
        std::cerr << result.ErrorValue().error_message << '\n';
        return false;
    }
    // 保留逐项失败信息；SDK Ok 不代表导航业务全部成功。
    std::cout << result.Value().DebugString();
    return result.Value().success();
}

/// 按 action 对 navigation 发起一次请求；argc/argv 提供键列表或 JSON 原文，不改变输入。
/// @return 调用与导航业务都成功时为 true；请求不自动拆分或重试。
bool Execute(const Navigation& navigation, const std::string& action, int argc, char** argv)
{
    constexpr auto deadline = std::chrono::seconds{3};
    if (action == "get")
    {
        v2::GetNavigationParametersRequest request;
        for (int index = 3; index < argc; ++index) request.add_keys(argv[index]);
        return Print(navigation.GetParameters(request, deadline));
    }
    if (action == "set-runtime" || action == "set-permanent")
    {
        v2::SetNavigationParametersRequest request;
        request.set_persistence(action == "set-permanent" ? v2::NAVIGATION_PARAMETER_PERSISTENCE_PERMANENT
                                                         : v2::NAVIGATION_PARAMETER_PERSISTENCE_RUNTIME);
        request.set_data(argv[3]);
        return Print(navigation.SetParameters(request, deadline));
    }
    return Print(navigation.ResetParameters(deadline));
}
}  // namespace

/// 从 argc/argv 读取地址与显式操作，执行一次 RPC 并关闭连接；成功返回零，失败返回一。
int main(int argc, char** argv)
{
    if (argc < 3)
    {
        std::cerr << "Usage: navigation_parameters ADDRESS get [KEY ...] | set-runtime JSON | set-permanent JSON | reset\n";
        return 1;
    }
    const std::string action{argv[2]};
    const bool get = action == "get";
    const bool set = action == "set-runtime" || action == "set-permanent";
    const bool reset = action == "reset";
    if ((!get && !set && !reset) || (set && argc != 4) || (reset && argc != 3))
    {
        std::cerr << "Invalid action or argument count\n";
        return 1;
    }
    auto connected = Robot::Create(argv[1], true);
    if (!connected.Ok())
    {
        std::cerr << connected.ErrorValue().error_message << '\n';
        return 1;
    }
    auto robot = std::move(connected.Value());
    const bool success = Execute(robot->GetNavigation(), action, argc, argv);
    const auto closed = robot->Close();
    return success && closed.Ok() ? 0 : 1;
}
