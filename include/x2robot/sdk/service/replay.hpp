#pragma once
#include "v2/controller/replay.grpc.pb.h"
#include "x2robot/sdk/service/grpc_service.hpp"

namespace x2robot::sdk {
class Replay final : public client::detail::GrpcServiceClient<::xr::sdk::v2::Replay>
{
    using Base = client::detail::GrpcServiceClient<::xr::sdk::v2::Replay>;
    using Stub = ::xr::sdk::v2::Replay::StubInterface;

   public:
    explicit Replay(std::weak_ptr<client::ServiceContext> context) : Base(std::move(context))
    {
    }

    SdkResult<::xr::sdk::v2::ReplayCapabilities> GetReplayCapabilities(const ::xr::sdk::v2::ReplayCapabilityRequest& request,
                                                                       Deadline deadline = Deadline{30000}) const
    {
        return Unary<::xr::sdk::v2::ReplayCapabilities, ::xr::sdk::v2::ReplayCapabilitiesResult>(request, &Stub::GetReplayCapabilities, deadline,
                                                                                                 "GetReplayCapabilities");
    }

    SdkResult<::xr::sdk::v2::ReplayStatus> PrepareReplay(const ::xr::sdk::v2::PrepareReplayRequest& request,
                                                         Deadline deadline = Deadline{30000}) const
    {
        return Unary<::xr::sdk::v2::ReplayStatus, ::xr::sdk::v2::ReplayResult>(request, &Stub::PrepareReplay, deadline, "PrepareReplay");
    }

    SdkResult<::xr::sdk::v2::ReplayStatus> StartReplay(const ::xr::sdk::v2::StartReplayRequest& request, Deadline deadline = Deadline{30000}) const
    {
        return Unary<::xr::sdk::v2::ReplayStatus, ::xr::sdk::v2::ReplayResult>(request, &Stub::StartReplay, deadline, "StartReplay");
    }

    SdkResult<::xr::sdk::v2::ReplayStatus> GetReplayStatus(const ::xr::sdk::v2::ReplayTaskRequest& request, Deadline deadline = Deadline{30000}) const
    {
        return Unary<::xr::sdk::v2::ReplayStatus, ::xr::sdk::v2::ReplayResult>(request, &Stub::GetReplayStatus, deadline, "GetReplayStatus");
    }

    SdkResult<::xr::sdk::v2::ReplayStatus> CancelReplay(const ::xr::sdk::v2::ReplayTaskRequest& request, Deadline deadline = Deadline{30000}) const
    {
        return Unary<::xr::sdk::v2::ReplayStatus, ::xr::sdk::v2::ReplayResult>(request, &Stub::CancelReplay, deadline, "CancelReplay");
    }
};
}  // namespace x2robot::sdk
