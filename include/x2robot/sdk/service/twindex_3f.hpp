#pragma once

#include "v2/controller/twindex_3f.grpc.pb.h"
#include "x2robot/sdk/service/grpc_service.hpp"

namespace x2robot::sdk {

template <typename Service>
class TwinDex3FClient final : public client::detail::GrpcServiceClient<Service>
{
    using Base = client::detail::GrpcServiceClient<Service>;
    using Stub = typename Service::StubInterface;

   public:
    explicit TwinDex3FClient(std::weak_ptr<client::ServiceContext> context) : Base(std::move(context))
    {
    }

    SdkResult<void> SetJointPositions(const ::xr::sdk::v2::JointPositions& request, Deadline deadline = Deadline{200}) const
    {
        return this->template UnaryVoid<::xr::sdk::v2::EmptyResult>(request, &Stub::SetJointPositions, deadline, "SetJointPositions");
    }

    SdkResult<::sensor_msgs::JointState> GetJointStates(Deadline deadline = Deadline{200}) const
    {
        ::google::protobuf::Empty request;
        return this->template Unary<::sensor_msgs::JointState, ::xr::sdk::v2::JointStateResult>(request, &Stub::GetJointStates, deadline,
                                                                                                "GetJointStates");
    }

    SdkResult<ResultStreamHandle<::sensor_msgs::JointState>> GetJointStatesStream(Deadline deadline = Deadline{3000}) const
    {
        ::google::protobuf::Empty request;
        return this->template ServerStream<::sensor_msgs::JointState, ::xr::sdk::v2::JointStateResult>(request, &Stub::GetJointStatesStream, deadline,
                                                                                                       "GetJointStatesStream");
    }

    SdkResult<ResultStreamHandle<::sensor_msgs::CompressedImage>> GetPurlicueCameraStream(Deadline deadline = Deadline{3000}) const
    {
        ::google::protobuf::Empty request;
        return this->template ServerStream<::sensor_msgs::CompressedImage, ::xr::sdk::v2::CompressedImageResult>(
            request, &Stub::GetPurlicueCameraStream, deadline, "GetPurlicueCameraStream");
    }

    SdkResult<ResultStreamHandle<::sensor_msgs::CompressedImage>> GetPalmCameraStream(Deadline deadline = Deadline{3000}) const
    {
        ::google::protobuf::Empty request;
        return this->template ServerStream<::sensor_msgs::CompressedImage, ::xr::sdk::v2::CompressedImageResult>(request, &Stub::GetPalmCameraStream,
                                                                                                                 deadline, "GetPalmCameraStream");
    }
};

using LeftTwinDEX3F = TwinDex3FClient<::xr::sdk::v2::LeftTwinDEX3F>;
using RightTwinDEX3F = TwinDex3FClient<::xr::sdk::v2::RightTwinDEX3F>;

}  // namespace x2robot::sdk
