#pragma once

#include <vector>

#include "v2/controller/navigation.grpc.pb.h"
#include "x2robot/sdk/service/grpc_service.hpp"

namespace x2robot::sdk {

class Navigation final : public client::detail::GrpcServiceClient<::xr::sdk::v2::Navigation>
{
    using Service = ::xr::sdk::v2::Navigation;
    using Base = client::detail::GrpcServiceClient<Service>;
    using Stub = Service::StubInterface;

   public:
    explicit Navigation(std::weak_ptr<client::ServiceContext> context) : Base(std::move(context))
    {
    }

#define X2ROBOT_NAV_EMPTY(Method)                                                       \
    SdkResult<void> Method(Deadline deadline = Deadline{200}) const                     \
    {                                                                                   \
        ::google::protobuf::Empty request;                                              \
        return UnaryVoid<::xr::sdk::v2::EmptyResult>(request, &Stub::Method, deadline, #Method); \
    }

    X2ROBOT_NAV_EMPTY(StartMapping)
    SdkResult<void> StopMapping(const ::xr::sdk::v2::SaveMapParam& request, Deadline deadline = Deadline{1000}) const
    {
        return UnaryVoid<::xr::sdk::v2::EmptyResult>(request, &Stub::StopMapping, deadline, "StopMapping");
    }
    SdkResult<void> SetNavigationMode(const ::xr::sdk::v2::NavigationModeParam& request, Deadline deadline = Deadline{200}) const
    {
        return UnaryVoid<::xr::sdk::v2::EmptyResult>(request, &Stub::SetNavigationMode, deadline, "SetNavigationMode");
    }
    SdkResult<void> StartLocalization(const ::xr::sdk::v2::StartLocalizationParam& request, Deadline deadline = Deadline{1000}) const
    {
        return UnaryVoid<::xr::sdk::v2::EmptyResult>(request, &Stub::StartLocalization, deadline, "StartLocalization");
    }
    X2ROBOT_NAV_EMPTY(StopLocalization)
    // 允许 ROS 服务发现及取消操作在返回前完成。
    SdkResult<void> CancelMapping(Deadline deadline = Deadline{15000}) const
    {
        ::google::protobuf::Empty request;
        return UnaryVoid<::xr::sdk::v2::EmptyResult>(request, &Stub::CancelMapping, deadline, "CancelMapping");
    }
    X2ROBOT_NAV_EMPTY(CancelNavigation)

    /// 查询当前运行参数；JSON 原文和部分失败明细均保留在返回数据中。
    /// @param request 完整参数路径列表，只读借用；空 keys 表示查询全部。
    /// @param deadline 本次 RPC 的超时时长；默认一秒，不自动重试。
    /// @return Ok 表示 RPC/SDK 调用成功，还须检查 Value().success() 判断是否全部读到。
    SdkResult<::xr::sdk::v2::NavigationParametersData> GetParameters(const ::xr::sdk::v2::GetNavigationParametersRequest& request, Deadline deadline = Deadline{1000}) const
    {
        return Unary<::xr::sdk::v2::NavigationParametersData, ::xr::sdk::v2::NavigationParametersResult>(request, &Stub::GetParameters, deadline, "GetParameters");
    }

    /// 请求导航侧临时或永久修改整批参数；不解析或改写 JSON，不拆分提交。
    /// @param request JSON 对象字符串及 persistence，只读借用；数值使用原生 JSON 类型。
    /// @param deadline 本次 RPC 的超时时长；默认一秒，可由调用方覆盖。
    /// @return 保留 success、applied_keys 和失败明细；超时不能推断未写入，不自动重试。
    SdkResult<::xr::sdk::v2::SetNavigationParametersData> SetParameters(const ::xr::sdk::v2::SetNavigationParametersRequest& request, Deadline deadline = Deadline{1000}) const
    {
        return Unary<::xr::sdk::v2::SetNavigationParametersData, ::xr::sdk::v2::SetNavigationParametersResult>(request, &Stub::SetParameters, deadline, "SetParameters");
    }

    /// 恢复容器首次启动冻结的运行参数和参数文件基准。
    /// @param deadline RPC 超时时长，默认一秒；调用方可按恢复耗时覆盖。
    /// @return 保留 success、restored_keys 和失败明细；超时不自动重试。
    SdkResult<::xr::sdk::v2::ResetNavigationParametersData> ResetParameters(Deadline deadline = Deadline{1000}) const
    {
        const ::google::protobuf::Empty request;
        return Unary<::xr::sdk::v2::ResetNavigationParametersData, ::xr::sdk::v2::ResetNavigationParametersResult>(request, &Stub::ResetParameters, deadline, "ResetParameters");
    }

    SdkResult<void> LoadMap(const std::vector<::xr::sdk::v2::UploadRequest>& chunks, Deadline deadline = Deadline{120000}) const
    {
        return ClientStreamVoid<::xr::sdk::v2::UploadRequest, ::xr::sdk::v2::EmptyResult>(chunks, &Stub::LoadMap, deadline, "LoadMap");
    }

    SdkResult<ResultStreamHandle<::xr::sdk::v2::DownloadResponse>> ExportMap(const ::xr::sdk::v2::DownloadRequest& request,
                                                                         Deadline first_deadline = Deadline{3000}) const
    {
        return ServerStream<::xr::sdk::v2::DownloadResponse, ::xr::sdk::v2::DownloadResponseResult>(request, &Stub::ExportMap, first_deadline, "ExportMap");
    }

    SdkResult<::xr::sdk::v2::MapListData> GetMapList(Deadline deadline = Deadline{1000}) const
    {
        ::google::protobuf::Empty request;
        return Unary<::xr::sdk::v2::MapListData, ::xr::sdk::v2::MapListResult>(request, &Stub::GetMapList, deadline, "GetMapList");
    }

    SdkResult<::xr::sdk::v2::JsonData> GetHumanTrackingInfo(Deadline deadline = Deadline{1000}) const
    {
        ::google::protobuf::Empty request;
        return Unary<::xr::sdk::v2::JsonData, ::xr::sdk::v2::JsonResult>(request, &Stub::GetHumanTrackingInfo, deadline, "GetHumanTrackingInfo");
    }

    SdkResult<::xr::sdk::v2::JsonData> GetNavigationStatus(Deadline deadline = Deadline{1000}) const
    {
        ::google::protobuf::Empty request;
        return Unary<::xr::sdk::v2::JsonData, ::xr::sdk::v2::JsonResult>(request, &Stub::GetNavigationStatus, deadline, "GetNavigationStatus");
    }

#undef X2ROBOT_NAV_EMPTY
};

}  // namespace x2robot::sdk
