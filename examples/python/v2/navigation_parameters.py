"""导航参数示例；set 操作依次演示 JSON 字符串和 dict，get/reset 各调用一次。"""

from __future__ import annotations

import argparse
import json

import x2robot_sdk
from x2robot.sdk import v2


def main() -> int:
    """解析服务器地址并执行操作；set 的两轮独立检查结果，任一失败即停止并关闭连接。"""
    parser = argparse.ArgumentParser(description="Query, set or reset navigation parameters")
    parser.add_argument("server", help="gRPC server address, e.g. 127.0.0.1:55051")
    parser.add_argument("action", choices=("get", "set-runtime", "set-permanent", "reset"))
    parser.add_argument("--key", action="append", default=[], help="Full parameter key; repeat to select multiple keys")
    parser.add_argument("--data", help="Optional JSON object override for both update rounds")
    parser.add_argument("--timeout", type=float, default=3.0, help="RPC timeout in seconds")
    args = parser.parse_args()
    # 两轮使用独立输入；默认值可直接编辑，--data 则用同一批指定值演示两种输入形式。
    json_parameters = args.data if args.data is not None else """{
        "controller_server.MPPI.vx_max": 0.4,
        "planner_server.Lattice.change_goal_method": 0
    }"""
    try:
        dict_parameters = json.loads(args.data) if args.data is not None else {
            "controller_server.MPPI.vx_max": 0.6,
            "planner_server.Lattice.change_goal_method": 1,
        }
    except ValueError as error:
        parser.error(f"--data must be a JSON object: {error}")
    if not isinstance(dict_parameters, dict):
        parser.error("--data must be a JSON object")
    connected = x2robot_sdk.connect(args.server, force_grpc=True)
    if not connected.is_success or connected.data is None:
        print(connected.error)
        return 1
    robot = connected.data
    try:
        # get 的空 keys 代表查询全部；set 明确执行字符串、字典两轮写入。
        if args.action == "get":
            result = robot.navigation.get_parameters(v2.GetNavigationParametersRequest(keys=args.key), timeout=args.timeout)
        elif args.action in ("set-runtime", "set-permanent"):
            persistence = v2.NavigationParameterPersistence.PERMANENT if args.action == "set-permanent" else v2.NavigationParameterPersistence.RUNTIME
            # 第一轮直接传 JSON 字符串，SDK 原样发送。
            json_result = robot.navigation.set_parameters(json_parameters, persistence=persistence, timeout=args.timeout)
            if not json_result.is_success or json_result.data is None:
                print("JSON update failed:", json_result.error)
                return 1
            print("JSON update:", json_result.data.to_json(indent=2))
            if not json_result.data.success:
                return 1

            # 第二轮直接传 dict，SDK 内部序列化；不复用第一轮的输入或结果变量。
            dict_result = robot.navigation.set_parameters(dict_parameters, persistence=persistence, timeout=args.timeout)
            if not dict_result.is_success or dict_result.data is None:
                print("Dictionary update failed:", dict_result.error)
                return 1
            print("Dictionary update:", dict_result.data.to_json(indent=2))
            return 0 if dict_result.data.success else 1
        else:
            result = robot.navigation.reset_parameters(timeout=args.timeout)
        if not result.is_success or result.data is None:
            print(result.error)
            return 1
        data = result.data
        print(data.to_json(indent=2))
        if isinstance(data, v2.NavigationParametersData):
            # JSON 原生数字经 loads 还原为 Python float/int，不按 value_type 猜测字符串类型。
            print(json.dumps(json.loads(data.value), indent=2, ensure_ascii=True))
        return 0 if data.success else 1
    finally:
        robot.close()


if __name__ == "__main__":
    raise SystemExit(main())
