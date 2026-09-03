#!python

"""
Copyright © 2016 Agilebot Robotics Ltd. All rights reserved.
Author: Hanyu.Ye, Dec-01-2024
Instruction: 实时轨迹类

MicroiMPC note: archived SDK reference only (not used on the RT path).
Vendored protos: proto/agilebot/
Wire protocol:   docs/protocol_agilebot_realtime.md
"""

import logging
import socket
import struct
from Agilebot.IR.A.controller_proto_pb2.message_type.motion_trajectory_pb2 import (
    TrajectorySegment,
    FeedbackJointState,
)
from Agilebot.IR.A.real_time_trajectory._utils import TCPSocket
from Agilebot.IR.A.status_code import StatusCodeEnum
from Agilebot.IR.A.utils import Controller
from Agilebot.IR.A.controller_proto_pb2.controller_rpc_method import (
    ENTER_TRAJECTORY_CONTROL,
    EXIT_TRAJECTORY_CONTROL,
    SET_TRAJECTORY_CONTROL_FIFO_SIZE,
    SET_SUBSCRIBE_JOINT_PARAMS,
)

logger = logging.getLogger(__name__)


class RealTimeTrajectory(TCPSocket):
    def __init__(self, controller_ip: str, controller: Controller = None):
        """
        初始化实时轨迹类
        :param controller: 控制器对象，用于发送请求和接收响应。
        """
        super().__init__(controller_ip, 5604)
        self.__controller = controller

    def send_trajectory(self, t_seg: TrajectorySegment) -> StatusCodeEnum:
        """
        发送实时轨迹给机器人控制柜
        :param t_seg: 详见proto中的注释
        :return: StatusCodeEnum
        """
        res = StatusCodeEnum.SERVER_ERR
        try:
            self._send(t_seg.SerializeToString())
            if self._rec().decode() == f"ACK{t_seg.seq}":
                res = StatusCodeEnum.OK
        except Exception as e:
            logger.error(
                f"[RealTimeTrajectory] seq: {t_seg.seq} send_trajectory error: {str(e)}"
            )
            res = StatusCodeEnum.SERVER_ERR
        return res

    def enter_trajectory_control(self) -> StatusCodeEnum:
        """
        进入实时轨迹控制模式
        :return: StatusCodeEnum
        """
        self._connect()
        req = ENTER_TRAJECTORY_CONTROL.request()
        req.data.data = 0
        res = ENTER_TRAJECTORY_CONTROL.response()
        return self.__controller.req_controller(
            ENTER_TRAJECTORY_CONTROL.method, req, res
        )

    def exit_trajectory_control(self) -> StatusCodeEnum:
        """
        退出实时轨迹控制模式
        :return: StatusCodeEnum
        """
        ret = StatusCodeEnum.SERVER_ERR
        try:
            req = EXIT_TRAJECTORY_CONTROL.request()
            req.data.data = 0
            res = EXIT_TRAJECTORY_CONTROL.response()
            ret = self.__controller.req_controller(
                EXIT_TRAJECTORY_CONTROL.method, req, res
            )
        except Exception as e:
            logger.error(f"[rt_trajectory] exit_trajectory_control error: {str(e)}")
        finally:
            self._close()
            return ret

    def set_trajectory_control_fifo_size(self, fifo_size: int) -> StatusCodeEnum:
        """
        调整实时控制点位缓存大小
        :return: StatusCodeEnum
        """
        req = SET_TRAJECTORY_CONTROL_FIFO_SIZE.request()
        res = SET_TRAJECTORY_CONTROL_FIFO_SIZE.response()
        req.data.data = fifo_size
        return self.__controller.req_controller(
            SET_TRAJECTORY_CONTROL_FIFO_SIZE.method, req, res
        )

    def stop_trajectory_control(self) -> StatusCodeEnum:
        """
        实时轨迹 二类停止
        让机器人当前停止执行实时轨迹
        :return: StatusCodeEnum
        """
        res = StatusCodeEnum.SERVER_ERR
        try:
            stop_seg = TrajectorySegment()
            stop_seg.point_list.data.extend([])
            stop_seg.total_points = 0
            stop_seg.seq = 0
            stop_seg.last_fragment = 0
            stop_seg.trajectory_time_stamp.sec = 0
            stop_seg.trajectory_time_stamp.nsec = 0
            self._send(stop_seg.SerializeToString(), True)
            if self._rec().decode() == "ACK":
                res = StatusCodeEnum.OK
            else:
                logger.error(f"[RealTimeTrajectory] stop_trajectory_control failed!")
        except Exception as e:
            logger.error(
                f"[RealTimeTrajectory] stop_trajectory_control error: {str(e)}"
            )
        finally:
            return res

    def __set_subscribe_joint_params(self, op: str = "") -> StatusCodeEnum:
        """
        传入客户端的ip 代表开始订阅数据 如果传入空串"" 则停止订阅数据
        :param op:
        :return: StatusCodeEnum
        """
        req = SET_SUBSCRIBE_JOINT_PARAMS.request()
        res = SET_SUBSCRIBE_JOINT_PARAMS.response()
        req.data.data = op
        return self.__controller.req_controller(
            SET_SUBSCRIBE_JOINT_PARAMS.method, req, res
        )

    def subscribe_joint_stream(self) -> StatusCodeEnum:
        """
        开始订阅机器人joint信息流
        :return: StatusCodeEnum
        """
        return self.__set_subscribe_joint_params("1 " + self.__controller.local_ip)

    def unsubscribe_joint_stream(self) -> StatusCodeEnum:
        """
        结束订阅机器人joint信息流
        :return: StatusCodeEnum
        """
        return self.__set_subscribe_joint_params("0 " + self.__controller.local_ip)
