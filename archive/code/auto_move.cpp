#include <stdint.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <iostream>

#include <nanomsg/nn.h>
#include <nanomsg/reqrep.h>
#include <nanomsg/ws.h>

#include <pb_encode.h>
#include <pb_decode.h>
#include <pb_common.h>
#include "protoc.h"
#include <time.h>

#include "tp_comm_test.h"


#define MAX_REQ_BUFFER_SIZE     (65535)

using namespace std;

int main(int argc, char* argv[])
{
    int needed_data_count = 1;
    if (argc < needed_data_count + 1)
    {
        cout << "more parameters are needed" << endl;
        return -1;
    }

    TpCommTest test;
    if (!test.initRpcSocket())
    {
        cout << "Request : socket init failed" << endl;
        return -1;
    }

    uint8_t buf[MAX_REQ_BUFFER_SIZE];
    int buf_size = MAX_REQ_BUFFER_SIZE;

    unsigned int hash_value = 0x000104B5;

    RequestMessageType_MotionInstruction msg;
    msg.header.time_stamp = 122;
    msg.property.authority = Comm_Authority_TP;

    cout << "auto_move [type] [vel] [acc] [pose-type] [j1 ~ j6 or xyzcba]";
    cout << "  [type]: 1 -> MOVEJ   2 -> MOVEL   3 -> MOVEC   4 -> MOVEB    5 -> JUMP   6 -> JUMP3   7 -> JUMP3CP" << endl;

    msg.data.motion_type = atoi(argv[1]);
    msg.data.vel = atof(argv[2]);
    msg.data.acc = atof(argv[3]);
    msg.data.targets_count = 1;
    {
        msg.data.targets[0].coord_type = atoi(argv[4]);
        if (msg.data.targets[0].coord_type == 1)
        {
            msg.data.targets[0].joint.data_count = 6;
            msg.data.targets[0].joint.data[0] = atof(argv[5]);
            msg.data.targets[0].joint.data[1] = atof(argv[6]);
            msg.data.targets[0].joint.data[2] = atof(argv[7]);
            msg.data.targets[0].joint.data[3] = atof(argv[8]);
            msg.data.targets[0].joint.data[4] = atof(argv[9]);
            msg.data.targets[0].joint.data[5] = atof(argv[10]);
        }
        else
        {
            msg.data.targets[0].pose.pose.data_count = 6;
            msg.data.targets[0].pose.pose.data[0] = atof(argv[5]);
            msg.data.targets[0].pose.pose.data[1] = atof(argv[6]);
            msg.data.targets[0].pose.pose.data[2] = atof(argv[7]);
            msg.data.targets[0].pose.pose.data[3] = atof(argv[8]);
            msg.data.targets[0].pose.pose.data[4] = atof(argv[9]);
            msg.data.targets[0].pose.pose.data[5] = atof(argv[10]);
            msg.data.targets[0].pose.posture.turn_cycle.data_count = 6;
            msg.data.targets[0].pose.posture.turn_cycle.data[0] = 0;
            msg.data.targets[0].pose.posture.turn_cycle.data[1] = 0;
            msg.data.targets[0].pose.posture.turn_cycle.data[2] = 0;
            msg.data.targets[0].pose.posture.turn_cycle.data[3] = 0;
            msg.data.targets[0].pose.posture.turn_cycle.data[5] = 0;
            msg.data.targets[0].pose.posture.turn_cycle.data[6] = 0;
            msg.data.targets[0].pose.posture.arm_left_right = 0;
            msg.data.targets[0].pose.posture.arm_back_front = 1;
            msg.data.targets[0].pose.posture.arm_up_down = 1;
            msg.data.targets[0].pose.posture.wrist_flip = 1;
            if(argc > 11  ) {
                msg.data.targets[0].pose.posture.arm_left_right = atoi(argv[11]);
                msg.data.targets[0].pose.posture.arm_back_front =  atoi(argv[12]);
                msg.data.targets[0].pose.posture.arm_up_down =  atoi(argv[13]);
                msg.data.targets[0].pose.posture.wrist_flip =  atoi(argv[14]);
            }
            if(argc > 15 ) {
                msg.data.targets[0].pose.posture.turn_cycle.data[0] = atoi(argv[15]);
                msg.data.targets[0].pose.posture.turn_cycle.data[1] = atoi(argv[16]);
                msg.data.targets[0].pose.posture.turn_cycle.data[2] = atoi(argv[17]);
                msg.data.targets[0].pose.posture.turn_cycle.data[3] = atoi(argv[18]);
                msg.data.targets[0].pose.posture.turn_cycle.data[5] = atoi(argv[19]);
                msg.data.targets[0].pose.posture.turn_cycle.data[6] = atoi(argv[20]);
            }
        }
    }

    msg.data.frame_id = -1;
    msg.data.frame_offset.valid = false;
    msg.data.is_rtcp = false;
    msg.data.is_swift = false;
    msg.data.signal_output.signal_type = 0;
    msg.data.tool_id = -1;
    msg.data.tool_offset.valid = false;

    cout << "motion type: " << msg.data.motion_type << ", vel: " << msg.data.vel << ", acc: " << msg.data.acc << endl;
    cout << "target tpye: " << msg.data.targets[0].coord_type << ", pose: "
                            << msg.data.targets[0].joint.data[0] << " "  << msg.data.targets[0].joint.data[1] << " "  << msg.data.targets[0].joint.data[2] << " " 
                            << msg.data.targets[0].joint.data[3] << " "  << msg.data.targets[0].joint.data[4] << " "  << msg.data.targets[0].joint.data[5] << endl;

    if (!test.generateRequestMessageType(hash_value, (void*)&msg, RequestMessageType_MotionInstruction_fields, buf, buf_size))
    {
        cout << "Request : encode buf failed" << endl;
        return -1;
    }

    if (!test.sendRequestBuf(buf, buf_size))
    {
        cout << "Request : send buf failed" << endl;
        return -1;
    }

    buf_size = MAX_REQ_BUFFER_SIZE;
    if (!test.recvResponseBuf(buf, buf_size))
    {
        cout << "Reply : recv buf failed, buf size = " << buf_size << endl;
        return -1;
    }

    ResponseMessageType_Uint64 recv_msg;
    unsigned int recv_hash = 0;
    if (!test.decodeResponseMessageType(recv_hash, (void*)&recv_msg, ResponseMessageType_Uint64_fields, buf, buf_size))
    {
        cout << "Reply : recv msg decode failed" << endl;
        return -1;
    }
    if (!test.checkHash(recv_hash, hash_value))
    {
        cout << "Reply : hash error ,hash = " << recv_hash << endl;
        return -1;
    }

    cout << "Reply : msg.header.time_stamp = " << recv_msg.header.time_stamp << endl;
    cout << "Reply : msg.header.package_left = " << recv_msg.header.package_left << endl;
    cout << "Reply : msg.header.error_code = " << recv_msg.header.error_code << endl;
    cout << "Reply : msg.property.authority = " << recv_msg.property.authority << endl;
    cout << "Reply : msg.data.data = 0x" << hex << recv_msg.data.data << endl;

    usleep(200000);

    return 0;
}
