#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <pthread.h>
#include <protoc.h>
#include <comm_interface/comm_interface.h>
#include <error_code.h>
#include <nanomsg/nn.h>
#include <nanomsg/ws.h>
#include <nanomsg/pubsub.h>
#include <nanomsg/reqrep.h>
#include <pb_decode.h>
#include <pb_encode.h>
#include <pthread.h>
#include <fstream>
#include <sys/time.h>
#include "thread_help.h"
#include "common_log.h"

using namespace std;
double getTime(struct timeval start, struct timeval end)
{
    return double(end.tv_sec - start.tv_sec) + 0.000001 * (end.tv_usec - start.tv_usec);
}


#define MAX_SEND_NUM (16)
#define MAX_BUFFER_SIZE (65535)
#define TRAJECTORY_WRITE_FILE 0

#define TRAJ_SERVER_IP "192.168.110.2"
#define TRAJ_SERVER_PORT "5604"
#define DEBUG_SUBSCRIBE 1
#define DEBUG_SEND_TRAJECTORY_SEG 0
fst_log::Logger *log_ptr_;

using namespace std;

struct Thr_Args {
    char ip[16];
    char fname[255];
    char seq[32];
};
/*
函数描述: 发送指定的字节数
函数参数:
    - fd: 通信的文件描述符(套接字)
    - msg: 待发送的原始数据
    - size: 待发送的原始数据的总字节数
函数返回值: 函数调用成功返回发送的字节数, 发送失败返回-1
*/
int writen(int fd, const char* msg, int size)
{
    const char* buf = msg;
    int count = size;
    while (count > 0)
    {
        int len = send(fd, buf, count, 0);
        if (len == -1)
        {
            close(fd);
            return -1;
        }
        else if (len == 0)
        {
            continue;
        }
        buf += len;
        count -= len;
    }
    return size;
}
/*
函数描述: 接收指定的字节数
函数参数:
    - fd: 通信的文件描述符(套接字)
    - buffer: 存储待接收数据的内存的起始地址
    - size: 指定要接收的字节数
函数返回值: 函数调用成功返回发送的字节数, 发送失败返回-1
*/
int readn(int fd, uint8_t* buffer, int size)
{
    int left = size;
    int readBytes = 0;
    uint8_t* ptr = buffer;
    while (left)
    {
        readBytes = read(fd, ptr, left);
        if (readBytes == -1)
        {
            if (errno == EINTR)
            {
                readBytes = 0;
            }
            else
            {
                FST_WARN("errno:%d, errstr: %s", errno, strerror(errno));
                return -1;
            }
        }
        else if (readBytes == 0)
        {
            FST_WARN("Disconnected by peer ...");
            return 0;
        }
        left -= readBytes;
        ptr += readBytes;
    }
    return size - left;
}
/*
函数描述: 发送带有数据头的数据包
函数参数:
    - cfd: 通信的文件描述符(套接字)
    - msg: 待发送的原始数据
    - len: 待发送的原始数据的总字节数
函数返回值: 函数调用成功返回发送的字节数, 发送失败返回-1
*/
int sendMsg(int cfd, char* msg, int len)
{
   if(msg == NULL || len <= 0 || cfd <=0)
   {
       return -1;
   }
   // 申请内存空间: 数据长度 + 包头4字节(存储数据长度)
   char* data = (char*)malloc(len+4);
   int bigLen = htonl(len);
   memcpy(data, &bigLen, 4);
   memcpy(data+4, msg, len);
   // 发送数据
   int ret = writen(cfd, data, len+4);
   // 释放内存
   free(data);
   return ret;
}

static void* recv_send_socket2(void *arg)
{
    Thr_Args *args = (Thr_Args*)arg;
    char *ip = args->ip;
    char *fname = args->fname;
    char *seq = args->seq;
    int sockfd2 = socket(AF_INET, SOCK_DGRAM, 0);
    if(sockfd2 < 0)
    {
        perror("socket");
        exit(1);
    }
    // struct sockaddr_in dist_addr;
    // dist_addr.sin_family = AF_INET;
    // dist_addr.sin_port = htons(5605);
    // inet_pton(AF_INET, ip, &dist_addr.sin_addr.s_addr);
    // char msg[1500] = "subscribe";
    // int ret = sendto(sockfd2, msg, strlen(msg)+1, 0, (struct sockaddr*)&dist_addr, sizeof(dist_addr));
    // FST_INFO("ret=%d,subscribe[%s:%u]", ret, ip, 5605);
    struct timeval time_1, time_2, time_3, time_4, time_5;


    // 设置客户端要绑定的地址
    struct sockaddr_in serv_addr;
    memset(&serv_addr, 0, sizeof(serv_addr));
    serv_addr.sin_family = AF_INET;
    serv_addr.sin_port = htons(5605);  // 绑定到端口12345
    serv_addr.sin_addr.s_addr = INADDR_ANY;  // 任何可用的接口

    // 绑定客户端到指定端口
    if (bind(sockfd2, (struct sockaddr *)&serv_addr, sizeof(serv_addr)) < 0) {
        std::cerr << "Failed to bind socket" << std::endl;
        close(sockfd2);
        return NULL;
    }
    FST_INFO("client bound [%s:%u]", "0.0.0.0", 5605);
    
    while (1)
    {
        int len = MAX_BUFFER_SIZE;
        uint8_t buffer[MAX_BUFFER_SIZE] = {0};
        struct sockaddr_in from_addr;
        socklen_t from_len = (socklen_t)sizeof(from_addr);
        uint8_t buf[1500] = {0};
        char ip[16] = "";
        gettimeofday(&time_1, NULL); 
        len = recvfrom(sockfd2, buffer, sizeof(buffer), 0, (struct sockaddr*)&from_addr, &from_len);
        pb_istream_t stream = {0};
        stream = pb_istream_from_buffer(buffer, len);
        MessageType_FeedbackJointState fbjs = MessageType_FeedbackJointState_init_zero;
        pb_decode(&stream, MessageType_FeedbackJointState_fields, &fbjs);
        gettimeofday(&time_2, NULL);
        #if DEBUG_SUBSCRIBE
        if(getTime(time_1, time_2)> 0.010){
            FST_INFO("------------ time=%f, pos=%.6lf %.6lf %.6lf %.6lf %.6lf %.6lf", getTime(time_1, time_2),fbjs.position_list.data[0], fbjs.position_list.data[1], fbjs.position_list.data[2], fbjs.position_list.data[3], fbjs.position_list.data[4], fbjs.position_list.data[5]);
        }
        FST_INFO("time=%f, pos: %.6lf %.6lf %.6lf %.6lf %.6lf %.6lf", getTime(time_1, time_2),fbjs.position_list.data[0], fbjs.position_list.data[1], fbjs.position_list.data[2], fbjs.position_list.data[3], fbjs.position_list.data[4], fbjs.position_list.data[5]);
        #endif
    }
    return NULL;
}

static void* recv_send_socket(void *arg)
{
    struct timeval time_1, time_2, time_3, time_4, time_5;
    gettimeofday(&time_5, NULL); 
    Thr_Args *args = (Thr_Args*)arg;
    char *ip = args->ip;
    char *fname = args->fname;
    char *seq = args->seq;
    FST_INFO("上位机[%s:%s %s]", ip, TRAJ_SERVER_PORT, fname);
    // 创建udp套接字
    int sockfd = socket(AF_INET, SOCK_STREAM, 0);
    if(sockfd < 0)
    {
        perror("socket");
        exit(1);
    }
    // int sndbuf = 65536;
    // if (setsockopt(sockfd, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf)) < 0)
    // {
    //     FST_ERROR("【%s】socket set sock SO_SNDBUF addr error: errno=%s errstr=%s", __func__, errno, strerror(errno));
    // }

    // int nodelay = 1;
    // if (setsockopt(sockfd, IPPROTO_TCP, TCP_NODELAY, (const char*)&nodelay, sizeof(nodelay)) < 0) {
    //     perror("Error setting TCP_NODELAY");
    // }



    struct sockaddr_in dist_addr;
    dist_addr.sin_family = AF_INET;
    dist_addr.sin_port = htons(atoi(TRAJ_SERVER_PORT));
    inet_pton(AF_INET, ip, &dist_addr.sin_addr.s_addr);
    int ret = connect(sockfd, (struct sockaddr *)&dist_addr, sizeof(dist_addr));
    if(ret == -1)
    {
        FST_ERROR("socket connect error: errno=%d errstr=%s", errno, strerror(errno));
        exit(1);
    }
    fstream file(fname, ios::in);
    string line, word;
    if(!file.is_open()) return NULL;

    vector<MessageType_TrajectoryPoint> trajectory_point_vec;
    getline(file, line);
    printf("【1】: %s\n", line.c_str());
    getline(file, line);
    printf("【2】: %s\n", line.c_str());

    while(getline(file, line))
    {
        // printf("【%d】: %s\n", i++, line.c_str());
        MessageType_TrajectoryPoint message;
        message.position_list.data_count = 6;
        message.velocity_list.data_count = 6;
        message.acceleration_list.data_count = 6;
        message.effort_list.data_count = 6;
        message.signal_list.data_count = 1;
        sscanf(line.c_str(), "%lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %d %d",
            &message.position_list.data[0],
            &message.position_list.data[1],
            &message.position_list.data[2],
            &message.position_list.data[3],
            &message.position_list.data[4],
            &message.position_list.data[5],
            &message.velocity_list.data[0],
            &message.velocity_list.data[1],
            &message.velocity_list.data[2],
            &message.velocity_list.data[3],
            &message.velocity_list.data[4],
            &message.velocity_list.data[5],
            &message.acceleration_list.data[0],
            &message.acceleration_list.data[1],
            &message.acceleration_list.data[2],
            &message.acceleration_list.data[3],
            &message.acceleration_list.data[4],
            &message.acceleration_list.data[5],
            &message.effort_list.data[0],
            &message.effort_list.data[1],
            &message.effort_list.data[2],
            &message.effort_list.data[3],
            &message.effort_list.data[4],
            &message.effort_list.data[5],
            &message.signal_list.data[0].port,
            &message.signal_list.data[0].value
        );
        trajectory_point_vec.emplace_back(message);
    }

    auto trajectory_point_len = trajectory_point_vec.size();
    // 设置UDP接收超时时间
    uint32_t index = 0;
    bool exit_flag = false;
    #if DEBUG_SEND_TRAJECTORY_SEG
    FST_INFO("encode,sendto,recvfrom_ack,recvfrom_fbjs");
    #endif
    while (1)
    {
        if(exit_flag) break;
        gettimeofday(&time_1, NULL); 
        // if (getTime(time_5, time_1) > 0.02) FST_INFO("time5 - time1 = %f", getTime(time_5, time_1));
        int len = MAX_BUFFER_SIZE;
        uint8_t buffer[MAX_BUFFER_SIZE] = {0};
    
        MessageType_TrajectorySegment trajectory_seg = MessageType_TrajectorySegment_init_zero;
        trajectory_seg.seq = index / MAX_SEND_NUM;
        trajectory_seg.total_points = MAX_SEND_NUM;
        trajectory_seg.point_list.data_count = trajectory_seg.total_points;
        trajectory_seg.last_fragment = 0;
        size_t length = index+MAX_SEND_NUM;
        if(length >= trajectory_point_len) {
            length = trajectory_point_len;
            trajectory_seg.total_points = trajectory_point_len-index;
            trajectory_seg.point_list.data_count = trajectory_seg.total_points;
            trajectory_seg.last_fragment = 1;
        }
        // FST_INFO("index: %d, length: %d, seg: %d, total-point: %d", index, length, trajectory_seg.seq, trajectory_seg.total_points);
        for (size_t j = index; j < length; j++)
        {
            MessageType_TrajectoryPoint &point = trajectory_point_vec[j];
            trajectory_seg.point_list.data[j-index] = point;
        }
        index = length;
        // if (length == trajectory_point_len)
        // {
        //     index = 0;
        // }
        if (trajectory_seg.total_points == 0) break;
        memset(buffer, 0, MAX_BUFFER_SIZE);
        
        pb_ostream_t stream2 = pb_ostream_from_buffer(buffer+4, sizeof(buffer)-4);
        if (!pb_encode(&stream2, MessageType_TrajectorySegment_fields, &trajectory_seg))
        {
            fprintf(stderr, "Encoding failed: %s\n", "trajectoryPoint");
        }
        int pkg_len = stream2.bytes_written;
        int bigLen = htonl(pkg_len);
        memcpy(buffer, &bigLen, 4);
        if ((int)trajectory_seg.seq == atoi(seq))
        {
            pkg_len = -1;
            bigLen = htonl(pkg_len);
            memcpy(buffer, &bigLen, 4);
        }

        // 重传报文数据
        do
        {
            gettimeofday(&time_2, NULL); 
            len = send(sockfd, buffer, stream2.bytes_written + 4, 0);
            gettimeofday(&time_3, NULL);
            if(len>0){
                // FST_INFO("send success: ======== seq: %u, total_points: %d =========, len: %d", trajectory_seg.seq, trajectory_seg.total_points, len);
            }
            gettimeofday(&time_4, NULL); 
            if (trajectory_seg.last_fragment == 1) break;
            len = recv(sockfd, buffer, sizeof(buffer), 0);
            if (len > 0 && strncmp("ACK", (char*)buffer, 3)==0 && (uint32_t)atol((char*)buffer+3) == trajectory_seg.seq) {
                gettimeofday(&time_5, NULL); 
                // FST_INFO("ACK %d", trajectory_seg.seq);
                if(pkg_len == -1) exit_flag = true;
                break;
            }
            else if(len == 0)
            {
                FST_INFO("【%s】server disconnect ...\n", __func__);
                close(sockfd);
                sockfd = -1;
                exit_flag = true;
                break;
            }
            else if(len < 0)
            {
                FST_ERROR("recv len = %d, resend, seq: %u", len, trajectory_seg.seq);
            }
        } while (0);

        // if (getTime(time_1, time_2) > 0.02) FST_INFO("time1 - time2 = %f", getTime(time_1, time_2));
        // if (getTime(time_2, time_3) > 0.02) FST_INFO("time2 - time3 = %f", getTime(time_2, time_3));
        // if (getTime(time_3, time_4) > 0.02) FST_INFO("time3 - time4 = %f", getTime(time_3, time_4));
        // if (getTime(time_4, time_5) > 0.02) FST_INFO("time4 - time5 = %f", getTime(time_4, time_5));
        #if DEBUG_SEND_TRAJECTORY_SEG
        FST_INFO("send: time=%f,%f,%f,%f,seq=%u, total_points=%d, len=%d, pos=(%f,%f,%f,%f,%f,%f)", getTime(time_1, time_2), getTime(time_2, time_3), getTime(time_3, time_4), getTime(time_4, time_5),trajectory_seg.seq, trajectory_seg.total_points, len, trajectory_seg.point_list.data[0].position_list.data[0], trajectory_seg.point_list.data[0].position_list.data[1], trajectory_seg.point_list.data[0].position_list.data[2], trajectory_seg.point_list.data[0].position_list.data[3], trajectory_seg.point_list.data[0].position_list.data[4], trajectory_seg.point_list.data[0].position_list.data[5]);
        #endif
    }


    FST_INFO("<--- total_point num: %u", trajectory_point_len);
    return NULL;
}


int main(int argc, char* argv[])
{
    if(argc < 3) {
        printf("Usage: %s <ip> <filename> stop\n", argv[0]);
        exit(0);
    }
    Thr_Args args;
    strcpy(args.ip, argv[1]);
    strcpy(args.fname, argv[2]);
    if(!argv[3]) strcpy(args.seq, "-1");
    else strcpy(args.seq, argv[3]);
    log_ptr_ = new fst_log::Logger();
    FST_LOG_INIT("SDK simulator");
    FST_LOG_SET_DEBUG_MODE(false);
    FST_LOG_SET_LEVEL(fst_log::MSG_LEVEL_DEBUG);
    fst_base::ThreadHelp thread_help;
    fst_base::ThreadHelp thread_help2;
    thread_help2.run(recv_send_socket2, (void*)&args, 80);
    usleep(1000000);
    thread_help.run(recv_send_socket, (void*)&args, 70);
    thread_help2.join();
    thread_help.join();
    return 0;
}
