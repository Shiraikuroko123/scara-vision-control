/**
 * @file communicator.cpp
 * @brief Socket通信模块实现
 */

#include "communicator.h"
#include "public_macro.h"
//==============================================================================
// 通信常量
//==============================================================================

namespace
{
    constexpr int kSocketPort = 13500;
    constexpr const char* kSocketAddress = "127.0.0.1";
    constexpr int kRecvBufferSize = 1024;
    constexpr int kSendBufferMaxSize = 16 + 4 + 4 * MAX_REG_CUM;
}

//==============================================================================
// 构造函数
//==============================================================================

Communicator::Communicator(QObject *parent)
    : QObject(parent)
{
    InitCom();
}

//==============================================================================
// 初始化
//==============================================================================

int Communicator::InitCom()
{
    // Windows下需要先注册Socket
    WORD wVersionRequested = MAKEWORD(1, 1);
    WSADATA wsaData;
    int err = WSAStartup(wVersionRequested, &wsaData);
    if (err != 0)
    {
        emit ShowLog(QString("WSAStartup error"), log_color_red);
        return AC_ERR;
    }

    // 创建读取Socket
    m_socketConfigR.sockfd = socket(AF_INET, SOCK_DGRAM, 0);
    if (m_socketConfigR.sockfd == -1)
    {
        emit ShowLog(QString("socketR error"), log_color_red);
        return AC_ERR;
    }

    m_socketConfigR.ser.sin_family = AF_INET;
    m_socketConfigR.ser.sin_port = htons(kSocketPort);
    m_socketConfigR.ser.sin_addr.s_addr = inet_addr(kSocketAddress);

    // 创建写入Socket
    m_socketConfigW.sockfd = socket(AF_INET, SOCK_DGRAM, 0);
    if (m_socketConfigW.sockfd == -1)
    {
        emit ShowLog(QString("socketW error"), log_color_red);
        return AC_ERR;
    }

    m_socketConfigW.ser.sin_family = AF_INET;
    m_socketConfigW.ser.sin_port = htons(kSocketPort);
    m_socketConfigW.ser.sin_addr.s_addr = inet_addr(kSocketAddress);

    return AC_OK;
}

//==============================================================================
// 读取操作
//==============================================================================

int Communicator::Read()
{
    if (m_socketConfigR.sockfd == -1)
    {
        if (!m_isReadFail)
        {
            emit ShowLog(tr("通信读取时注册ID为-1"), log_color_red);
        }
        m_isReadFail = true;
        return AC_ERR;
    }

    m_isReadFail = false;

    // 构造读取请求头
    SOCKET_GLOBAL_REGISTER_HEAD_STRU readDataFlag;
    readDataFlag.crc = 0;
    readDataFlag.headLen = sizeof(SOCKET_GLOBAL_REGISTER_HEAD_STRU);
    readDataFlag.type = read_reg;
    readDataFlag.msgLen = 0;

    char sendData[50];
    memcpy(sendData, &readDataFlag, sizeof(SOCKET_GLOBAL_REGISTER_HEAD_STRU));

    // 发送读取请求
    if (sendto(m_socketConfigR.sockfd, sendData,
               sizeof(SOCKET_GLOBAL_REGISTER_HEAD_STRU), 0,
               reinterpret_cast<struct sockaddr*>(&m_socketConfigR.ser),
               sizeof(m_socketConfigR.ser)) == -1)
    {
        emit ShowLog(tr("通信读取发送请求失败"), log_color_red);
        return AC_ERR;
    }

    // 接收响应数据
    char buf[kRecvBufferSize];
    int len = 300;
    int sendRet = recvfrom(m_socketConfigR.sockfd, buf, sizeof(buf), 0,
                           reinterpret_cast<struct sockaddr*>(&m_socketConfigR.ser),
                           &len);

    int recvSize = (reg_num * 2) + sizeof(SOCKET_GLOBAL_REGISTER_HEAD_STRU);

    // 检查接收结果
    if (mRecvLen != sendRet)
    {
        if (sendRet < recvSize)
        {
            emit ShowLog(QString("socket recv error recvsize: %1").arg(sendRet),
                         log_color_red);
        }
        else if (sendRet == recvSize)
        {
            emit ShowLog(QString("socket recv ok recvsize: %1").arg(sendRet));
        }
    }

    mRecvLen = sendRet;
    if (sendRet == -1 || sendRet < recvSize)
    {
        return AC_ERR;
    }

    // 解析寄存器数据
    char* startAdr = &buf[readDataFlag.headLen];
    for (int i = 0; i < reg_num; ++i)
    {
        UINT16 data = 0;
        memcpy(&data, startAdr + (i * 2), 2);
        m_Map[i] = data;
    }

    return AC_OK;
}

//==============================================================================
// 写入操作
//==============================================================================

int Communicator::WriteCom(QList<SOCKET_GLOBAL_REGISTER_REG_STRU>& data)
{
    UINT32 regNum = data.count();

    // 参数校验
    if (regNum > reg_num || regNum == 0)
    {
        emit ShowLog(tr("写寄存器数量错误:") + QString::number(regNum), log_color_red);
        return AC_ERR;
    }

    if (regNum > MAX_REG_CUM)
    {
        emit ShowLog(tr("写寄存器数量过大:") +
                     QString("%1 in %2").arg(regNum).arg(MAX_REG_CUM),
                     log_color_red);
        return AC_ERR;
    }

    if (m_socketConfigW.sockfd == -1)
    {
        emit ShowLog(tr("通信写时注册ID为-1"), log_color_red);
        return AC_ERR;
    }

    // 构造写入请求头
    SOCKET_GLOBAL_REGISTER_HEAD_STRU writeDataFlag;
    writeDataFlag.crc = 0;
    writeDataFlag.headLen = sizeof(SOCKET_GLOBAL_REGISTER_HEAD_STRU);
    writeDataFlag.type = write_reg;
    writeDataFlag.msgLen = sizeof(UINT32) + sizeof(SOCKET_GLOBAL_REGISTER_REG_STRU) * regNum;

    // 构造发送数据包
    char sendData[kSendBufferMaxSize] = {0};
    char* p = sendData;

    memcpy(p, &writeDataFlag, sizeof(SOCKET_GLOBAL_REGISTER_HEAD_STRU));
    p += sizeof(SOCKET_GLOBAL_REGISTER_HEAD_STRU);

    memcpy(p, &regNum, sizeof(UINT32));
    p += sizeof(UINT32);

    for (SOCKET_GLOBAL_REGISTER_REG_STRU& it : data)
    {
        memcpy(p, &it, sizeof(SOCKET_GLOBAL_REGISTER_REG_STRU));
        p += sizeof(SOCKET_GLOBAL_REGISTER_REG_STRU);
    }

    int size = sizeof(SOCKET_GLOBAL_REGISTER_HEAD_STRU) +
               sizeof(UINT32) +
               sizeof(SOCKET_GLOBAL_REGISTER_REG_STRU) * regNum;

    // 发送数据
    if (sendto(m_socketConfigW.sockfd, sendData, size, 0,
               reinterpret_cast<struct sockaddr*>(&m_socketConfigW.ser),
               sizeof(m_socketConfigW.ser)) == -1)
    {
        emit ShowLog(tr("通信写发送失败"), log_color_red);
        return AC_ERR;
    }

    return AC_OK;
}

int Communicator::WriteCom(commmu_key key, UINT16 value)
{
    if (m_socketConfigW.sockfd == -1)
    {
        emit ShowLog(tr("通信写时注册ID为-1"), log_color_red);
        return AC_ERR;
    }

    UINT32 regNum = 1;

    // 构造写入请求头
    SOCKET_GLOBAL_REGISTER_HEAD_STRU writeDataFlag;
    writeDataFlag.crc = 0;
    writeDataFlag.headLen = sizeof(SOCKET_GLOBAL_REGISTER_HEAD_STRU);
    writeDataFlag.type = write_reg;
    writeDataFlag.msgLen = sizeof(UINT32) + sizeof(SOCKET_GLOBAL_REGISTER_REG_STRU);

    // 构造发送数据包（头16 + 数量4 + 数据4）
    char sendData[24] = {0};
    char* p = sendData;

    memcpy(p, &writeDataFlag, sizeof(SOCKET_GLOBAL_REGISTER_HEAD_STRU));
    p += sizeof(SOCKET_GLOBAL_REGISTER_HEAD_STRU);

    memcpy(p, &regNum, sizeof(UINT32));
    p += sizeof(UINT32);

    SOCKET_GLOBAL_REGISTER_REG_STRU data;
    data.idx = key;
    data.value = value;
    memcpy(p, &data, sizeof(SOCKET_GLOBAL_REGISTER_REG_STRU));

    int size = sizeof(SOCKET_GLOBAL_REGISTER_HEAD_STRU) +
               sizeof(UINT32) +
               sizeof(SOCKET_GLOBAL_REGISTER_REG_STRU);

    // 发送数据
    if (sendto(m_socketConfigW.sockfd, sendData, size, 0,
               reinterpret_cast<struct sockaddr*>(&m_socketConfigW.ser),
               sizeof(m_socketConfigW.ser)) == -1)
    {
        emit ShowLog(tr("通信写发送失败"), log_color_red);
        return AC_ERR;
    }

    return AC_OK;
}

int Communicator::WriteCom32(commmu_key key1, UINT16 value1,
                             commmu_key key2, UINT16 value2)
{
    if (m_socketConfigW.sockfd == -1)
    {
        emit ShowLog(tr("通信写时注册ID为-1"), log_color_red);
        return AC_ERR;
    }

    UINT32 regNum = 2;

    // 构造写入请求头
    SOCKET_GLOBAL_REGISTER_HEAD_STRU writeDataFlag;
    writeDataFlag.crc = 0;
    writeDataFlag.headLen = sizeof(SOCKET_GLOBAL_REGISTER_HEAD_STRU);
    writeDataFlag.type = write_reg;
    writeDataFlag.msgLen = sizeof(UINT32) + sizeof(SOCKET_GLOBAL_REGISTER_REG_STRU) * regNum;

    // 构造发送数据包（头16 + 数量4 + 数据4*2）
    char sendData[28] = {0};
    char* p = sendData;

    memcpy(p, &writeDataFlag, sizeof(SOCKET_GLOBAL_REGISTER_HEAD_STRU));
    p += sizeof(SOCKET_GLOBAL_REGISTER_HEAD_STRU);

    memcpy(p, &regNum, sizeof(UINT32));
    p += sizeof(UINT32);

    // 第一个寄存器
    SOCKET_GLOBAL_REGISTER_REG_STRU data1;
    data1.idx = key1;
    data1.value = value1;
    memcpy(p, &data1, sizeof(SOCKET_GLOBAL_REGISTER_REG_STRU));
    p += sizeof(SOCKET_GLOBAL_REGISTER_REG_STRU);

    // 第二个寄存器
    SOCKET_GLOBAL_REGISTER_REG_STRU data2;
    data2.idx = key2;
    data2.value = value2;
    memcpy(p, &data2, sizeof(SOCKET_GLOBAL_REGISTER_REG_STRU));

    int size = sizeof(SOCKET_GLOBAL_REGISTER_HEAD_STRU) +
               sizeof(UINT32) +
               sizeof(SOCKET_GLOBAL_REGISTER_REG_STRU) * regNum;

    // 发送数据
    if (sendto(m_socketConfigW.sockfd, sendData, size, 0,
               reinterpret_cast<struct sockaddr*>(&m_socketConfigW.ser),
               sizeof(m_socketConfigW.ser)) == -1)
    {
        emit ShowLog(tr("通信写发送失败"), log_color_red);
        return AC_ERR;
    }

    return AC_OK;
}

//==============================================================================
// 数据访问
//==============================================================================

UINT16 Communicator::GetData(commmu_key key)
{
    auto it = m_Map.find(key);

    if (it != m_Map.end())
    {
        return it->second;
    }

    // 仅首次记录错误日志，避免重复输出
    if (m_LoggedKeys.find(key) == m_LoggedKeys.end())
    {
        emit ShowLog(tr("找不到指定的键值: ") + QString("%1").arg(key), log_color_red);
        m_LoggedKeys.insert(key);
    }

    return 0;
}
