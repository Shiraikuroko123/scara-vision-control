/**
 * @file communicator.h
 * @brief Socket通信模块
 * @details 封装Windows Socket通信，实现与主机的数据读写
 */

#ifndef COMMUNICATOR_H
#define COMMUNICATOR_H

#include <QObject>

#include <WinSock2.h>
#include <map>
#include <unordered_set>

#include "public_macro.h"

/** @brief Socket数据类型（16位，与R寄存器对应） */
#define SOCKET_DATA_TYPE UINT16

/** @brief 最大寄存器数量 */
#define MAX_REG_CUM 1024
class Communicator : public QObject
{
    Q_OBJECT

public:
    //--------------------------------------------------------------------------
    // 枚举类型定义
    //--------------------------------------------------------------------------

    /**
     * @brief 通信寄存器键值枚举
     * @details 定义所有通信寄存器的索引
     */
    enum commmu_key
    {
        /// 主机 -> QT（位置数据读取）
        X_L = 0,                ///< X坐标低16位 R(5510)
        X_H,                    ///< X坐标高16位 R(5511)
        Y_L,                    ///< Y坐标低16位 R(5512)
        Y_H,                    ///< Y坐标高16位 R(5513)
        Z_L,                    ///< Z坐标低16位 R(5514)
        Z_H,                    ///< Z坐标高16位 R(5515)
        R_L,                    ///< R坐标低16位 R(5516)
        R_H,                    ///< R坐标高16位 R(5517)

        // QT -> 主机（关节数据发送）
        Send_J1_L,              ///< J1角度低16位 R(5600)
        Send_J1_H,              ///< J1角度高16位 R(5601)
        Send_J2_L,              ///< J2角度低16位 R(5602)
        Send_J2_H,              ///< J2角度高16位 R(5603)
        Send_J3_L,              ///< J3高度低16位 R(5604)
        Send_J3_H,              ///< J3高度高16位 R(5605)
        Send_J4_L,              ///< J4角度低16位 R(5606)
        Send_J4_H,              ///< J4角度高16位 R(5607)

        /// 控制寄存器
        Send_Num,               ///< 发送计数/确认标志 R(1332)
        Start_Command,          ///< 启动命令 R(3002)：0-停止，1-启动
        Work_Mode,              ///< 工作模式 R(3003)：0-取料，1-跟随

        /// 预判数据
        Predicted_Angle_L,      ///< 预判角度低16位 R(1486)
        Predicted_Angle_H,      ///< 预判角度高16位 R(1487)
        Predicted_altitude_L,   ///< 预判高度低16位 R(1488)
        Predicted_altitude_H,   ///< 预判高度高16位 R(1489)

        /// 世界坐标
        WorldPos_XL,            ///< 世界X坐标低16位 R(1492)
        WorldPos_XH,            ///< 世界X坐标高16位 R(1493)
        WorldPos_YL,            ///< 世界Y坐标低16位 R(1494)
        WorldPos_YH,            ///< 世界Y坐标高16位 R(1495)

        /// --- Json 自学习命令大全 -------
        Sql_Command,            ///< Sql相关查询指令 R(1514)
        Sql_Number,             ///< sql相关命令总数 R(1515)

        /// --- Json 自学习统计表 --- 进行通信时候进行组发
        Angle_L,                ///< 角度低16位  R(1516)
        Angle_H,                ///< 角度高16位  R(1517)
        Start_XL,               ///< 起始X坐标低16位 R(1518)
        Start_XH,               ///< 起始X坐标高16位 R(1519)
        Start_YL,               ///< 起始Y坐标低16位 R(1520)
        Start_YH,               ///< 起始Y坐标高16位 R(1521)
        Goal_XL,                ///< 目标X坐标低16位 R(1522)
        Goal_XH,                ///< 目标X坐标高16位 R(1523)
        Goal_YL,                ///< 目标Y坐标低16位 R(1524)
        Goal_YH,                ///< 目标Y坐标高16位 R(1525)
        StartPoint_AERL,        ///< 起始点允许误差半径低16位 R(1526)
        StartPoint_AERH,        ///< 起始点允许误差半径高16位 R(1527)
        SpeedPenint_L,          ///< 速度惩罚力度低16位 R(1528)
        SpeedPenint_H,          ///< 速度惩罚力度高16位 R(1529)
        AccPenint_L,            ///< 加速度惩罚力度低16位 R(1530)
        AccPenint_H,            ///< 加速度惩罚力度高16位 R(1531)
        DecPenint_L,            ///< 减速度惩罚力度低16位 R(1532)
        DecPenint_H,            ///< 减速度惩罚力度高16位 R(1533)


        reg_num                 ///< 寄存器总数
    };

    /**
     * @brief Socket读写类型枚举
     */
    enum socket_gr_type
    {
        read_reg = 1,           ///< 读取寄存器
        write_reg = 2           ///< 写入寄存器
    };

    //--------------------------------------------------------------------------
    // 数据结构定义
    //--------------------------------------------------------------------------

    /**
     * @brief Socket通信头结构体
     */
    typedef struct SOCKET_GLOBAL_REGISTER_HEAD_STRU
    {
        int crc;                ///< CRC校验（暂不支持，设为0）
        int headLen;            ///< 头部长度
        int type;               ///< 操作类型
        int msgLen;             ///< 消息长度
    } SOCKET_GLOBAL_REGISTER_HEAD_STRU;

    /**
     * @brief 寄存器数据结构体
     */
    typedef struct SOCKET_GLOBAL_REGISTER_REG_STRU
    {
        UINT16 idx;             ///< 寄存器索引
        UINT16 value;           ///< 寄存器值
    } SOCKET_GLOBAL_REGISTER_REG_STRU;

    /**
     * @brief Socket配置结构体
     */
    typedef struct SOCKET_CONFIG_STRU
    {
        int sockfd;             ///< Socket文件描述符
        struct sockaddr_in ser; ///< 服务器地址结构
    } SOCKET_CONFIG_STRU;

    //--------------------------------------------------------------------------
    // 构造函数与析构函数
    //--------------------------------------------------------------------------

    /**
     * @brief 构造函数
     * @param parent 父对象指针
     */
    explicit Communicator(QObject *parent = nullptr);

    //--------------------------------------------------------------------------
    // 公共接口
    //--------------------------------------------------------------------------

    /**
     * @brief 读取寄存器数据
     * @return AC_OK成功，AC_ERR失败
     */
    int Read();

    /**
     * @brief 批量写入寄存器
     * @param data 寄存器数据列表
     * @return AC_OK成功，AC_ERR失败
     */
    int WriteCom(QList<SOCKET_GLOBAL_REGISTER_REG_STRU>& data);

    /**
     * @brief 单个写入寄存器
     * @param key 寄存器键
     * @param value 寄存器值
     * @return AC_OK成功，AC_ERR失败
     */
    int WriteCom(commmu_key key, UINT16 value);

    /**
     * @brief 写入32位数据（分两个寄存器）
     * @param key1 低16位寄存器键
     * @param value1 低16位值
     * @param key2 高16位寄存器键
     * @param value2 高16位值
     * @return AC_OK成功，AC_ERR失败
     */
    int WriteCom32(commmu_key key1, UINT16 value1,
                   commmu_key key2, UINT16 value2);

    /**
     * @brief 获取寄存器数据
     * @param key 寄存器键
     * @return 寄存器值
     */
    UINT16 GetData(commmu_key key);

signals:
    /**
     * @brief 日志输出信号
     * @param msg 日志消息
     * @param color 日志颜色
     */
    void ShowLog(QString msg, Log_color color = log_color_black);

private:
    //--------------------------------------------------------------------------
    // 私有成员函数
    //--------------------------------------------------------------------------

    /**
     * @brief 初始化通信
     * @return AC_OK成功，AC_ERR失败
     */
    int InitCom();

    //--------------------------------------------------------------------------
    // 私有成员变量
    //--------------------------------------------------------------------------

    SOCKET_CONFIG_STRU m_socketConfigR;     ///< 读取Socket配置
    SOCKET_CONFIG_STRU m_socketConfigW;     ///< 写入Socket配置
    int mRecvLen = 0;                       ///< 接收数据长度
    std::map<int, UINT16> m_Map;            ///< 寄存器数据映射表
    bool m_isReadFail = false;              ///< 读取失败标志
    std::unordered_set<commmu_key> m_LoggedKeys;  ///< 已记录错误的键集合
};

#endif // COMMUNICATOR_H
