/**
 * @file communication_thread.h
 * @brief 通信线程模块
 * @details 独立后台线程处理与主机的数据通信，实现数据读取和轨迹发送
 */

#ifndef COMMUNICATION_THREAD_H
#define COMMUNICATION_THREAD_H

//==============================================================================
// Qt头文件
//==============================================================================

#include <QAtomicInt>
#include <QMutex>
#include <QPointF>
#include <QString>
#include <QThread>
#include <QWaitCondition>

//==============================================================================
// 项目头文件
//==============================================================================

#include "communicator.h"
#include "public_macro.h"
#include "scara_robot_enhanced.h"
#include "communicationjson.h"

// 前向声明
class TrajectorySender;

//==============================================================================
// 前向声明
//==============================================================================

class MainWindow;

//==============================================================================
// 通信线程常量
//==============================================================================

namespace CommunicationThreadConstants
{
    /** @brief 发送数据后延时（毫秒） */
    constexpr int kSendDelayMs = 15;
}

//==============================================================================
// CommunicationThread类定义
//==============================================================================

/**
 * @brief 通信线程类
 * @details 负责与主机的异步数据通信，包括：
 *          - 实时读取主机位置数据
 *          - 处理轨迹数据发送
 *          - 处理重传请求（666命令）
 *          - 处理正常发送请求（999命令）
 */
class CommunicationThread : public QThread
{
    Q_OBJECT

public:
    //--------------------------------------------------------------------------
    // 构造函数与析构函数
    //--------------------------------------------------------------------------

    /**
     * @brief 构造函数
     * @param parent 父对象（MainWindow）
     */
    explicit CommunicationThread(MainWindow *parent = nullptr);

    /**
     * @brief 析构函数
     */
    ~CommunicationThread();

    //--------------------------------------------------------------------------
    // 通信器管理
    //--------------------------------------------------------------------------

    /**
     * @brief 设置通信器
     * @param communicator 通信器指针
     */
    void setCommunicator(Communicator *communicator);

    /**
     * @brief 设置轨迹发送器
     * @param sender 轨迹发送器指针
     */
    void setTrajectorySender(TrajectorySender *sender);
    void processControlCommands();

    //--------------------------------------------------------------------------
    // 线程控制
    //--------------------------------------------------------------------------
    void clearTrajectoryState();
    /**
     * @brief 停止线程
     */
    void stopThread();

    //--------------------------------------------------------------------------
    // 发送控制
    //--------------------------------------------------------------------------

    /**
     * @brief 设置发送标志
     * @param flag 是否允许发送
     */
    void setSendFlag(bool flag);

    /**
     * @brief 设置重发标志
     * @param flag 是否允许重发
     */
    void setSendFlagAgain(bool flag);

    //--------------------------------------------------------------------------
    // 轨迹数据管理
    //--------------------------------------------------------------------------

    /**
     * @brief 设置待发送轨迹
     * @param trajectory 轨迹点序列
     * @param totalPoints 总点数
     * @param worldPoints 世界坐标点序列（可选，用于兼容性）
     * @param j4Angles 关节4角度数组（可选，用于兼容性）
     */
    void setPendingTrajectory(const std::vector<JointState>& trajectory,
                              size_t totalPoints,
                              const std::vector<QPointF>& worldPoints = std::vector<QPointF>(),
                              const std::vector<float>& j4Angles = std::vector<float>());

    /**
     * @brief 设置当前发送包序号
     * @param packNum 包序号
     */
    void setPackNum(int packNum);

    /**
     * @brief 获取当前发送包序号
     * @return 当前包序号
     */
    int getPackNum() const;

    /**
     * @brief 递增发送包序号
     */
    void incrementPackNum();

    //--------------------------------------------------------------------------
    // UI数据接口
    //--------------------------------------------------------------------------

    /**
     * @brief 获取UI参数值
     * @param[out] L1 第一连杆长度
     * @param[out] L2 第二连杆长度
     * @param[out] J1Limit J1限位角度
     * @param[out] J2Limit J2限位角度
     */
    void getUIValues(double &L1, double &L2, double &J1Limit, double &J2Limit);

    //--------------------------------------------------------------------------
    // 状态查询
    //--------------------------------------------------------------------------

    /**
     * @brief 查询是否正在重传
     * @return true表示正在重传
     */
    bool isResending() const;

    /**
     * @brief 设置JSON文件路径
     * @param filePath JSON文件路径
     */
    void setJsonFilePath(const QString& filePath);

    /**
     * @brief 发送SQL信息
     * @param status 状态：2-发送更新数据，3-不更新
     */
    void SendSqlINFO(int status);

    /**
     * @brief 接收SQL信息
     * @param status 状态：2-读取并保存，3-仅打印完成消息
     * @param filePath JSON文件路径
     */
    void RecvSqlINFO(int status, const QString& filePath);

signals:
    //--------------------------------------------------------------------------
    // UI更新信号
    //--------------------------------------------------------------------------

    /**
     * @brief 更新关节角度显示
     * @param deg1 J1角度（度）
     * @param deg2 J2角度（度）
     * @param height J3高度（mm）
     * @param deg4 J4角度（度）
     */
    void updateJointAngles(double deg1, double deg2, double height, double deg4);

    /**
     * @brief 更新世界坐标显示
     * @param worldX X坐标（mm）
     * @param worldY Y坐标（mm）
     */
    void updateWorldCoords(double worldX, double worldY);

    /**
     * @brief 更新实时轨迹点
     * @param x X坐标（mm）
     * @param y Y坐标（mm）
     */
    void updateRealtimeTrajectory(double x, double y);

    /**
     * @brief 同时更新关节角度和世界坐标，用于关节动画
     * @param deg1 J1角度（度）
     * @param deg2 J2角度（度）
     * @param worldX 世界坐标X（mm）
     * @param worldY 世界坐标Y（mm）
     */
    void updateJointAndWorld(double deg1, double deg2, double worldX, double worldY);

    /**
     * @brief 更新预判数据
     * @param angleDeg 预判角度（度）
     * @param altitude 预判高度（mm）
     */
    void updatePredictedData(double angleDeg, double altitude);

    //--------------------------------------------------------------------------
    // 状态信号
    //--------------------------------------------------------------------------

    /**
     * @brief 日志消息信号
     * @param msg 消息内容
     * @param color 消息颜色
     */
    void logMessage(QString msg, Log_color color);

    /**
     * @brief 重传状态变化信号
     * @param isResending 是否正在重传
     */
    void resendingStateChanged(bool isResending);

protected:
    //--------------------------------------------------------------------------
    // 线程执行
    //--------------------------------------------------------------------------

    /**
     * @brief 线程主循环
     */
    void run() override;

private:
    //--------------------------------------------------------------------------
    // 私有成员函数
    //--------------------------------------------------------------------------

    /**
     * @brief 处理666重传命令
     * @details 立即停止999发送，开始重传上一个点
     */
    void handle666Resend();

    /**
     * @brief 处理999发送命令
     * @details 发送下一个轨迹点
     */
    void handle999Send();

    /**
     * @brief 读取并处理数据
     * @details 读取主机数据，计算正运动学，发送UI更新信号
     */
    void readAndProcessData();

    /**
     * @brief 处理SQL命令
     * @details 处理主机查询和写入命令
     */
    void processSqlCommands();

    //--------------------------------------------------------------------------
    // 私有成员变量
    //--------------------------------------------------------------------------

    // 关联对象
    MainWindow *m_mainWindow;           ///< 主窗口指针
    Communicator *m_communicator;       ///< 通信器指针
    TrajectorySender *m_trajectorySender; ///< 轨迹发送器指针

    // 线程控制
    QAtomicInt m_stopFlag;              ///< 停止标志
    QMutex m_mutex;                     ///< 通用互斥锁
    QWaitCondition m_condition;         ///< 条件变量

    // 发送控制（mutable允许在const函数中使用锁）
    mutable QMutex m_sendMutex;         ///< 发送相关数据保护锁
    bool m_sendFlag;                    ///< 发送标志
    bool m_sendFlagAgain;               ///< 重发标志
    bool m_isResending;                 ///< 重传状态标志

    // 轨迹数据
    std::vector<JointState> m_pendingTrajectory;  ///< 待发送轨迹
    std::vector<QPointF> m_pendingWorldPoints;     ///< 待发送世界坐标（可选，用于兼容性）
    std::vector<float> m_pendingJ4Angles;          ///< 待发送关节4角度数组（可选，用于兼容性）
    size_t m_totalTrajectoryPoints;               ///< 总轨迹点数
    int m_packNum;                                ///< 当前包序号

    // 通信数据缓存
    quint16 m_XL, m_XH;                 ///< X坐标高低位
    quint16 m_YL, m_YH;                 ///< Y坐标高低位
    quint16 m_ZL, m_ZH;                 ///< Z坐标高低位
    quint16 m_RL, m_RH;                 ///< R坐标高低位
    quint16 m_J1L;                      ///< Send_Num寄存器值

    // SQL相关数据
    QString m_jsonFilePath;            ///< JSON文件路径
    QList<CommunicationJson::Record> m_sqlRecordList;  ///< 待发送的记录列表
    int m_sqlCurrentIndex;              ///< 当前发送的记录索引
    bool m_sqlSending;                  ///< 是否正在发送SQL数据
    bool m_sqlWaitingForAck;            ///< 是否等待主机确认（Sql_Command == 4）
    int m_sqlStatus;                    ///< SQL状态（2或3）
    quint16 m_lastSqlCommand;        ///< 上次处理的Sql_Command值，用于防止重复处理
};
#endif // COMMUNICATION_THREAD_H

