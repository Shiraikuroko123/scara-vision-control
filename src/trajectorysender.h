/**
 * @file trajectorysender.h
 * @brief 轨迹发送管理类
 * @details 负责管理轨迹数据的发送和重传逻辑
 */

#ifndef TRAJECTORYSENDER_H
#define TRAJECTORYSENDER_H

#include <QObject>
#include <QPointF>
#include <vector>
#include "communicator.h"
#include "communication_thread.h"
#include "scara_robot_enhanced.h"
#include "public_macro.h"
#include <QList>
#include <cmath>

/**
 * @brief 轨迹发送管理类
 * @details 负责处理轨迹数据的发送和重传，从MainWindow中分离出来
 */
class TrajectorySender : public QObject
{
    Q_OBJECT

public:
    /**
     * @brief 构造函数
     * @param parent 父对象
     */
    explicit TrajectorySender(QObject *parent = nullptr);

    /**
     * @brief 设置通信器
     * @param communicator 通信器指针
     */
    void setCommunicator(Communicator *communicator);

    /**
     * @brief 设置通信线程
     * @param commThread 通信线程指针
     */
    void setCommunicationThread(CommunicationThread *commThread);

    /**
     * @brief 设置待发送的轨迹数据
     * @param trajectory 关节状态轨迹
     * @param worldPoints 世界坐标轨迹
     * @param totalPoints 总点数
     */
    void setTrajectoryData(const std::vector<JointState>& trajectory,
                          const std::vector<QPointF>& worldPoints,
                          size_t totalPoints);

    /**
     * @brief 设置Z高度值
     * @param zHeight Z高度值
     */
    void setZHeight(int zHeight);

    /**
     * @brief 设置关节4角度数组
     * @param j4Angles 关节4角度数组（度），大小应与轨迹点数一致
     */
    void setJ4Angles(const std::vector<float>& j4Angles);

    /**
     * @brief 清除关节4角度数组，使用默认值0
     */
    void clearJ4Angles();

    /**
     * @brief 发送下一个轨迹点
     * @details 由CommunicationThread调用，替代原来的requestSendPack信号
     */
    void sendNextPack();

    /**
     * @brief 重发上一个轨迹点
     * @details 由CommunicationThread调用，替代原来的requestSendPackAgain信号
     */
    void resendPreviousPack();

    /**
     * @brief 构建关节和世界坐标数据包
     * @param jointState 关节状态
     * @param worldPoint 世界坐标点
     * @param defaultJ3 默认J3高度值
     * @param defaultJ4 默认J4角度值
     * @return 寄存器数据列表
     */
    static QList<Communicator::SOCKET_GLOBAL_REGISTER_REG_STRU> buildJointWorldPacket(
        const JointState& jointState,
        const QPointF& worldPoint,
        double defaultJ3,
        double defaultJ4);

signals:
    /**
     * @brief 日志消息信号
     * @param msg 消息内容
     * @param color 消息颜色
     */
    void logMessage(QString msg, Log_color color = log_color_black);

    /**
     * @brief 发送数据列表日志信号
     * @param data 寄存器数据列表
     */
    void logDataList(QList<Communicator::SOCKET_GLOBAL_REGISTER_REG_STRU> data);

    /**
     * @brief 关节数据日志信号
     * @param js 关节状态
     */
    void logJointData(const JointState& js);

private:
    Communicator *m_communicator;              ///< 通信器指针
    CommunicationThread *m_commThread;          ///< 通信线程指针

    std::vector<JointState> m_pendingTrajectory;    ///< 待发送的轨迹数据
    std::vector<QPointF> m_pendingWorldPoints;      ///< 世界坐标位置
    size_t m_totalTrajectoryPoints;                  ///< 总轨迹点数
    int m_zHeight;                                    ///< Z高度值
    std::vector<float> m_j4Angles;                    ///< 关节4角度数组（度），如果为空则使用默认值0
};

#endif // TRAJECTORYSENDER_H

