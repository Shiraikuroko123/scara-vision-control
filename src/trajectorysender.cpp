/**
 * @file trajectorysender.cpp
 * @brief 轨迹发送管理类实现
 */

#include "trajectorysender.h"
#include "communication_thread.h"
#include <QDebug>
#include <cmath>

TrajectorySender::TrajectorySender(QObject *parent)
    : QObject(parent)
    , m_communicator(nullptr)
    , m_commThread(nullptr)
    , m_totalTrajectoryPoints(0)
    , m_zHeight(0)
{
}

void TrajectorySender::setCommunicator(Communicator *communicator)
{
    m_communicator = communicator;
}

void TrajectorySender::setCommunicationThread(CommunicationThread *commThread)
{
    m_commThread = commThread;
}

void TrajectorySender::setTrajectoryData(const std::vector<JointState>& trajectory,
                                         const std::vector<QPointF>& worldPoints,
                                         size_t totalPoints)
{
    m_pendingTrajectory = trajectory;
    m_pendingWorldPoints = worldPoints;
    m_totalTrajectoryPoints = totalPoints;
}

void TrajectorySender::setZHeight(int zHeight)
{
    m_zHeight = zHeight;
}

void TrajectorySender::setJ4Angles(const std::vector<float>& j4Angles)
{
    m_j4Angles = j4Angles;
}

void TrajectorySender::clearJ4Angles()
{
    m_j4Angles.clear();
}

void TrajectorySender::sendNextPack()
{
    if (m_communicator == nullptr || m_commThread == nullptr)
    {
        return;
    }

    // 从线程获取当前状态
    int currentPackNum = m_commThread->getPackNum();

    // 检查是否还有待发送的数据（从线程获取）
    if (currentPackNum >= static_cast<int>(m_totalTrajectoryPoints) || m_pendingTrajectory.empty())
    {
        if (currentPackNum >= static_cast<int>(m_totalTrajectoryPoints))
        {
            emit logMessage(QString("所有%1 个轨迹点已发送完成").arg(m_totalTrajectoryPoints), log_color_green);
            m_pendingTrajectory.clear();
            m_pendingWorldPoints.clear();
            m_totalTrajectoryPoints = 0;
            m_commThread->setPackNum(0);
            m_commThread->setSendFlag(false);
            m_commThread->setSendFlagAgain(false);
        }
        return;
    }

    // 检查主机确认值
    quint16 sendNum = m_communicator->GetData(Communicator::Send_Num);
    if (sendNum != 999)
    {
        return;
    }

    // 发送下一个点的数据
    if (currentPackNum < static_cast<int>(m_pendingTrajectory.size()))
    {
        if (currentPackNum >= static_cast<int>(m_pendingWorldPoints.size()))
        {
            emit logMessage(QString("世界坐标数据不足，无法发送第 %1 个轨迹点").arg(currentPackNum + 1), log_color_red);
            return;
        }
        const QPointF &worldPoint = m_pendingWorldPoints[currentPackNum];
        const JointState &currentState = m_pendingTrajectory[currentPackNum];
        emit logJointData(currentState);
        emit logMessage(tr("worldX : %1 , WorldY : %2").arg(worldPoint.x()).arg(worldPoint.y()), log_color_red);
        // 获取关节4角度，如果数组有效且索引在范围内则使用，否则使用默认值0
        double j4Angle = 0.0;
        if (!m_j4Angles.empty() && currentPackNum < static_cast<int>(m_j4Angles.size()))
        {
            j4Angle = static_cast<double>(m_j4Angles[currentPackNum]);
        }
        emit logMessage(tr("J4 : %1").arg(j4Angle), log_color_green);
        
        QList<Communicator::SOCKET_GLOBAL_REGISTER_REG_STRU> pointData =
            TrajectorySender::buildJointWorldPacket(
                currentState,
                worldPoint,
                m_zHeight,
                j4Angle);
        if (m_communicator->WriteCom(pointData) != AC_OK)
        {
            emit logMessage(QString("发送第 %1 个轨迹点数据失败").arg(currentPackNum + 1), log_color_red);
            return;
        }

        quint16 flagValue = (currentPackNum == static_cast<int>(m_totalTrajectoryPoints) - 1) ? 222 : 111;
        if (m_communicator->WriteCom(Communicator::Send_Num, flagValue) != AC_OK)
        {
            emit logMessage("发送 Send_Num 标志位失败", log_color_red);
            return;
        }

        emit logDataList(pointData);
        emit logMessage(QString("成功发送第 %1/%2 个轨迹点").arg(currentPackNum + 1).arg(m_totalTrajectoryPoints), log_color_blue);

        // 发送完数据后延时
        QThread::msleep(CommunicationThreadConstants::kSendDelayMs);

        // 更新线程中的PackNum
        m_commThread->incrementPackNum();
        m_commThread->setSendFlagAgain(true);
    }
}

void TrajectorySender::resendPreviousPack()
{
    if (m_communicator == nullptr || m_commThread == nullptr)
    {
        return;
    }

    // 从线程获取当前状态
    int currentPackNum = m_commThread->getPackNum();

    // 检查是否还有待发送的数据
    if (currentPackNum > static_cast<int>(m_totalTrajectoryPoints) || m_pendingTrajectory.empty())
    {
        if (currentPackNum >= static_cast<int>(m_totalTrajectoryPoints))
        {
            emit logMessage(QString("所有 %1 个轨迹点已发送完成").arg(m_totalTrajectoryPoints), log_color_green);
            m_pendingTrajectory.clear();
            m_pendingWorldPoints.clear();
            m_totalTrajectoryPoints = 0;
            m_commThread->setPackNum(0);
            m_commThread->setSendFlag(false);
            m_commThread->setSendFlagAgain(false);
        }
        return;
    }

    // 检查主机确认值
    quint16 sendNum = m_communicator->GetData(Communicator::Send_Num);
    if (sendNum != 666)
    {
        // 主机状态已改变，通知线程重置重传标志
        if (m_commThread->isResending())
        {
            emit logMessage(tr("主机状态已改变，重置重传标志"), log_color_blue);
        }
        return;
    }

    // 确定需要重发的点索引
    int resendIndex = currentPackNum - 1;

    // 边界检查
    if (resendIndex < 0 || resendIndex >= static_cast<int>(m_pendingTrajectory.size()))
    {
        emit logMessage(QString("重发索引错误: %1，总点数: %2").arg(resendIndex).arg(m_totalTrajectoryPoints), log_color_red);
        return;
    }
    if (resendIndex >= static_cast<int>(m_pendingWorldPoints.size()))
    {
        emit logMessage(QString("世界坐标数据不足，无法重发第 %1 个轨迹点").arg(resendIndex + 1), log_color_red);
        return;
    }

    // 重发上一个点的数据
    const QPointF &worldPoint = m_pendingWorldPoints[resendIndex];
    const JointState &resendState = m_pendingTrajectory[resendIndex];
    emit logJointData(resendState);
    
    // 获取关节4角度，如果数组有效且索引在范围内则使用，否则使用默认值0
    double j4Angle = 0.0;
    if (!m_j4Angles.empty() && resendIndex < static_cast<int>(m_j4Angles.size()))
    {
        j4Angle = static_cast<double>(m_j4Angles[resendIndex]);
    }
    
    QList<Communicator::SOCKET_GLOBAL_REGISTER_REG_STRU> pointData =
        TrajectorySender::buildJointWorldPacket(
            resendState,
            worldPoint,
            m_zHeight,
            j4Angle);

    if (m_communicator->WriteCom(pointData) != AC_OK)
    {
        emit logMessage(QString("重发第 %1 个轨迹点数据失败").arg(resendIndex + 1), log_color_red);
        return;
    }

    quint16 flagValue = (resendIndex == static_cast<int>(m_totalTrajectoryPoints) - 1) ? 222 : 111;
    if (m_communicator->WriteCom(Communicator::Send_Num, flagValue) != AC_OK)
    {
        emit logMessage("发送 Send_Num 标志位失败", log_color_red);
        return;
    }

    emit logDataList(pointData);
    emit logMessage(QString("成功重发第 %1/%2 个轨迹点").arg(resendIndex + 1).arg(m_totalTrajectoryPoints), log_color_blue);

    // 发送完数据后延时
    QThread::msleep(CommunicationThreadConstants::kSendDelayMs);

    // 重传完成，通知线程恢复999触发
    if (m_commThread != nullptr && m_commThread->isResending())
    {
        // 通过设置标志通知线程重传完成（线程会在下次检查时重置）
        // 实际上，线程会在收到999时自动检查并重置
        emit logMessage(tr("重传完成，等待主机确认后恢复999"), log_color_green);
    }
    // PackNum保持不变，等待主机确认（999）后继续
}

QList<Communicator::SOCKET_GLOBAL_REGISTER_REG_STRU> TrajectorySender::buildJointWorldPacket(
    const JointState& jointState,
    const QPointF& worldPoint,
    double defaultJ3,
    double defaultJ4)
{
    QList<Communicator::SOCKET_GLOBAL_REGISTER_REG_STRU> pointData;
    const double radToDeg = 180.0 / M_PI;

    double deg1Scaled = (jointState.theta1 * radToDeg) * 1000.0;
    double deg2Scaled = (jointState.theta2 * radToDeg) * 1000.0;
    double deg3Scaled = defaultJ3 * 1000.0;
    double deg4Scaled = defaultJ4 * 1000.0;

    qint32 j1_raw = static_cast<qint32>(std::round(deg1Scaled));
    qint32 j2_raw = static_cast<qint32>(std::round(deg2Scaled));
    qint32 j3_raw = static_cast<qint32>(std::round(deg3Scaled));
    qint32 j4_raw = static_cast<qint32>(std::round(deg4Scaled));

    double worldXScaled = worldPoint.x() * 1000.0;
    double worldYScaled = worldPoint.y() * 1000.0;
    qint32 worldXRaw = static_cast<qint32>(std::round(worldXScaled));
    qint32 worldYRaw = static_cast<qint32>(std::round(worldYScaled));

    Communicator::SOCKET_GLOBAL_REGISTER_REG_STRU reg;

    // Joint 1
    reg.idx = Communicator::Send_J1_L;
    reg.value = static_cast<quint16>(j1_raw & 0xFFFF);
    pointData.append(reg);

    reg.idx = Communicator::Send_J1_H;
    reg.value = static_cast<quint16>((j1_raw >> 16) & 0xFFFF);
    pointData.append(reg);

    // Joint 2
    reg.idx = Communicator::Send_J2_L;
    reg.value = static_cast<quint16>(j2_raw & 0xFFFF);
    pointData.append(reg);

    reg.idx = Communicator::Send_J2_H;
    reg.value = static_cast<quint16>((j2_raw >> 16) & 0xFFFF);
    pointData.append(reg);

    // Joint 3
    reg.idx = Communicator::Send_J3_L;
    reg.value = static_cast<quint16>(j3_raw & 0xFFFF);
    pointData.append(reg);

    reg.idx = Communicator::Send_J3_H;
    reg.value = static_cast<quint16>((j3_raw >> 16) & 0xFFFF);
    pointData.append(reg);

    // Joint 4
    reg.idx = Communicator::Send_J4_L;
    reg.value = static_cast<quint16>(j4_raw & 0xFFFF);
    pointData.append(reg);

    reg.idx = Communicator::Send_J4_H;
    reg.value = static_cast<quint16>((j4_raw >> 16) & 0xFFFF);
    pointData.append(reg);

    // World coordinates
    reg.idx = Communicator::WorldPos_XL;
    reg.value = static_cast<quint16>(worldXRaw & 0xFFFF);
    pointData.append(reg);

    reg.idx = Communicator::WorldPos_XH;
    reg.value = static_cast<quint16>((worldXRaw >> 16) & 0xFFFF);
    pointData.append(reg);

    reg.idx = Communicator::WorldPos_YL;
    reg.value = static_cast<quint16>(worldYRaw & 0xFFFF);
    pointData.append(reg);

    reg.idx = Communicator::WorldPos_YH;
    reg.value = static_cast<quint16>((worldYRaw >> 16) & 0xFFFF);
    pointData.append(reg);

    return pointData;
}

