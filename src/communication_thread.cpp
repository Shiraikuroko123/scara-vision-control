/**
 * @file communication_thread.cpp
 * @brief 通信线程模块实现
 */

#include "communication_thread.h"
#include "mainwindow.h"
#include "public_macro.h"
#include "communicationjson.h"
#include "trajectorysender.h"
#include <QDebug>
#include <cmath>

//==============================================================================
// 线程常量
//==============================================================================

namespace
{
    /** @brief 线程循环间隔（毫秒），约200Hz */
    constexpr int kThreadSleepMs = 5;

    /** @brief 线程停止等待超时（毫秒） */
    constexpr int kThreadStopTimeoutMs = 3000;

    /** @brief 角度转弧度系数 */
    constexpr double kDeg2Rad = M_PI / 180.0;

    /** @brief 角度容差（弧度，约2度） */
    constexpr double kAngleTolerance = 0.0349;

    /** @brief 最大角度变化（弧度，90度） */
    constexpr double kMaxAngleDelta = M_PI / 2;

    /** @brief 默认连杆长度 */
    constexpr double kDefaultL1 = 325.0;
    constexpr double kDefaultL2 = 275.0;
    constexpr double kDefaultJ1Limit = 128.0;
    constexpr double kDefaultJ2Limit = 145.0;

    /** @brief 重传命令值 */
    constexpr quint16 kResendCommand = 666;

    /** @brief 正常发送命令值 */
    constexpr quint16 kSendCommand = 999;

    /** @brief 发送数据后延时（毫秒） */
    constexpr int kSendDelayMs = 10;
}

//==============================================================================
// 构造函数与析构函数
//==============================================================================

CommunicationThread::CommunicationThread(MainWindow *parent)
    : QThread(parent)
    , m_mainWindow(parent)
    , m_communicator(nullptr)
    , m_trajectorySender(nullptr)
    , m_stopFlag(0)
    , m_sendFlag(false)
    , m_sendFlagAgain(false)
    , m_isResending(false)
    , m_totalTrajectoryPoints(0)
    , m_packNum(0)
    , m_XL(0), m_XH(0)
    , m_YL(0), m_YH(0)
    , m_ZL(0), m_ZH(0)
    , m_RL(0), m_RH(0)
    , m_J1L(0)
    , m_sqlCurrentIndex(0)
    , m_sqlSending(false)
    , m_sqlWaitingForAck(false)
    , m_sqlStatus(0)
    , m_lastSqlCommand(0)
{
}

CommunicationThread::~CommunicationThread()
{
    stopThread();
    wait(kThreadStopTimeoutMs);
}

//==============================================================================
// 通信器管理
//==============================================================================

void CommunicationThread::setCommunicator(Communicator *communicator)
{
    QMutexLocker locker(&m_mutex);
    m_communicator = communicator;
}

void CommunicationThread::setTrajectorySender(TrajectorySender *sender)
{
    QMutexLocker locker(&m_mutex);
    m_trajectorySender = sender;
}

//==============================================================================
// 线程控制
//==============================================================================

void CommunicationThread::stopThread()
{
    m_stopFlag.storeRelease(1);
    m_condition.wakeAll();
}

//==============================================================================
// 发送控制
//==============================================================================

void CommunicationThread::setSendFlag(bool flag)
{
    QMutexLocker locker(&m_sendMutex);
    m_sendFlag = flag;
}

void CommunicationThread::setSendFlagAgain(bool flag)
{
    QMutexLocker locker(&m_sendMutex);
    m_sendFlagAgain = flag;
}

//==============================================================================
// 轨迹数据管理
//==============================================================================

void CommunicationThread::setPendingTrajectory(const std::vector<JointState>& trajectory,
                                               size_t totalPoints,
                                               const std::vector<QPointF>& worldPoints,
                                               const std::vector<float>& j4Angles)
{
    QMutexLocker locker(&m_sendMutex);
    m_pendingTrajectory = trajectory;
    m_pendingWorldPoints = worldPoints;
    m_pendingJ4Angles = j4Angles;
    m_totalTrajectoryPoints = totalPoints;
}

void CommunicationThread::setPackNum(int packNum)
{
    QMutexLocker locker(&m_sendMutex);
    m_packNum = packNum;
}

int CommunicationThread::getPackNum() const
{
    QMutexLocker locker(&m_sendMutex);
    return m_packNum;
}

void CommunicationThread::incrementPackNum()
{
    QMutexLocker locker(&m_sendMutex);
    ++m_packNum;
}

//==============================================================================
// UI数据接口
//==============================================================================

void CommunicationThread::getUIValues(double &L1, double &L2,
                                      double &J1Limit, double &J2Limit)
{
    if (m_mainWindow != nullptr)
    {
        m_mainWindow->getUIValues(L1, L2, J1Limit, J2Limit);
    }
    else
    {
        // 使用默认值
        L1 = kDefaultL1;
        L2 = kDefaultL2;
        J1Limit = kDefaultJ1Limit;
        J2Limit = kDefaultJ2Limit;
    }
}

//==============================================================================
// 状态查询
//==============================================================================

bool CommunicationThread::isResending() const
{
    QMutexLocker locker(&m_sendMutex);
    return m_isResending;
}

//==============================================================================
// 命令处理
//==============================================================================

void CommunicationThread::handle666Resend()
{
    QMutexLocker locker(&m_sendMutex);

    // 设置重传标志，阻止999发送
    if (!m_isResending)
    {
        m_isResending = true;
        emit resendingStateChanged(true);
        emit logMessage(QString("收到666，立即停止999，开始重传"), log_color_blue);
    }

    // 检查是否还有待发送的数据
    if (m_packNum > static_cast<int>(m_totalTrajectoryPoints) ||
        m_pendingTrajectory.empty())
    {
        if (m_packNum >= static_cast<int>(m_totalTrajectoryPoints))
        {
            emit logMessage(QString("所有 %1 个轨迹点已发送完成")
                            .arg(m_totalTrajectoryPoints), log_color_green);
            clearTrajectoryState();
        }
        return;
    }

    // 确定需要重发的点索引
    int resendIndex = m_packNum - 1;

    // 边界检查
    if (resendIndex < 0 ||
        resendIndex >= static_cast<int>(m_pendingTrajectory.size()))
    {
        emit logMessage(QString("重发索引错误: %1，总点数: %2")
                        .arg(resendIndex).arg(m_totalTrajectoryPoints),
                        log_color_red);
        m_isResending = false;
        emit resendingStateChanged(false);
        return;
    }

    // 直接调用轨迹发送器进行重传
    if (m_trajectorySender != nullptr)
    {
        locker.unlock();
        m_trajectorySender->resendPreviousPack();
    }
}

void CommunicationThread::handle999Send()
{
    QMutexLocker locker(&m_sendMutex);

    // 如果正在重传，不处理999
    if (m_isResending)
    {
        return;
    }

    // 检查是否还有待发送的数据
    if (m_packNum >= static_cast<int>(m_totalTrajectoryPoints) ||
        m_pendingTrajectory.empty())
    {
        if (m_packNum >= static_cast<int>(m_totalTrajectoryPoints))
        {
            emit logMessage(QString("所有 %1 个轨迹点已发送完成")
                            .arg(m_totalTrajectoryPoints), log_color_green);
            clearTrajectoryState();
        }
        return;
    }

    // 直接调用轨迹发送器进行发送
    if (m_trajectorySender != nullptr)
    {
        locker.unlock();
        m_trajectorySender->sendNextPack();
    }
}

void CommunicationThread::clearTrajectoryState()
{
    // 注意：调用此函数时应已持有m_sendMutex锁
    m_pendingTrajectory.clear();
    m_pendingWorldPoints.clear();
    m_pendingJ4Angles.clear();
    m_totalTrajectoryPoints = 0;
    m_packNum = 0;
    m_sendFlag = false;
    m_sendFlagAgain = false;
    m_isResending = false;
    emit resendingStateChanged(false);
}

//==============================================================================
// 数据处理
//==============================================================================

void CommunicationThread::readAndProcessData()
{
    if (m_communicator == nullptr)
    {
        return;
    }

    // 读取寄存器数据
    m_communicator->Read();

    // 获取位置数据
    m_XL = m_communicator->GetData(Communicator::X_L);
    m_XH = m_communicator->GetData(Communicator::X_H);
    m_YL = m_communicator->GetData(Communicator::Y_L);
    m_YH = m_communicator->GetData(Communicator::Y_H);
    m_ZL = m_communicator->GetData(Communicator::Z_L);
    m_ZH = m_communicator->GetData(Communicator::Z_H);
    m_RL = m_communicator->GetData(Communicator::R_L);
    m_RH = m_communicator->GetData(Communicator::R_H);

    // 获取预判数据
    quint16 predictedAngleL = m_communicator->GetData(Communicator::Predicted_Angle_L);
    quint16 predictedAngleH = m_communicator->GetData(Communicator::Predicted_Angle_H);
    quint16 predictedAltitudeL = m_communicator->GetData(Communicator::Predicted_altitude_L);
    quint16 predictedAltitudeH = m_communicator->GetData(Communicator::Predicted_altitude_H);

    // 获取控制命令
    m_J1L = m_communicator->GetData(Communicator::Send_Num);

    // 组合32位数值
    qint32 j1_raw = static_cast<qint32>((static_cast<quint32>(m_XH) << 16) | m_XL);
    qint32 j2_raw = static_cast<qint32>((static_cast<quint32>(m_YH) << 16) | m_YL);
    qint32 j3_raw = static_cast<qint32>((static_cast<quint32>(m_ZH) << 16) | m_ZL);
    qint32 j4_raw = static_cast<qint32>((static_cast<quint32>(m_RH) << 16) | m_RL);
    qint32 predictedAngleRaw = static_cast<qint32>(
        (static_cast<quint32>(predictedAngleH) << 16) | predictedAngleL);
    qint32 predictedAltitudeRaw = static_cast<qint32>(
        (static_cast<quint32>(predictedAltitudeH) << 16) | predictedAltitudeL);

    // 转换为物理单位
    double theta1 = (static_cast<double>(j1_raw) / 1000.0) * kDeg2Rad;
    double theta2 = (static_cast<double>(j2_raw) / 1000.0) * kDeg2Rad;
    double theta3 = static_cast<double>(j3_raw) / 1000.0;  // 高度，不需要转弧度
    double theta4 = (static_cast<double>(j4_raw) / 1000.0) * kDeg2Rad;
    double predictedAngleDeg = static_cast<double>(predictedAngleRaw) / 1000.0;
    double predictedAltitude = static_cast<double>(predictedAltitudeRaw) / 1000.0;

    // 发送预判数据更新
    emit updatePredictedData(predictedAngleDeg, predictedAltitude); /// --- 预先角度与高度

    // 转换为角度显示
    double deg1 = theta1 / kDeg2Rad;
    double deg2 = theta2 / kDeg2Rad;
    double height = theta3;
    double deg4 = theta4 / kDeg2Rad;

    // 发送关节角度更新
    emit updateJointAngles(deg1, deg2, height, deg4);  /// --- 关节角度更新

    // 计算正运动学获取世界坐标
    double L1, L2, J1Limit, J2Limit;
    getUIValues(L1, L2, J1Limit, J2Limit);  /// --- 获取最新的关节角度（从Mainwindows）

    double J1Eff = (std::abs(J1Limit) > 0.1) ? J1Limit : 180.0;
    double J2Eff = (std::abs(J2Limit) > 0.1) ? J2Limit : 180.0;

    double t1_min = -J1Eff * kDeg2Rad;
    double t1_max = J1Eff * kDeg2Rad;
    double t2_min = -J2Eff * kDeg2Rad;
    double t2_max = J2Eff * kDeg2Rad;

    ScaraRobotEnhanced robot(L1, L2, Orientation::Y_PLUS,
                             t1_min, t1_max, t2_min, t2_max,
                             kAngleTolerance, kMaxAngleDelta);

    // 计算末端执行器位置
    auto positions = robot.forwardKinematics(theta1, theta2);
    const auto& end_effector = positions[1];

    double worldX = end_effector.x;
    double worldY = end_effector.y;

    // 发送世界坐标更新
    emit updateWorldCoords(worldX, worldY);  /// --- 发送世界坐标
    emit updateRealtimeTrajectory(worldX, worldY); /// --- 发送实时轨迹（尖头）
    
    // 同时发送关节角度和世界坐标，用于关节动画
    emit updateJointAndWorld(deg1, deg2, worldX, worldY); /// --- 发送实时轨迹方程

    // 处理控制命令
    processControlCommands();  /// --- 轨迹命令
    
    // 处理SQL命令 --- 自学习命令
    processSqlCommands();   /// --- Sql 命令
}

void CommunicationThread::processControlCommands()
{
    QMutexLocker locker(&m_sendMutex);

    // 优先处理666：立即停止999，开始重传
    if (m_J1L == kResendCommand && m_sendFlagAgain)
    {
        locker.unlock();
        handle666Resend();
        return;
    }

    // 处理999：只有在非重传状态下才处理
    if (m_J1L == kSendCommand)
    {
        // 如果重传后收到999，说明重传成功
        if (m_isResending)
        {
            m_isResending = false;
            emit resendingStateChanged(false);
            emit logMessage(QString("重传成功，收到999确认，恢复999发送"),
                            log_color_green);
        }

        if (m_sendFlag && !m_isResending)
        {
            locker.unlock();
            handle999Send();
        }
    }
}

void CommunicationThread::setJsonFilePath(const QString& filePath)
{
    QMutexLocker locker(&m_mutex);
    m_jsonFilePath = filePath;
}

void CommunicationThread::processSqlCommands()
{
    if (m_communicator == nullptr)
    {
        return;
    }

    quint16 sqlCommand = m_communicator->GetData(Communicator::Sql_Command);

    // 防止重复处理相同的命令
    if (sqlCommand == m_lastSqlCommand && sqlCommand != 4)
    {
        return;
    }

    // 主机查询功能：Sql_Command == 1
    if (sqlCommand == 1)
    {
        QMutexLocker locker(&m_mutex);
        m_lastSqlCommand = sqlCommand; // 防止重复进入同一状态
        
        quint16 sqlNumber = m_communicator->GetData(Communicator::Sql_Number); // 获取Number 数据
        
        if (m_jsonFilePath.isEmpty())
        {
            emit logMessage(QString("JSON文件路径未设置"), log_color_red);
            return;
        }

        int recordCount = CommunicationJson::getRecordCount(m_jsonFilePath);
        if (recordCount < 0)
        {
            emit logMessage(QString("读取JSON文件失败"), log_color_red);
            return;
        }

        if (static_cast<int>(sqlNumber) < recordCount)
        {
            // 读取需要更新的数据
            int updateCount = recordCount - static_cast<int>(sqlNumber);
            m_sqlRecordList = CommunicationJson::readLastRecordsFromJson(m_jsonFilePath, updateCount);
            
            if (!m_sqlRecordList.isEmpty())
            {
                m_sqlCurrentIndex = 0;
                m_sqlSending = true;
                m_sqlWaitingForAck = false;
                m_sqlStatus = 2;
                emit logMessage(QString("需要更新 %1 条记录").arg(updateCount), log_color_blue);
                locker.unlock();
                SendSqlINFO(2);
            }
            else
            {
                locker.unlock();
                SendSqlINFO(3);
            }
        }
        else
        {
            // 不需要更新
            emit logMessage(QString("主机数据已是最新，无需更新"), log_color_green);
            locker.unlock();
            SendSqlINFO(3);
        }
    }
    // 主机写入功能：Sql_Command == 6
    else if (sqlCommand == 6)
    {
        QMutexLocker locker(&m_mutex);
        m_lastSqlCommand = sqlCommand;
        
        if (m_jsonFilePath.isEmpty())
        {
            emit logMessage(QString("JSON文件路径未设置"), log_color_red);
            return;
        }
        locker.unlock();
        RecvSqlINFO(2, m_jsonFilePath);
    }
    // 主机写入功能：Sql_Command == 8
    else if (sqlCommand == 8)
    {
        QMutexLocker locker(&m_mutex);
        m_lastSqlCommand = sqlCommand;
        locker.unlock();
        RecvSqlINFO(3, m_jsonFilePath);
    }
    // 处理发送确认：Sql_Command == 4（继续发送下一组）
    else if (sqlCommand == 4 && m_sqlSending && m_sqlWaitingForAck)
    {
        QMutexLocker locker(&m_mutex);
        m_lastSqlCommand = sqlCommand;
        m_sqlWaitingForAck = false;
        locker.unlock();
        // 继续发送下一组
        SendSqlINFO(m_sqlStatus);
    }
}

void CommunicationThread::SendSqlINFO(int status)
{
    if (m_communicator == nullptr)
    {
        return;
    }

    QMutexLocker locker(&m_mutex);

    if (status == 3)
    {
        // 不需要更新，直接发送终止命令
        QList<Communicator::SOCKET_GLOBAL_REGISTER_REG_STRU> data;
        Communicator::SOCKET_GLOBAL_REGISTER_REG_STRU reg;
        reg.idx = Communicator::Sql_Command;
        reg.value = 5;  // 终止发送
        data.append(reg);
        
        if (m_communicator->WriteCom(data) == AC_OK)
        {
            emit logMessage(QString("发送终止命令（Sql_Command = 5）"), log_color_green);
        }
        else
        {
            emit logMessage(QString("发送终止命令失败"), log_color_red);
        }
        
        m_sqlSending = false;
        m_sqlWaitingForAck = false;
        m_sqlRecordList.clear();
        m_sqlCurrentIndex = 0;
        m_lastSqlCommand = 0;  // 重置，允许处理新命令
        return;
    }

    if (status == 2)
    {
        if (m_sqlRecordList.isEmpty())
        {
            // 没有数据可发送，发送终止命令
            QList<Communicator::SOCKET_GLOBAL_REGISTER_REG_STRU> data;
            Communicator::SOCKET_GLOBAL_REGISTER_REG_STRU reg;
            reg.idx = Communicator::Sql_Command;
            reg.value = 5;  // 终止发送
            data.append(reg);
            
            if (m_communicator->WriteCom(data) == AC_OK)
            {
                emit logMessage(QString("所有数据发送完成，发送终止命令"), log_color_green);
            }
            
            m_sqlSending = false;
            m_sqlWaitingForAck = false;
            m_sqlRecordList.clear();
            m_sqlCurrentIndex = 0;
            m_lastSqlCommand = 0;  // 重置，允许处理新命令
            return;
        }

        // 检查是否还有数据要发送
        if (m_sqlCurrentIndex >= m_sqlRecordList.size())
        {
            // 所有数据已发送，发送终止命令
            QList<Communicator::SOCKET_GLOBAL_REGISTER_REG_STRU> data;
            Communicator::SOCKET_GLOBAL_REGISTER_REG_STRU reg;
            reg.idx = Communicator::Sql_Command;
            reg.value = 5;  // 终止发送
            data.append(reg);
            
            if (m_communicator->WriteCom(data) == AC_OK)
            {
                emit logMessage(QString("所有数据发送完成，发送终止命令"), log_color_green);
            }
            
            m_sqlSending = false;
            m_sqlWaitingForAck = false;
            m_sqlRecordList.clear();
            m_sqlCurrentIndex = 0;
            m_lastSqlCommand = 0;  // 重置，允许处理新命令
            return;
        }

        // 发送当前记录
        const CommunicationJson::Record& rec = m_sqlRecordList.at(m_sqlCurrentIndex);
        QList<Communicator::SOCKET_GLOBAL_REGISTER_REG_STRU> data = CommunicationJson::buildPenaltyPacket(rec);

        // 判断是否是最后一条记录
        bool isLastRecord = (m_sqlCurrentIndex == m_sqlRecordList.size() - 1);
        
        // 添加命令：最后一条发送5，否则发送3
        Communicator::SOCKET_GLOBAL_REGISTER_REG_STRU reg;
        reg.idx = Communicator::Sql_Command;
        reg.value = isLastRecord ? 5 : 3;  // 5-终止，3-继续
        data.append(reg);

        if (m_communicator->WriteCom(data) == AC_OK)
        {
            emit logMessage(QString("发送第 %1/%2 条记录，命令=%3")
                            .arg(m_sqlCurrentIndex + 1)
                            .arg(m_sqlRecordList.size())
                            .arg(isLastRecord ? 5 : 3),
                            log_color_blue);
            
            m_sqlCurrentIndex++;
            
            if (!isLastRecord)
            {
                // 等待主机确认（Sql_Command == 4）
                m_sqlWaitingForAck = true;
            }
            else
            {
                // 最后一条已发送，结束
                m_sqlSending = false;
                m_sqlWaitingForAck = false;
                m_sqlRecordList.clear();
                m_sqlCurrentIndex = 0;
                m_lastSqlCommand = 0;  // 重置，允许处理新命令
            }
        }
        else
        {
            emit logMessage(QString("发送记录失败"), log_color_red);
            m_sqlSending = false;
            m_sqlWaitingForAck = false;
        }
    }
}

void CommunicationThread::RecvSqlINFO(int status, const QString& filePath)
{
    if (m_communicator == nullptr)
    {
        return;
    }

    if (status == 2)
    {
        // 读取寄存器并保存到JSON
        CommunicationJson::Record rec = CommunicationJson::readRecordFromRegisters(m_communicator);
        
        if (CommunicationJson::saveRecordToJson(filePath, rec))
        {
            emit logMessage(QString("成功保存记录到JSON文件"), log_color_green);
        }
        else
        {
            emit logMessage(QString("保存记录到JSON文件失败"), log_color_red);
        }
    }
    else if (status == 3)
    {
        // 仅打印完成消息
        emit logMessage(QString("更新完毕！！！"), log_color_green);
    }
}

//==============================================================================
// 线程主循环
//==============================================================================

void CommunicationThread::run()
{
    while (m_stopFlag.loadAcquire() == 0)
    {
        readAndProcessData();
        msleep(kThreadSleepMs);
    }
}
