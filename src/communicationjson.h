#ifndef COMMUNICATIONJSON_H
#define COMMUNICATIONJSON_H

#include <QString>
#include <QJsonArray>
#include <QList>
#include "communicator.h"


/**
 * @brief 负责自学习Json与寄存器之间的数据收发
 */
class CommunicationJson
{
public:
    static constexpr double kScale = 1000.0; // 数值缩放：mm/deg 均按 1e3

    struct Record
    {
        double angle = 0.0;
        double startX = 0.0;
        double startY = 0.0;
        double goalX = 0.0;
        double goalY = 0.0;
        double startErrRadius = 0.0;
        double speedPenalty = 0.0;
        double accPenalty = 0.0;
        double decPenalty = 0.0;
    };

    CommunicationJson();

    /**
     * @brief 解析Json文件并逐条发送到主机
     * @param filePath Json路径
     * @param communicator 通信器
     * @return true 成功，false 失败
     */
    bool sendFromJson(const QString& filePath, Communicator* communicator) const;

    /**
     * @brief 从主机读取寄存器并追加写入Json文件
     * @param filePath Json路径（不存在则新建）
     * @param communicator 通信器
     * @return true 成功，false 失败
     */
    bool receiveToJson(const QString& filePath, Communicator* communicator) const;

    /**
     * @brief 从寄存器读取一条记录
     * @param communicator 通信器
     * @return 读取的记录
     */
    static Record readRecordFromRegisters(Communicator* communicator);

    /**
     * @brief 获取JSON文件中的记录数量
     * @param filePath JSON文件路径
     * @return 记录数量，失败返回-1
     */
    static int getRecordCount(const QString& filePath);

    /**
     * @brief 从JSON文件读取最后N条记录
     * @param filePath JSON文件路径
     * @param count 要读取的记录数量
     * @return 记录列表
     */
    static QList<Record> readLastRecordsFromJson(const QString& filePath, int count);

    /**
     * @brief 保存一条记录到JSON文件
     * @param filePath JSON文件路径
     * @param rec 要保存的记录
     * @return true 成功，false 失败
     */
    static bool saveRecordToJson(const QString& filePath, const Record& rec);

    /**
     * @brief 将记录打包为寄存器数据包
     * @param rec 要打包的记录
     * @return 寄存器数据列表
     */
    static QList<Communicator::SOCKET_GLOBAL_REGISTER_REG_STRU> buildPenaltyPacket(const Record& rec);

private:
    static QJsonObject toJson(const Record& rec);
    static Record fromJsonObject(const QJsonObject& obj);

    // 工具函数：32位拆分/读取
    static void append32(QList<Communicator::SOCKET_GLOBAL_REGISTER_REG_STRU>& data,
                         Communicator::commmu_key low,
                         Communicator::commmu_key high,
                         qint32 raw);
    static double read32(Communicator* communicator,
                         Communicator::commmu_key low,
                         Communicator::commmu_key high);
};

#endif // COMMUNICATIONJSON_H
