#include "communicationjson.h"

#include <QFile>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonArray>
#include <QDebug>
#include <QList>
#include <cmath>

CommunicationJson::CommunicationJson() {}

QList<Communicator::SOCKET_GLOBAL_REGISTER_REG_STRU> CommunicationJson::buildPenaltyPacket(const Record& rec)
{
    QList<Communicator::SOCKET_GLOBAL_REGISTER_REG_STRU> data;
    const auto toRaw = [](double v)
    {
        return static_cast<qint32>(std::round(v * kScale));
    };

    append32(data, Communicator::Angle_L,        Communicator::Angle_H,        toRaw(rec.angle));
    append32(data, Communicator::Start_XL,       Communicator::Start_XH,       toRaw(rec.startX));
    append32(data, Communicator::Start_YL,       Communicator::Start_YH,       toRaw(rec.startY));
    append32(data, Communicator::Goal_XL,        Communicator::Goal_XH,        toRaw(rec.goalX));
    append32(data, Communicator::Goal_YL,        Communicator::Goal_YH,        toRaw(rec.goalY));
    append32(data, Communicator::StartPoint_AERL,Communicator::StartPoint_AERH,toRaw(rec.startErrRadius));
    append32(data, Communicator::SpeedPenint_L,  Communicator::SpeedPenint_H,  toRaw(rec.speedPenalty));
    append32(data, Communicator::AccPenint_L,    Communicator::AccPenint_H,    toRaw(rec.accPenalty));
    append32(data, Communicator::DecPenint_L,    Communicator::DecPenint_H,    toRaw(rec.decPenalty));

    return data;
}

CommunicationJson::Record CommunicationJson::readRecordFromRegisters(Communicator* communicator)
{
    Record rec;
    rec.angle          = read32(communicator, Communicator::Angle_L,        Communicator::Angle_H);
    rec.startX         = read32(communicator, Communicator::Start_XL,       Communicator::Start_XH);
    rec.startY         = read32(communicator, Communicator::Start_YL,       Communicator::Start_YH);
    rec.goalX          = read32(communicator, Communicator::Goal_XL,        Communicator::Goal_XH);
    rec.goalY          = read32(communicator, Communicator::Goal_YL,        Communicator::Goal_YH);
    rec.startErrRadius = read32(communicator, Communicator::StartPoint_AERL,Communicator::StartPoint_AERH);
    rec.speedPenalty   = read32(communicator, Communicator::SpeedPenint_L,  Communicator::SpeedPenint_H);
    rec.accPenalty     = read32(communicator, Communicator::AccPenint_L,    Communicator::AccPenint_H);
    rec.decPenalty     = read32(communicator, Communicator::DecPenint_L,    Communicator::DecPenint_H);
    return rec;
}

int CommunicationJson::getRecordCount(const QString& filePath)
{
    QFile file(filePath);
    if (!file.exists())
    {
        return 0;
    }

    if (!file.open(QIODevice::ReadOnly))
    {
        qWarning() << "[CommunicationJson] Failed to open" << filePath << "for read";
        return -1;
    }

    QJsonParseError err;
    QJsonDocument doc = QJsonDocument::fromJson(file.readAll(), &err);
    file.close();

    if (err.error != QJsonParseError::NoError)
    {
        qWarning() << "[CommunicationJson] Json parse error:" << err.errorString();
        return -1;
    }

    QJsonArray arr;
    if (doc.isArray())
    {
        arr = doc.array();
    }
    else if (doc.isObject())
    {
        arr = doc.object().value("records").toArray();
    }

    return arr.size();
}

QList<CommunicationJson::Record> CommunicationJson::readLastRecordsFromJson(const QString& filePath, int count)
{
    QList<Record> result;

    QFile file(filePath);
    if (!file.exists() || count <= 0)
    {
        return result;
    }

    if (!file.open(QIODevice::ReadOnly))
    {
        qWarning() << "[CommunicationJson] Failed to open" << filePath << "for read";
        return result;
    }

    QJsonParseError err;
    QJsonDocument doc = QJsonDocument::fromJson(file.readAll(), &err);
    file.close();

    if (err.error != QJsonParseError::NoError)
    {
        qWarning() << "[CommunicationJson] Json parse error:" << err.errorString();
        return result;
    }

    QJsonArray arr;
    if (doc.isArray())
    {
        arr = doc.array();
    }
    else if (doc.isObject())
    {
        arr = doc.object().value("records").toArray();
    }

    int totalCount = arr.size();
    int startIndex = (totalCount - count > 0) ? (totalCount - count) : 0;

    for (int i = startIndex; i < totalCount; ++i)
    {
        const QJsonValue& v = arr.at(i);
        if (v.isObject())
        {
            result.append(fromJsonObject(v.toObject()));
        }
    }

    return result;
}

bool CommunicationJson::saveRecordToJson(const QString& filePath, const Record& rec)
{
    QJsonArray arr;
    QFile file(filePath);
    
    if (file.exists())
    {
        if (!file.open(QIODevice::ReadOnly))
        {
            qWarning() << "[CommunicationJson] Failed to open" << filePath << "for read";
            return false;
        }
        QJsonParseError err;
        QJsonDocument doc = QJsonDocument::fromJson(file.readAll(), &err);
        file.close();
        if (err.error != QJsonParseError::NoError)
        {
            qWarning() << "[CommunicationJson] Json parse error:" << err.errorString();
            return false;
        }

        if (doc.isArray())
        {
            arr = doc.array();
        }
        else if (doc.isObject())
        {
            arr = doc.object().value("records").toArray();
        }
    }

    arr.append(toJson(rec));

    // 保存（优先保存为对象+records，兼容旧数组格式）
    QJsonObject root;
    root.insert("records", arr);
    QJsonDocument outDoc(root);

    if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate))
    {
        qWarning() << "[CommunicationJson] Failed to open" << filePath << "for write";
        return false;
    }
    file.write(outDoc.toJson(QJsonDocument::Indented));
    file.close();

    return true;
}

QJsonObject CommunicationJson::toJson(const Record& rec)
{
    QJsonObject obj;
    obj.insert("angle", rec.angle);
    obj.insert("start_x", rec.startX);
    obj.insert("start_y", rec.startY);
    obj.insert("goal_x", rec.goalX);
    obj.insert("goal_y", rec.goalY);
    obj.insert("start_error_radius", rec.startErrRadius);
    obj.insert("speed_penalty", rec.speedPenalty);
    obj.insert("acc_penalty", rec.accPenalty);
    obj.insert("dec_penalty", rec.decPenalty);
    return obj;
}

CommunicationJson::Record CommunicationJson::fromJsonObject(const QJsonObject& obj)
{
    Record rec;
    rec.angle          = obj.value("angle").toDouble();
    rec.startX         = obj.value("start_x").toDouble();
    rec.startY         = obj.value("start_y").toDouble();
    rec.goalX          = obj.value("goal_x").toDouble();
    rec.goalY          = obj.value("goal_y").toDouble();
    rec.startErrRadius = obj.value("start_error_radius").toDouble();
    rec.speedPenalty   = obj.value("speed_penalty").toDouble();
    rec.accPenalty     = obj.value("acc_penalty").toDouble();
    rec.decPenalty     = obj.value("dec_penalty").toDouble();
    return rec;
}

void CommunicationJson::append32(QList<Communicator::SOCKET_GLOBAL_REGISTER_REG_STRU>& data,
                                 Communicator::commmu_key low,
                                 Communicator::commmu_key high,
                                 qint32 raw)
{
    Communicator::SOCKET_GLOBAL_REGISTER_REG_STRU reg;
    reg.idx = low;
    reg.value = static_cast<quint16>(raw & 0xFFFF);
    data.append(reg);

    reg.idx = high;
    reg.value = static_cast<quint16>((raw >> 16) & 0xFFFF);
    data.append(reg);
}

double CommunicationJson::read32(Communicator* communicator,
                                 Communicator::commmu_key low,
                                 Communicator::commmu_key high)
{
    quint32 lo = communicator->GetData(low);
    quint32 hi = communicator->GetData(high);
    qint32 combined = static_cast<qint32>((hi << 16) | lo);
    return static_cast<double>(combined) / kScale;
}

bool CommunicationJson::sendFromJson(const QString& filePath, Communicator* communicator) const
{
    if (!communicator)
    {
        qWarning() << "[CommunicationJson] communicator is null";
        return false;
    }

    QFile file(filePath);
    if (!file.open(QIODevice::ReadOnly))
    {
        qWarning() << "[CommunicationJson] Failed to open" << filePath;
        return false;
    }

    QJsonParseError err;
    const QJsonDocument doc = QJsonDocument::fromJson(file.readAll(), &err);
    file.close();
    if (err.error != QJsonParseError::NoError)
    {
        qWarning() << "[CommunicationJson] Json parse error:" << err.errorString();
        return false;
    }

    QJsonArray arr;
    if (doc.isArray())
    {
        arr = doc.array();
    }
    else if (doc.isObject())
    {
        arr = doc.object().value("records").toArray();
    }

    if (arr.isEmpty())
    {
        qWarning() << "[CommunicationJson] No records found";
        return false;
    }

    for (const QJsonValue& v : arr)
    {
        if (!v.isObject())
            continue;
        Record rec = fromJsonObject(v.toObject());
        auto packet = buildPenaltyPacket(rec);
        if (packet.isEmpty())
            continue;
        if (communicator->WriteCom(packet) != AC_OK)
        {
            qWarning() << "[CommunicationJson] WriteCom failed for one record";
            return false;
        }
    }

    return true;
}

bool CommunicationJson::receiveToJson(const QString& filePath, Communicator* communicator) const
{
    if (!communicator)
    {
        qWarning() << "[CommunicationJson] communicator is null";
        return false;
    }

    Record rec = readRecordFromRegisters(communicator);

    QJsonArray arr;
    QFile file(filePath);
    if (file.exists())
    {
        if (!file.open(QIODevice::ReadOnly))
        {
            qWarning() << "[CommunicationJson] Failed to open" << filePath << "for read";
            return false;
        }
        QJsonParseError err;
        QJsonDocument doc = QJsonDocument::fromJson(file.readAll(), &err);
        file.close();
        if (err.error != QJsonParseError::NoError)
        {
            qWarning() << "[CommunicationJson] Json parse error:" << err.errorString();
            return false;
        }

        if (doc.isArray())
        {
            arr = doc.array();
        }
        else if (doc.isObject())
        {
            arr = doc.object().value("records").toArray();
        }
    }
    else
    {
        // 不存在则创建新的
        arr = QJsonArray();
    }

    arr.append(toJson(rec));

    // 保存（优先保存为对象+records，兼容旧数组格式）
    QJsonObject root;
    root.insert("records", arr);
    QJsonDocument outDoc(root);

    if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate))
    {
        qWarning() << "[CommunicationJson] Failed to open" << filePath << "for write";
        return false;
    }
    file.write(outDoc.toJson(QJsonDocument::Indented));
    file.close();

    return true;
}
