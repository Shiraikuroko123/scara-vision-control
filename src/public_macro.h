/**
 * @file public_macro.h
 * @brief 全局宏定义、常量和公共头文件
 * @details 包含项目级别的宏定义、返回值、位操作宏、日志颜色枚举等
 */

#ifndef PUBLIC_MACRO_H
#define PUBLIC_MACRO_H

//==============================================================================
// 编译配置
//==============================================================================

#pragma execution_character_set("utf-8")
#pragma comment(lib, "ws2_32.lib")

//==============================================================================
// Qt头文件包含
//==============================================================================

#include <QCoreApplication>
#include <QDate>
#include <QDebug>
#include <QDir>
#include <QElapsedTimer>
#include <QSettings>
#include <QString>
#include <QTextCodec>
#include <QThread>
#include <QTime>
#include <QTimer>
#include <QtMath>

//==============================================================================
// 返回值常量
//==============================================================================

/** @brief 操作成功返回值 */
constexpr int AC_OK = 0;

/** @brief 操作失败返回值 */
constexpr int AC_ERR = -1;

//==============================================================================
// 位操作宏
//==============================================================================

/**
 * @brief 将两个16位值合并为32位值
 * @param valueL 低16位
 * @param valueH 高16位
 */
#define TYPE16_TO_32(valueL, valueH) ((valueL) + ((valueH) << 16))

/**
 * @brief 获取32位值的高16位
 * @param value 32位值
 */
#define GET32HIGH(value) ((value) >> 16)

/**
 * @brief 获取32位值的低16位
 * @param value 32位值
 */
#define GET32LOW(value) ((value) & 0xFFFF)

//==============================================================================
// 路径常量
//==============================================================================

/** @brief 日志文件夹路径 */
#define LOG_FOLDER "log/"

/** @brief 配置文件路径 */
#define CONFIG_FILE_PATH "/config/config.ini"

//==============================================================================
// 枚举类型
//==============================================================================

/**
 * @brief 日志颜色枚举
 * @details 用于控制日志输出的显示颜色
 */
enum Log_color
{
    log_color_black = 0,  ///< 黑色
    log_color_red,        ///< 红色（错误）
    log_color_blue,       ///< 蓝色（信息）
    log_color_green       ///< 绿色（成功）
};

#endif // PUBLIC_MACRO_H
