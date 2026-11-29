#ifndef CAMERAR_H
#define CAMERAR_H

#define CameraParameters 10
#include <QObject>
#include <QList>
#include <QStringList>
#include <QString>
#include <QMutex>
#include <QWaitCondition>
#include "public_macro.h"

#include "camerathread.h"

class Camerar : public QObject
{
    Q_OBJECT
public:

    //相机参数设置枚举值
    enum param_key
    {
        //float
        ExposureTime = 0,
        Gain,
        AcquisitionFrameRate,

       //int
        Width,
        Height,

        //enum
        TriggerMode,
        TriggerSource,

        //bool
        ReverseX,
        ReverseY,

        //to add
    };

    //硬触发机制抓图枚举值
    enum
    {
        is_not_grabbing = 0,
        is_grabbing = 1,
    };

    //相机参数相关
    CMvCamera*              m_camera = nullptr;                   //用于操作相机的指针
    MVCC_FLOATVALUE         m_cfgflt = {0};                       //用于获取相机参数float
    MVCC_INTVALUE_EX        m_cfgint = {0};                       //用于获取相机参数int
    bool                    m_cfgbool = false;                    //用于获取相机参数bool
    MVCC_ENUMVALUE          m_cfgenum = {0};                      //用于获取相机参数enum
    int                     BMode = 0;                            //用于返回相机触发模式
    bool                    m_bIsGrabbing = is_not_grabbing;      //用于硬触发机制的特殊抓图

    //专用于硬触发回调的变量
    QImage m_image_M;
    MV_CC_DEVICE_INFO_LIST  m_stDevList_M;                    //保存设备信息的链表
    bool                    m_isCameraOpened_M = false;       //是否打开设备
    MV_FRAME_OUT_INFO_EX    m_stImageInfo_M;                  //保存一帧图像信息
    char*                   m_pSaveImageBuf_M = NULL;         //保存一帧图像的指针
    int                     m_nSaveImageBufSize_M = 0;        //保存一帧图像的大小



    explicit Camerar(QObject *parent = nullptr);
    ~Camerar();

    //相机功能相关
    int ConnectCamera();
    int CloseCamera();
    void CleanupCamera();
    int CollectImg();
    int StartContinous();
    int StopContinous();
    void setMode(int state);
    //相机参数获取/设置函数
    int GetCameraParamInt(param_key key, int& value);
    int SetCameraParamInt(param_key key, int value);
    int GetCameraParamFlt(param_key key, float& value);
    int SetCameraParamFlt(param_key key, float value);
    int GetCameraParamEnum(param_key key, int& value);
    int SetCameraParamEnum(param_key key, int value);
    int GetCameraParamBool(param_key key, bool& value);
    int SetCameraParamBool(param_key key, bool value);

    //保存图片到指定文件路径
    int SaveImg(const QString& filePath);
    //获取相机图像
    QImage* GetImg();
    //用于硬触发的特殊封装的开始/结束抓图
    int ConvertGrabbing();

    //线程相关
    bool isCameraThreadInit();
    bool IsThreadRunning();
    int  InitCameraThread();
    void DestructCameraThread();
    void WaitCameraThread();
    bool flag;
    QMutex mutex;           // 互斥锁
    QWaitCondition waitCondition;
    void SetFlag(bool value);
    static int count;
    bool                    m_isCameraOpened = false;       //是否打开设备
    CameraThread* m_cameraThread = nullptr;//线程句柄，用于开启线程取流图像用
    std::atomic<bool> m_safeShutdown{false};

public slots:
    void GetContinousImg(QImage* img);
    void RecvShowLog(QString msg, Log_color color = log_color_black);
    void SendImage();  // 返回相关数据
    void SetImage(QImage* img);
private:

    QImage m_image ;

    //获取图像的相应参数
    MV_CC_DEVICE_INFO_LIST  m_stDevList;                    //保存设备信息的链表

    MV_FRAME_OUT_INFO_EX    m_stImageInfo;                  //保存一帧图像信息
    char*                   m_pSaveImageBuf = NULL;         //保存一帧图像的指针
    int                     m_nSaveImageBufSize = 0;        //保存一帧图像的大小

signals:
    void ShowLog(QString msg, Log_color color = log_color_black);
    void SendContinousImg();
    void imageReady(const QImage &image); // 定义一个信号，用于传递图像数据(回调)
    void CamerarImage(); //新定义抓图函数
};

//相机参数结构体
struct CameraParamConfig
{
    QString name;            // 参数名称
    enum ParamType { Float, Int, Bool, Enum } type;  // 参数类型
    float minValue;          // 最小值（对浮动参数和整数参数有效）
    float maxValue;          // 最大值（对浮动参数和整数参数有效）
    QStringList enumValues;  // 枚举值（仅对枚举类型有效）
};

#endif // CAMERAR_H
