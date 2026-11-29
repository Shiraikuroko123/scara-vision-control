#include "camerar.h"
#include <QWaitCondition>
#include <QMutex>


//static int count = 0;
Camerar::Camerar(QObject *parent)
    : QObject{parent}
{
    InitCameraThread();
    flag = false;
}

Camerar::~Camerar()
{
    DestructCameraThread();

    if (m_pSaveImageBuf)
    {
        free(m_pSaveImageBuf);
        m_pSaveImageBuf = nullptr;
    }
}
void Camerar::SetFlag(bool value) {
    QMutexLocker locker(&mutex); // 自动锁定和解锁
    flag = value;
    if (value) {
        waitCondition.wakeAll(); // 唤醒所有等待的线程
    }
}
//硬触发回调函数
void ImageCallback(unsigned char *pData, MV_FRAME_OUT_INFO_EX *pFrameInfo, void *pUser)
{
    if(pData == NULL || pFrameInfo == NULL || pUser == NULL)
    {
        return;
    }
    qDebug()<<"ImageCallback:"<<"2323";
    Camerar *camerar = (Camerar*)pUser;
     qDebug()<<"ImageCallback:"<<"2424";
    if (NULL == camerar->m_pSaveImageBuf_M || (pFrameInfo->nFrameLen) > (camerar->m_nSaveImageBufSize_M))
    {
        if (camerar->m_pSaveImageBuf_M)
        {
            free(camerar->m_pSaveImageBuf_M);
            camerar->m_pSaveImageBuf_M = nullptr;
        }
     qDebug()<<"ImageCallback:"<<"2525";
        camerar->m_pSaveImageBuf_M = (char *)malloc(sizeof(char) * pFrameInfo->nFrameLen);
        if (camerar->m_pSaveImageBuf_M == NULL)
        {
            // LeaveCriticalSection(&m_hSaveImageMux);
            return;//0;
        }
     qDebug()<<"ImageCallback:"<<"2626";
        camerar->m_nSaveImageBufSize_M = pFrameInfo->nFrameLen;
    }
    qDebug()<<"ImageCallback:"<<"2222";
    memcpy(camerar->m_pSaveImageBuf_M, pData, pFrameInfo->nFrameLen);

    camerar->m_image_M = QImage((uchar*)pData,pFrameInfo->nWidth,pFrameInfo->nHeight,QImage::Format_Grayscale8);
    // camerar->SetFlag(true);
    // emit camerar->imageReady(camerar->m_image_M); // read image
}

void Camerar::SendImage()
{
    qDebug()<<"线程判断中";
}

int Camerar::ConnectCamera()
{
    //查找相机
    int nRet = MV_CC_EnumDevices(MV_GIGE_DEVICE | MV_USB_DEVICE, &m_stDevList);
    if (MV_OK != nRet)
    {
        return -1;
    }

    if(m_stDevList.nDeviceNum <= 0)
    {
        emit ShowLog(QString("未扫描到相机"),log_color_red);
    }

    // ch:将值加入到信息列表框中并显示出来 | en:Add value to the information list box and display
    for (unsigned int i = 0; i < m_stDevList.nDeviceNum; i++)
    {
        MV_CC_DEVICE_INFO* pDeviceInfo = m_stDevList.pDeviceInfo[i];
        if (nullptr == pDeviceInfo)
        {
            continue;
        }

        QString str;
        if (pDeviceInfo->nTLayerType == MV_GIGE_DEVICE)
        {
            int nIp1 = ((m_stDevList.pDeviceInfo[i]->SpecialInfo.stGigEInfo.nCurrentIp & 0xff000000) >> 24);
            int nIp2 = ((m_stDevList.pDeviceInfo[i]->SpecialInfo.stGigEInfo.nCurrentIp & 0x00ff0000) >> 16);
            int nIp3 = ((m_stDevList.pDeviceInfo[i]->SpecialInfo.stGigEInfo.nCurrentIp & 0x0000ff00) >> 8);
            int nIp4 = (m_stDevList.pDeviceInfo[i]->SpecialInfo.stGigEInfo.nCurrentIp & 0x000000ff);
            str = QString("%1.%2.%3.%4").arg(nIp1).arg(nIp2).arg(nIp3).arg(nIp4);
            emit this->ShowLog(QString("扫描相机成功:")+str);
        }
    }

    //连接相机
    //emit ShowLog(QString("打开相机操作"));

    if (true == m_isCameraOpened || nullptr != m_camera)
    {
        emit ShowLog(QString("已有打开的相机"),log_color_red);
        return AC_ERR;
    }
    int nIndex = 0;
    if ((nIndex < 0) || (nIndex >= MV_MAX_DEVICE_NUM))
    {
        emit ShowLog(QString("相机索引错误"),log_color_red);
        return -1;
    }

    // ch:由设备信息创建设备实例 | en:Device instance created by device information
    if (nullptr == m_stDevList.pDeviceInfo[nIndex])
    {
        emit ShowLog(QString("打开相机失败2"),log_color_red);
        //ErrorMsgBox("打开相机失败2");
        return -1;
    }

    m_camera = new CMvCamera();
    if (nullptr == m_camera)
    {
        return -1;
    }
    nRet = m_camera->Open(m_stDevList.pDeviceInfo[nIndex]);
    if (MV_OK != nRet)
    {
        delete m_camera;
        m_camera = nullptr;
        emit ShowLog(QString("打开相机失败, 请检查相机是否被占用"),log_color_red);
        return -1;
    }

    //根据相机用户集中的触发模式选择是否注册回调
    GetCameraParamEnum(Camerar::TriggerMode,BMode);
    if(BMode)
    {
        setMode(1);
        emit ShowLog("注册m_cameraThread");
    }
    else
    {
        setMode(2);
        emit ShowLog("注销m_cameraThread");
    }

    m_isCameraOpened = true;
    emit ShowLog(tr("打开相机成功"));
    InitCameraThread();

    // ch:̽探测网络最佳包大小（只对GigE相机有效） | en:Detection network optimal package size(It only works for the GigE camera)
    if (m_stDevList.pDeviceInfo[nIndex]->nTLayerType == MV_GIGE_DEVICE)
    {
        unsigned int nPacketSize = 0;
        nRet = m_camera->GetOptimalPacketSize(&nPacketSize);
        if (nRet == MV_OK)
        {
            nRet = m_camera->SetIntValue("GevSCPSPacketSize",nPacketSize);
            if(nRet != MV_OK)
            {
                emit ShowLog(QString("设置参数GevSCPSPacketSize失败"));
            }
        }
        else
        {
            emit ShowLog(QString("获取参数GevSCPSPacketSize失败"));
        }
    }

    return AC_OK;
}


int Camerar::CloseCamera()
{
    if(m_camera == nullptr)
    {
        emit ShowLog(tr("关闭错误, 空相机指针"),log_color_red);
        m_isCameraOpened = false;
        return -1;
    }

    if(m_isCameraOpened == false)
    {
        emit ShowLog(tr("未连接相机, 无法关闭"),log_color_red);
        return -1;
    }

    int ret = m_camera->Close();
    if(ret != MV_OK)
    {
        emit ShowLog(tr("关闭相机失败"),log_color_red);
        return -1;
    }

    m_isCameraOpened = false;

    if(m_camera != nullptr)
    {
        delete m_camera;
        m_camera = nullptr;
    }
    DestructCameraThread();

    emit ShowLog(tr("关闭相机成功"));

    return AC_OK;
}

void Camerar::CleanupCamera()
{
    if (m_camera) {
        m_camera->Close();
        delete m_camera;
        m_camera = nullptr;
    }
    m_isCameraOpened = false;
}

int Camerar::CollectImg()
{
    emit ShowLog(tr("拍照操作"));

    if(!m_isCameraOpened)
    {
        emit ShowLog(tr("尚未打开相机，无法拍照"));
        return -1;
    }

    if(m_camera == nullptr)
    {
        emit ShowLog(tr("空相机指针"),log_color_red);
        return -1;
    }

    if(m_cameraThread != nullptr)
    {
        //StopContinuityCollection();
        StopContinous();
    }

    int TakeErrCnt = 0;
    MV_FRAME_OUT stImageInfo = {0};

    m_camera->StartGrabbing();
    //ConvertGrabbing();

    int nRet = MV_OK;

    while(1)
    {
        nRet = m_camera->GetImageBuffer(&stImageInfo, 1000);
        if (nRet == MV_OK)
        {
            qDebug() << "获取一帧图片 成功0";
            //用于保存图片
            //EnterCriticalSection(&m_hSaveImageMux);
            if (NULL == m_pSaveImageBuf || (stImageInfo.stFrameInfo.nFrameLen > m_nSaveImageBufSize))
            {
                if (m_pSaveImageBuf)
                {
                    free(m_pSaveImageBuf);
                    m_pSaveImageBuf = nullptr;
                }

                m_pSaveImageBuf = (char *)malloc(sizeof(char) * stImageInfo.stFrameInfo.nFrameLen);
                if (m_pSaveImageBuf == NULL)
                {
                    // LeaveCriticalSection(&m_hSaveImageMux);
                    return -1;//0;
                }

                m_nSaveImageBufSize = stImageInfo.stFrameInfo.nFrameLen;
            }

            memcpy(m_pSaveImageBuf, stImageInfo.pBufAddr, stImageInfo.stFrameInfo.nFrameLen);
            m_camera->FreeImageBuffer(&stImageInfo);
            break;
        }
        else
        {
            qDebug() << "获取一帧图片 失败";
            TakeErrCnt++;
            if(TakeErrCnt >= 10)
            {
                QString msg = tr("抓取图像失败次数过多。请检查防火墙是否允许软件通过或相机是否断连");
                emit ShowLog(msg);
                m_camera->StopGrabbing();
                return AC_ERR;
            }

            QThread::msleep(100);
            emit ShowLog(tr("抓取图像失败, 即将重试"));
        }
    }

    //Format_Indexed8
    m_image = QImage((uchar*)m_pSaveImageBuf,stImageInfo.stFrameInfo.nWidth,stImageInfo.stFrameInfo.nHeight,QImage::Format_Grayscale8);

    m_camera->StopGrabbing();

    return AC_OK;
}

int Camerar::StartContinous()
{
    if(m_isCameraOpened == false)
    {
        return -1;
    }

    if(m_camera == nullptr)
    {
        return -1;
    }

    if(m_cameraThread == nullptr)
    {
        return -1;
    }

    m_cameraThread->SetCamera(m_camera);
    m_cameraThread->SetRun();
    return AC_OK;
}

int Camerar::StopContinous()
{
    if (m_cameraThread == nullptr) {
        return -1;
    }

    // 设置安全标志，阻止后续信号处理
    m_safeShutdown = true;

    // 停止线程并等待
    m_cameraThread->SetStop();
    WaitCameraThread();

    // 重置安全标志
    m_safeShutdown = false;

    return AC_OK;
}

void Camerar::setMode(int state)
{
    if (m_cameraThread == nullptr)
    {
        emit ShowLog(tr("相机线程未初始化"), log_color_red);
        return;
    }
    qDebug()<<"Camerar::setMode"<<state;   // 直接设置模式，不再停止和重启线程
    emit ShowLog(tr("Camerar::setMode %1").arg(state));
    m_cameraThread->SetMode(state);

    QString modeName = (state == 1) ? "触发模式" : "连续模式";
    emit ShowLog(QString("已切换至: %1").arg(modeName));
}

int Camerar::GetCameraParamInt(param_key key, int &value)
{
    if(m_camera == nullptr)
    {
        return AC_ERR;
    }

    switch (key){
    case Width:
        {
        m_camera->GetIntValue("Width",&m_cfgint);
        value = m_cfgint.nCurValue;
        break;
    }
    case Height:
        {
        m_camera->GetIntValue("Height",&m_cfgint);
        value = m_cfgint.nCurValue;
        break;
    }
    default:
        break;
    }
    return AC_OK;
}

int Camerar::SetCameraParamInt(param_key key, int value)
{
    //待补充该函数
    switch (key)
    {
    default:
        break;
    }
    return AC_OK;
}

int Camerar::GetCameraParamFlt(param_key key, float &value)
{
    if(m_camera == nullptr)
    {
        return AC_ERR;
    }

    switch (key)
    {
    case Gain:
    {
        m_camera->GetFloatValue("Gain",&m_cfgflt);
        value = m_cfgflt.fCurValue;
        break;
    }
    case ExposureTime:
    {
        m_camera->GetFloatValue("ExposureTime",&m_cfgflt);
        value = m_cfgflt.fCurValue;
        break;
    }
    case AcquisitionFrameRate:
    {
        m_camera->GetFloatValue("AcquisitionFrameRate",&m_cfgflt);
        value = m_cfgflt.fCurValue;
        break;
    }
    default:
        break;
    }

    return AC_OK;
}

int Camerar::SetCameraParamFlt(param_key key, float value)
{
    switch (key)
    {
    case Gain:
    {
        m_camera->SetFloatValue("Gain",value);
        break;
    }
    case ExposureTime:
    {
        m_camera->SetFloatValue("ExposureTime",value);;
        break;
    }
    case AcquisitionFrameRate:
    {
        m_camera->SetFloatValue("AcquisitionFrameRate",value);
        break;
    }
    default:
        break;
    }

    return AC_OK;
}

int Camerar::GetCameraParamEnum(param_key key, int &value)
{
    if(m_camera == nullptr)
    {
        return AC_ERR;
    }

    switch(key)
    {
    case TriggerMode:
    {
        m_camera->GetEnumValue("TriggerMode",&m_cfgenum);
        value = m_cfgenum.nCurValue;
        break;
    }
    case TriggerSource:
    {
        m_camera->GetEnumValue("TriggerSource",&m_cfgenum);
        value = m_cfgenum.nCurValue;
        break;
    }
    default:
        break;
    }

    return AC_OK;
}

int Camerar::SetCameraParamEnum(param_key key, int value)
{
    switch (key)
    {
    case TriggerMode:
    {
        m_camera->SetEnumValue("TriggerMode",value);
        break;
    }
    case TriggerSource:
    {
        m_camera->SetEnumValue("TriggerSource",value);
        break;
    }
    default:
        break;
    }
    return AC_OK;
}

int Camerar::GetCameraParamBool(param_key key, bool& value)
{
    if(m_camera == nullptr)
    {
        return AC_ERR;
    }

    switch (key)
    {
    case ReverseX:
    {
        m_camera->GetBoolValue("ReverseX",&m_cfgbool);
        value = m_cfgbool;//这里不太确定
        break;
    }
    case ReverseY:
    {
        m_camera->GetBoolValue("ReverseY",&m_cfgbool);
        value = m_cfgbool;
        break;
    }
    default:
    {
        emit ShowLog("GetCameraParamBool" + tr("未知键值:") + QString("%1").arg(key), log_color_red);
        break;
    }
    }
    return AC_OK;
}

int Camerar::SetCameraParamBool(param_key key, bool value)
{
    switch (key)
    {
    case ReverseX:
    {
        m_camera->SetBoolValue("ReverseX",value);
        break;
    }
    case ReverseY:
    {
        m_camera->SetBoolValue("ReverseY",value);
        break;
    }
    default:
        break;
    }
    return AC_OK;
}

int Camerar::SaveImg(const QString& filePath)
{
    emit ShowLog(tr("保存图像操作"));
    if (!m_isCameraOpened)
    {
        emit ShowLog(tr("尚未打开相机，无法保存图像"));
        return AC_ERR;
    }

    if (m_camera == nullptr)
    {
        emit ShowLog(tr("空相机指针"), log_color_red);
        return AC_ERR;
    }

    // 确保已成功抓取到图像
    if (m_image.isNull())
    {
        emit ShowLog(tr("没有抓取到有效的图像，无法保存"));
        return AC_ERR;
    }

    // 使用 QImage 的 save() 方法将图像保存到指定路径
    if (m_image.save(filePath + "/picture.bmp"))
    {
        emit ShowLog(tr("图像保存成功：") + filePath);
        return AC_OK;  // 保存成功
    }
    else
    {
        emit ShowLog(tr("图像保存失败：") + filePath, log_color_red);
        return AC_ERR;  // 保存失败
    }
}

QImage* Camerar::GetImg()
{
    return &m_image;
}

int Camerar::ConvertGrabbing()
{
    if(m_bIsGrabbing)
    {
        m_camera->StopGrabbing();
        m_bIsGrabbing = is_not_grabbing;
    }
    else
    {
        m_camera->StartGrabbing();
        m_bIsGrabbing = is_grabbing;
    }

    return m_bIsGrabbing;
}

bool Camerar::isCameraThreadInit()
{
    if(m_cameraThread == nullptr)
    {
        return false;
    }
    return true;
}

bool Camerar::IsThreadRunning()
{
    if(m_cameraThread == nullptr)
    {
        emit ShowLog(tr("相机线程为空"), log_color_red);
        return false;
    }

    return m_cameraThread->isRunning();
}

int Camerar::InitCameraThread()
{
    if(m_cameraThread != nullptr)
    {
        emit ShowLog(tr("相机线程已经初始化"));
        return AC_OK;
    }

    m_cameraThread = new CameraThread();
    if(m_cameraThread == nullptr)
    {
        emit ShowLog(tr("相机线程初始化失败"), log_color_red);
        return AC_ERR;
    }
    connect(m_cameraThread, &CameraThread::GetContinusImg, this, &Camerar::GetContinousImg);
    connect(m_cameraThread, &CameraThread::ShowLog, this, &Camerar::RecvShowLog, Qt::QueuedConnection);
    connect(m_cameraThread, &CameraThread::ThreadImage, this, &Camerar::SetImage);
    m_cameraThread->SetImgPtr(&m_image);
    return AC_OK;
}


void Camerar::DestructCameraThread()
{
    if (m_cameraThread == nullptr) {
        return;
    }

    // 设置安全标志
    m_safeShutdown = true;

    if (m_cameraThread->isRunning()) {
        m_cameraThread->SetStop();
        WaitCameraThread();
    }

    disconnect(m_cameraThread, &CameraThread::GetContinusImg, this, &Camerar::GetContinousImg);
    disconnect(m_cameraThread, &CameraThread::ShowLog, this, &Camerar::RecvShowLog);
    disconnect(m_cameraThread, &CameraThread::ThreadImage, this, &Camerar::SetImage);

    delete m_cameraThread;
    m_cameraThread = nullptr;

    // 重置安全标志
    m_safeShutdown = false;
}

void Camerar::WaitCameraThread()
{
    if(m_cameraThread == nullptr)
    {
        return;
    }

    m_cameraThread->wait();
    m_cameraThread->UnsetCamera();
}

void Camerar::GetContinousImg(QImage *img)
{
    if (m_safeShutdown || img == nullptr) {
        return;
    }

    m_image = *img;
    emit SendContinousImg();
}

void Camerar::RecvShowLog(QString msg, Log_color color)
{
    emit ShowLog(msg, color);
}

// 在 SetImage 函数开头添加安全检测
void Camerar::SetImage(QImage* img)
{
    if (m_safeShutdown || img == nullptr) {
        return;
    }

    m_image = *img;
    emit CamerarImage();
}

