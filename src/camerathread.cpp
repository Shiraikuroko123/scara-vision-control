#include "camerathread.h"
#include <QDebug>

CameraThread::CameraThread()
{

}
CameraThread::~CameraThread()
{
    SetStop();
    if (this->isRunning()) {
        this->wait(); // 等待线程结束
    }

    m_camera = nullptr;

    if(m_pSaveImageBuf != NULL)
    {
        free(m_pSaveImageBuf);
        m_pSaveImageBuf = NULL;
    }
}
void CameraThread::run()  // start  // join
{
    if (m_camera == nullptr) {
        qDebug() << "CameraThread: Camera is null, exiting";
        return;
    }

    int TakeErrCnt = 0;
    MV_FRAME_OUT stImageInfo = {0};
    MVCC_FLOATVALUE stFloatValue = {0};

    // 获取帧率信息
    int nRet = m_camera->GetFloatValue("ResultingFrameRate", &stFloatValue);
    if (nRet != MV_OK) {
        emit ShowLog(QString("Failed to get frame rate: %1").arg(nRet));
        stFloatValue.fCurValue = 30.0; // 默认30fps
    }

    // 计算采集周期（毫秒）
    int cycle = (stFloatValue.fCurValue > 0.1) ?
                    static_cast<int>(1000 / stFloatValue.fCurValue) + 20 :
                    50; // 默认50ms (20fps)

    // 开始采集
    nRet = m_camera->StartGrabbing();
    if (MV_OK != nRet)
    {
        m_runFlag = false;
        emit ShowLog(QString("Start grabbing failed: %1").arg(nRet));
        return;
    }

    emit ShowLog(QString("Camera thread started, cycle: %1ms").arg(cycle));

    // 主采集循环
    while (m_runFlag) {
        // 获取图像缓冲区
        nRet = m_camera->GetImageBuffer(&stImageInfo, 1000);

        // 检查是否要求停止
        if (!m_runFlag) {
            if (nRet == MV_OK) {
                m_camera->FreeImageBuffer(&stImageInfo);
            }
            break;
        }

        if (nRet == MV_OK) {
            // 检查是否需要重新分配缓冲区
            if (NULL == m_pSaveImageBuf ||
                stImageInfo.stFrameInfo.nFrameLen > m_nSaveImageBufSize)
            {
                if (m_pSaveImageBuf) {
                    free(m_pSaveImageBuf);
                    m_pSaveImageBuf = nullptr;
                }

                m_pSaveImageBuf = (char *)malloc(
                    sizeof(char) * stImageInfo.stFrameInfo.nFrameLen);

                if (m_pSaveImageBuf == NULL) {
                    emit ShowLog("Failed to allocate image buffer");
                    m_camera->FreeImageBuffer(&stImageInfo);
                    continue;
                }

                m_nSaveImageBufSize = stImageInfo.stFrameInfo.nFrameLen;
            }

            // 复制图像数据
            memcpy(m_pSaveImageBuf, stImageInfo.pBufAddr,
                   stImageInfo.stFrameInfo.nFrameLen);

            // 再次检查是否要求停止
            if (!m_runFlag) {
                m_camera->FreeImageBuffer(&stImageInfo);
                break;
            }

            // 创建QImage对象
            if (m_image)
            {
                *m_image = QImage(
                    reinterpret_cast<uchar*>(m_pSaveImageBuf),
                    stImageInfo.stFrameInfo.nWidth,
                    stImageInfo.stFrameInfo.nHeight,
                    QImage::Format_Grayscale8
                    );
            }

            // 再次检查是否要求停止
            if (!m_runFlag)
            {
                m_camera->FreeImageBuffer(&stImageInfo);
                break;
            }

            // 根据模式发送信号
            if (m_Mode == 1) { // 触发模式
                // qDebug()<<"111";
                if (m_image) {
                    emit ThreadImage(m_image);
                }
            } else { // 连续模式
                // qDebug()<<"222";
                if (m_image) {
                    emit GetContinusImg(m_image);
                }
            }

            // 释放图像缓冲区
            m_camera->FreeImageBuffer(&stImageInfo);
        } else
        {
            // 错误处理
            TakeErrCnt++;
            if (TakeErrCnt >= 3) {
                TakeErrCnt = 0;
                if (m_Mode == 2)
                {
                    QString msg = tr("连续抓取图像失败次数过多，错误码: %1")
                                      .arg(nRet);
                    emit ShowLog(msg);
                }
            }
            continue;
        }

        // 按计算周期休眠
        if (m_runFlag) {
            QThread::msleep(cycle);
        }
    }

    // 停止采集
    nRet = m_camera->StopGrabbing();
    if (nRet != MV_OK) {
        emit ShowLog(QString("Stop grabbing failed: %1").arg(nRet));
    }

    emit ShowLog("Camera thread stopped");
}
void CameraThread::SetRun()
{
    m_runFlag = true;

    if (!this->isRunning())
    {
        this->start();
    }
}

void CameraThread::SetMode(int state)
{
    m_Mode = state;
    qDebug()<<"CameraThread::setMode"<<state;
}

void CameraThread::SetStop()
{
    m_runFlag = false;
}

void CameraThread::SetCamera(CMvCamera * camera)
{
    m_camera = camera;
}

void CameraThread::UnsetCamera()
{
    m_camera = nullptr;
}

void CameraThread::SetImgPtr(QImage *img)
{
    m_image = img;
}
