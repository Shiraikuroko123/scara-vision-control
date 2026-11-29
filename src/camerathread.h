#ifndef CAMERATHREAD_H
#define CAMERATHREAD_H

#include <QThread>
#include <QImage>
#include <QMutex>
#include "public_macro.h"
#include "MvCamera.h"

class CameraThread : public QThread
{
    Q_OBJECT
public:
    explicit CameraThread();
    ~CameraThread();
    void run();
    bool m_runFlag = false;
    int m_Mode = 0;
    void SetRun();
    void SetMode(int state);
    void SetStop();

    void SetCamera(CMvCamera*);
    void UnsetCamera();
    void SetImgPtr(QImage* img);

private:
    CMvCamera* m_camera = nullptr;
    char* m_pSaveImageBuf = NULL;
    int m_nSaveImageBufSize = 0;
    QImage* m_image = nullptr;  //外传指针，不进行销毁

signals:
    void GetContinusImg(QImage* img);
    void ShowLog(QString msg, Log_color color = log_color_black);
    void ThreadImage(QImage* img); // 定义一个信号，用于传递图像数据(回调)
};

#endif // CAMERATHREAD_H
