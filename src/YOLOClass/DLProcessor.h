#ifndef DLPROCESSOR_H
#define DLPROCESSOR_H

#include <QObject>
#include <opencv2/opencv.hpp>
#include <opencv2/dnn.hpp>
#include <string>
#include <vector>
#include <memory>
#include "DataProcessor.h"

// 注意：不要在头文件中使用 "using namespace" 以避免与 Windows SDK 的符号冲突
// (ACCESS_MASK, byte 等)

/**
 * @brief 二分类结果结构体
 */
struct ClassificationResult 
{
    int classId;            // 分类ID (0或1)
    float confidence;       // 置信度
    std::string className;  // 类别名称
    bool isValid;           // 结果是否有效
    
    ClassificationResult() : classId(-1), confidence(0.0f), className("unknown"), isValid(false) {}
};

/**
 * @brief 检测结果结构体（支持YOLO）
 */
struct DetectionResult
{
    int classId;            // 类别ID
    float confidence;       // 置信度
    std::string className;  // 类别名称
    cv::Rect boundingBox;   // 边界框
    cv::Mat mask;           // 分割掩码（用于实例分割）
    
    DetectionResult() : classId(-1), confidence(0.0f), className("unknown"), boundingBox() {}
};

class DLProcessor : public QObject
{
    Q_OBJECT

public:
    explicit DLProcessor(QObject *parent = nullptr);
    ~DLProcessor();

    // 初始化深度学习模型
    bool InitModel(const std::string& modelPath, const std::string& configPath = "");
    
    // 设置模型参数
    void SetModelParams(float confThreshold = 0.5f, float nmsThreshold = 0.4f);
    
    // 设置类别标签
    void SetClassLabels(const std::vector<std::string>& labels);
    bool LoadClassLabels(const std::string& labelPath);
    
    // 处理单张图像 - 二分类
    bool ClassifyImage(const cv::Mat& frame, ClassificationResult& result);
    
    // 批量处理图像
    bool ClassifyBatch(const std::vector<cv::Mat>& frames, std::vector<ClassificationResult>& results);
    
    // 处理单张图像 (兼容原接口) 
    bool ProcessFrame(const cv::Mat& frame, cv::Mat& output);
    
    // 获取模型信息
    cv::Size GetInputSize() const { return inputSize_; }
    std::vector<std::string> GetClassLabels() const { return classLabels_; }
    bool IsModelLoaded() const { return isModelLoaded_; }
    
    // 设置输入尺寸
    void SetInputSize(const cv::Size& size);

    // 设置预处理参数
    void SetPreprocessParams(const cv::Scalar& mean, const cv::Scalar& std, double scaleFactor, bool swapRB);
    
    // 获取模型参数
    float GetConfidenceThreshold() const;
    float GetNMSThreshold() const;
    
    // GPU支持
    void EnableGPU(bool enable);
    
    // 模型量化优化
    bool QuantizeModel(const std::string& quantizationType = "INT8", const std::vector<cv::Mat>& calibrationImages = {});
    bool IsModelQuantized() const { return isQuantized_; }
    std::string GetQuantizationType() const { return quantizationType_; }
    
    // 重置参数
    void ResetToDefaults();
    
    // 获取模型信息
    std::string GetModelInfo() const;
    
    // 保存类别标签
    bool SaveClassLabels(const std::string& labelPath) const;
    
    // 清除模型
    void ClearModel();
    
    // 模型预热
    bool WarmUp();

signals:
    /**
     * @brief 分类完成信号
     * @param result 分类结果
     */
    void classificationComplete(const ClassificationResult& result);
    
    /**
     * @brief 图像处理完成信号（用于检测和分割）
     * @param resultImage 处理后的图像
     */
    void processingComplete(const cv::Mat& resultImage);
    
    /**
     * @brief 批量处理完成信号
     * @param results 批量处理结果列表
     */
    void batchProcessingComplete(const std::vector<ClassificationResult>& results);
    
    /**
     * @brief 错误发生信号
     * @param error 错误信息
     */
    void errorOccurred(const QString& error);

private:
    // OpenCV DNN模块相关
    cv::dnn::Net net_;
    float confThreshold_;
    float nmsThreshold_;
    bool isModelLoaded_;
    bool isQuantized_;              // 模型是否已量化
    std::string quantizationType_;  // 量化类型 (INT8, UINT8, FP16等)
    
    // 数据处理相关
    std::unique_ptr<DataProcessor> dataProcessor_;  // 数据处理器实例
    
    // 二分类相关参数
    cv::Size inputSize_;                    // 输入图像尺寸
    cv::Scalar meanValues_;                 // 均值
    cv::Scalar stdValues_;                  // 标准差
    float scaleFactor_;                     // 缩放因子
    std::vector<std::string> classLabels_;  // 类别标签
    bool swapRB_;                           // 是否交换R和B通道
    
    // 预处理方法
    cv::Mat PreProcess(const cv::Mat& frame);
    
    // 后处理方法 - 二分类
    ClassificationResult PostProcessClassification(const std::vector<cv::Mat>& outs);
    
    // 后处理方法 (兼容原接口) 
    void PostProcess(cv::Mat& frame, const std::vector<cv::Mat>& outs);
    
    // 辅助方法
    void InitDefaultParams();
    bool ValidateInput(const cv::Mat& frame);
};

#endif // DLPROCESSOR_H
