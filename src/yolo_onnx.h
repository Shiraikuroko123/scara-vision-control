#ifndef YOLO_ONNX_H
#define YOLO_ONNX_H

#include <opencv2/opencv.hpp>
#include <onnxruntime_cxx_api.h>
#include <memory>
#include <vector>
#include <string>
#include <cmath>

struct Detection {
    cv::Rect bbox;
    float conf;
    int class_id;
    std::string label;
};

class YOLO_ONNX {
public:
    YOLO_ONNX(const std::string& model_path);
    ~YOLO_ONNX();

    bool initialize();
    cv::Mat preprocess(const cv::Mat& image);
    std::vector<Detection> predict(const cv::Mat& image,
                                   float conf_threshold = 0.5f,
                                   float iou_threshold = 0.45f);

    // Getters
    int getInputWidth() const { return input_width_; }
    int getInputHeight() const { return input_height_; }
    int getNumClasses() const { return num_classes_; }

    // Utility functions
    void drawDetections(cv::Mat& image, const std::vector<Detection>& detections);

private:
    std::vector<Detection> postprocess(const std::vector<float>& output,
                                       float conf_threshold, float iou_threshold,
                                       int original_width, int original_height);
    std::vector<Detection> nms(const std::vector<Detection>& detections,
                               float iou_threshold);

private:
    std::string model_path_;
    Ort::Env env_;
    Ort::SessionOptions session_options_;
    std::unique_ptr<Ort::Session> session_;

    int input_width_;
    int input_height_;
    int num_classes_;

    // letterbox参数，用于预处理和后处理之间的坐标转换
    double letterbox_scale_;   // 缩放比例
    double letterbox_dw_;      // 宽度方向的填充（半填充）
    double letterbox_dh_;      // 高度方向的填充（半填充）

    // 数据集类别名称 - 与class_labels.txt一致
    std::vector<std::string> class_names_ = {
        "module1", "module2", "module3", "module4", "defect1", "defect2"
    };
};

#endif // YOLO_ONNX_H
