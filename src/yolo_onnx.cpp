#include "yolo_onnx.h"
#include <iostream>
#include <algorithm>
#include <numeric>
#include <chrono>
#include <QDebug>
#include <cstring>

#ifdef _WIN32
#include <Windows.h>
#else
#include <sys/stat.h>
#endif

YOLO_ONNX::YOLO_ONNX(const std::string& model_path)
    : model_path_(model_path),
    env_(ORT_LOGGING_LEVEL_WARNING, "YOLO_ONNX"),
    input_width_(640), input_height_(640), num_classes_(6),  // 初始化为6个类别
    letterbox_scale_(1.0), letterbox_dw_(0.0), letterbox_dh_(0.0) {

    // 设置会话选项
    session_options_.SetIntraOpNumThreads(1);
    session_options_.SetInterOpNumThreads(1);
    session_options_.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_EXTENDED);
    session_options_.SetExecutionMode(ExecutionMode::ORT_SEQUENTIAL);

    // 启用内存模式优化
    session_options_.EnableMemPattern();
}

YOLO_ONNX::~YOLO_ONNX() {
    // 清理资源
    session_.reset();
}

bool YOLO_ONNX::initialize() {
    try {
        // 检查模型文件是否存在
#ifdef _WIN32
        DWORD attributes = GetFileAttributesA(model_path_.c_str());
        if (attributes == INVALID_FILE_ATTRIBUTES) {
            std::cerr << "Error: 模型路径不存在: " << model_path_ << std::endl;
            qDebug()<<"模型路径不存在";
            return false;
        }
        std::wstring wmodel_path(model_path_.begin(), model_path_.end());
        session_ = std::make_unique<Ort::Session>(env_, wmodel_path.c_str(), session_options_);
#else
        struct stat buffer;
        if (stat(model_path_.c_str(), &buffer) != 0) {
            std::cerr << "Error: Model file does not exist at path: " << model_path_ << std::endl;
            return false;
        }
        session_ = std::make_unique<Ort::Session>(env_, model_path_.c_str(), session_options_);
#endif

        // 获取输入信息
        Ort::AllocatorWithDefaultOptions allocator;

        // 输入信息
        size_t num_input_nodes = session_->GetInputCount();
        if (num_input_nodes != 1) {
            std::cerr << "Error: 期望只有一个输入量，实际有 " << num_input_nodes << std::endl;
            return false;
        }

        auto input_shape = session_->GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
        if (input_shape.size() != 4) {
            std::cerr << "Error: 期望四维输入张量" << std::endl;
            return false;
        }

        // 获取输入尺寸
        input_height_ = static_cast<int>(input_shape[2]);
        input_width_ = static_cast<int>(input_shape[3]);

        // 获取输出信息
        size_t num_output_nodes = session_->GetOutputCount();
        std::cout << "Number of outputs: " << num_output_nodes << std::endl;

        // 根据输出形状推断类别数
        for (size_t i = 0; i < num_output_nodes; ++i) {
            auto output_shape = session_->GetOutputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape();
            std::cout << "Output " << i << " shape: [";
            for (size_t j = 0; j < output_shape.size(); ++j) {
                std::cout << output_shape[j];
                if (j < output_shape.size() - 1) std::cout << ", ";
            }
            std::cout << "]" << std::endl;

            // 对于YOLO输出，形状应该是 [1, 10, 8400] 或类似格式
            // 其中10 = 4坐标 + 6类别（根据class_labels.txt）
            if (output_shape.size() == 3 && output_shape[1] > 4) {
                num_classes_ = static_cast<int>(output_shape[1] - 4);
                std::cout << "推断类别数: " << num_classes_ << std::endl;
            }
        }

        std::cout << "Model loaded successfully!" << std::endl;
        std::cout << "Input shape: [" << input_shape[0] << ", " << input_shape[1]
                  << ", " << input_height_ << ", " << input_width_ << "]" << std::endl;
        std::cout << "Input size: " << input_width_ << "x" << input_height_ << std::endl;
        std::cout << "Number of classes: " << num_classes_ << std::endl;

        return true;

    }
    catch (const Ort::Exception& e)
    {
        std::cerr << "Error：模型加载： " << e.what() << std::endl;
        return false;
    }
    catch (const std::exception& e)
    {
        std::cerr << "Error: " << e.what() << std::endl;
        return false;
    }
}

cv::Mat YOLO_ONNX::preprocess(const cv::Mat& image) {
    cv::Mat resized;

    int orig_w = image.cols;
    int orig_h = image.rows;
    int target_w = input_width_;
    int target_h = input_height_;

    // 计算缩放比例（保持宽高比）
    double r = (std::min)((double)target_w / orig_w, (double)target_h / orig_h);

    // 计算新的尺寸
    int new_w = (int)round(orig_w * r);
    int new_h = (int)round(orig_h * r);

    // 计算填充
    int dw = target_w - new_w;
    int dh = target_h - new_h;

    // 将填充分为两部分
    int top = int(round(dh / 2.0));
    int bottom = dh - top;
    int left = int(round(dw / 2.0));
    int right = dw - left;

    // 保存letterbox参数用于后处理
    letterbox_scale_ = r;
    letterbox_dw_ = dw / 2.0;  // 半填充作为浮点数
    letterbox_dh_ = dh / 2.0;

    std::cout << "Preprocess - orig: " << orig_w << "x" << orig_h
              << ", new: " << new_w << "x" << new_h
              << ", letterbox_scale: " << letterbox_scale_
              << ", dw: " << letterbox_dw_ << ", dh: " << letterbox_dh_ << std::endl;

    // 调整大小
    if (orig_w != new_w || orig_h != new_h) {
        cv::resize(image, resized, cv::Size(new_w, new_h), 0, 0, cv::INTER_LINEAR);
    } else {
        resized = image.clone();
    }

    // 创建填充后的图像（用114填充）
    cv::Mat padded;
    cv::copyMakeBorder(resized, padded, top, bottom, left, right,
                       cv::BORDER_CONSTANT, cv::Scalar(114, 114, 114));

    // BGR转RGB
    cv::Mat rgb;
    cv::cvtColor(padded, rgb, cv::COLOR_BGR2RGB);

    // 归一化到[0,1]并转换为浮点
    rgb.convertTo(rgb, CV_32F, 1.0 / 255.0);

    // HWC转CHW
    std::vector<cv::Mat> channels(3);
    cv::split(rgb, channels);

    // 创建平面数组
    cv::Mat flat = cv::Mat::zeros(1, target_w * target_h * 3, CV_32FC1);

    // 按CHW格式复制数据
    for (int c = 0; c < 3; ++c) {
        memcpy(flat.ptr<float>(0) + c * target_w * target_h,
               channels[c].data,
               target_w * target_h * sizeof(float));
    }

    return flat;
}

std::vector<Detection> YOLO_ONNX::predict(const cv::Mat& image,
                                          float conf_threshold,
                                          float iou_threshold) {
    std::vector<Detection> detections;

    try {
        // 记录原始图像尺寸
        int original_height = image.rows;
        int original_width = image.cols;

        // 1. 预处理图像
        cv::Mat preprocessed = preprocess(image);

        // 2. 准备输入张量
        std::vector<int64_t> input_shape = {1, 3, input_height_, input_width_};
        size_t input_tensor_size = 3 * input_height_ * input_width_;

        Ort::MemoryInfo memory_info = Ort::MemoryInfo::CreateCpu(
            OrtArenaAllocator, OrtMemTypeDefault);

        Ort::Value input_tensor = Ort::Value::CreateTensor<float>(
            memory_info,
            preprocessed.ptr<float>(),
            input_tensor_size,
            input_shape.data(),
            input_shape.size()
            );

        // 3. 获取输入输出名称
        auto input_names = session_->GetInputNames();
        auto output_names = session_->GetOutputNames();

        // 准备名称指针数组
        std::vector<const char*> input_name_ptrs;
        std::vector<const char*> output_name_ptrs;

        for (size_t i = 0; i < input_names.size(); ++i) {
            input_name_ptrs.push_back(input_names[i].c_str());
        }

        for (size_t i = 0; i < output_names.size(); ++i) {
            output_name_ptrs.push_back(output_names[i].c_str());
        }

        // 4. 运行推理（只使用第一个输出，形状为[1,10,8400]）
        auto output_tensors = session_->Run(
            Ort::RunOptions{nullptr},
            input_name_ptrs.data(),
            &input_tensor,
            1,
            output_name_ptrs.data(),
            1  // 只获取第一个输出
            );

        // 5. 获取输出数据
        float* output_data = output_tensors[0].GetTensorMutableData<float>();
        auto output_info = output_tensors[0].GetTensorTypeAndShapeInfo();
        auto output_shape = output_info.GetShape();

        // 计算输出元素总数
        size_t total_elements = 1;
        for (auto dim : output_shape) {
            total_elements *= dim;
        }

        std::vector<float> output_vector(total_elements);
        memcpy(output_vector.data(), output_data, total_elements * sizeof(float));

        // 6. 后处理
        // 注意：这里的conf_threshold是百分比值（如50.0表示50%）
        detections = postprocess(output_vector, conf_threshold, iou_threshold,
                                 original_width, original_height);

    } catch (const std::exception& e) {
        std::cerr << "预测错误: " << e.what() << std::endl;
    }

    return detections;
}

#if 1   //除了defect1置信度50%不准确，其余目标无漏检无错检
std::vector<Detection> YOLO_ONNX::postprocess(const std::vector<float>& output,
                                              float conf_threshold, float iou_threshold,
                                              int original_width, int original_height) {
    std::vector<Detection> detections;

    if (output.empty()) {
        return detections;
    }

    // 将百分比阈值转换为0-1之间的概率阈值
    // float prob_threshold = conf_threshold / 100.0f;
    float prob_threshold = conf_threshold;  //现在传入的conf_threshold不是百分比是0-1

    std::cout << "后处理 - 原始图像尺寸: " << original_width << "x" << original_height << std::endl;
    std::cout << "置信度阈值 (概率): " << prob_threshold
              << ", 对应百分比: " << prob_threshold * 100.0f << "%" << std::endl;

    // 类别特定阈值（对defect1使用更高的阈值）
    // float class_specific_thresholds[] = {
    //     prob_threshold,           // module1
    //     prob_threshold,           // module2
    //     prob_threshold,           // module3
    //     prob_threshold,           // module4
    //     prob_threshold * 1.5f,    // defect1: 1.5倍阈值（更严格）
    //     prob_threshold            // defect2
    // };

    // 模型输出形状为 [1, 10, 8400]
    int num_boxes = 8400;  // 锚框数量
    int num_attributes = 10;  // 每个框的属性数 (4坐标 + 6类别)

    // 验证输出大小
    if (output.size() != (size_t)(num_attributes * num_boxes)) {
        std::cout << "警告: 输出大小不匹配。期望: "
                  << num_attributes * num_boxes << ", 实际: " << output.size() << std::endl;
        num_boxes = static_cast<int>(output.size()) / num_attributes;
        std::cout << "重新计算的锚框数: " << num_boxes << std::endl;
    }

    std::cout << "后处理 - 原始图像尺寸: " << original_width << "x" << original_height << std::endl;
    std::cout << "每个锚框属性数: " << num_attributes << std::endl;
    std::cout << "锚框数量: " << num_boxes << std::endl;
    std::cout << "置信度阈值 (百分比): " << conf_threshold
              << "%, 概率阈值: " << prob_threshold << std::endl;

    // 调试：打印几个锚框的原始数据
    std::cout << "前3个锚框的原始数据:" << std::endl;
    for (int i = 0; i < (std::min)(3, num_boxes); ++i) {
        std::cout << "锚框 " << i << ": ";
        std::cout << "cx=" << output[0 * num_boxes + i] << ", ";
        std::cout << "cy=" << output[1 * num_boxes + i] << ", ";
        std::cout << "w=" << output[2 * num_boxes + i] << ", ";
        std::cout << "h=" << output[3 * num_boxes + i] << ", ";
        std::cout << "cls_scores=[";
        for (int c = 0; c < (std::min)(3, num_classes_); ++c) {
            std::cout << output[(4 + c) * num_boxes + i];
            if (c < (std::min)(2, num_classes_ - 1)) std::cout << ", ";
        }
        std::cout << "]" << std::endl;
    }

    std::vector<Detection> all_detections;

    for (int i = 0; i < num_boxes; ++i) {
        // 重要：输出数据是按属性存储的！
        // 对于第i个框，第j个属性的索引是：j * num_boxes + i

        // 提取坐标（cx, cy, w, h 格式）
        // 根据日志，这些值看起来是相对于640x640的像素坐标
        float cx = output[0 * num_boxes + i];
        float cy = output[1 * num_boxes + i];
        float w = output[2 * num_boxes + i];
        float h = output[3 * num_boxes + i];

        // 提取类别分数并找到最大值
        float max_cls_score = -FLT_MAX;
        int class_id = -1;

        // 根据YOLOProcessorORT的代码，它直接使用原始分数，不应用sigmoid
        // 但会将分数乘以100进行比较
        for (int c = 0; c < num_classes_; ++c) {
            float raw_score = output[(4 + c) * num_boxes + i];
            if (raw_score > max_cls_score) {
                max_cls_score = raw_score;
                class_id = c;
            }
        }

        // 使用类别特定阈值
        // float class_threshold = (class_id >= 0 && class_id < num_classes_) ?
        //                             class_specific_thresholds[class_id] : conf_threshold_prob;

        // 重要：检查坐标值是否合理
        // 如果cx, cy, w, h值很大（超过640），那么它们可能是未经sigmoid激活的原始偏移量
        // 但根据YOLOProcessorORT的代码，它直接使用这些值作为归一化坐标

        // 尝试将坐标值归一化（除以640）
        float cx_norm = cx / input_width_;
        float cy_norm = cy / input_height_;
        float w_norm = w / input_width_;
        float h_norm = h / input_height_;

        // 检查归一化后的值是否在合理范围内（0-1之间）
        if (cx_norm < 0 || cx_norm > 1 || cy_norm < 0 || cy_norm > 1 ||
            w_norm < 0 || w_norm > 1 || h_norm < 0 || h_norm > 1) {
            // 如果不在合理范围，可能坐标已经是归一化的，只是值很大？
            // 或者需要应用sigmoid激活
            // 尝试应用sigmoid看看
            cx_norm = 1.0f / (1.0f + expf(-cx));
            cy_norm = 1.0f / (1.0f + expf(-cy));
            w_norm = 1.0f / (1.0f + expf(-w));
            h_norm = 1.0f / (1.0f + expf(-h));

            // 同样对类别分数应用sigmoid
            max_cls_score = 1.0f / (1.0f + expf(-max_cls_score));
        }

        // 计算置信度（百分比）
        float confidence = max_cls_score * 100.0f;

        // 应用置信度阈值过滤
        if (confidence >= conf_threshold && class_id >= 0) {
            // 将归一化坐标转换为像素坐标
            float cx_pix = cx_norm * input_width_;
            float cy_pix = cy_norm * input_height_;
            float w_pix = w_norm * input_width_;
            float h_pix = h_norm * input_height_;

            // 使用letterbox参数映射回原始图像
            // 注意：letterbox_dw_和letterbox_dh_是半填充
            float real_cx = (cx_pix - letterbox_dw_) / letterbox_scale_;
            float real_cy = (cy_pix - letterbox_dh_) / letterbox_scale_;
            float real_w = w_pix / letterbox_scale_;
            float real_h = h_pix / letterbox_scale_;

            // 计算边界框
            float x1 = real_cx - real_w / 2.0f;
            float y1 = real_cy - real_h / 2.0f;
            float x2 = real_cx + real_w / 2.0f;
            float y2 = real_cy + real_h / 2.0f;

            // 确保坐标在图像范围内
            x1 = (std::max)(0.0f, (std::min)(x1, static_cast<float>(original_width - 1)));
            y1 = (std::max)(0.0f, (std::min)(y1, static_cast<float>(original_height - 1)));
            x2 = (std::max)(0.0f, (std::min)(x2, static_cast<float>(original_width - 1)));
            y2 = (std::max)(0.0f, (std::min)(y2, static_cast<float>(original_height - 1)));

            float box_width = x2 - x1;
            float box_height = y2 - y1;

            // 过滤无效框
            if (box_width > 1.0f && box_height > 1.0f) {
                Detection det;
                det.bbox = cv::Rect(
                    static_cast<int>(x1),
                    static_cast<int>(y1),
                    static_cast<int>(box_width),
                    static_cast<int>(box_height)
                    );
                det.conf = max_cls_score;  // 存储0-1之间的概率值
                det.class_id = class_id;
                det.label = (class_id < static_cast<int>(class_names_.size()))
                                ? class_names_[class_id]
                                : "class_" + std::to_string(class_id);

                all_detections.push_back(det);

                // 调试输出
                if (all_detections.size() <= 5) {
                    std::cout << "候选框 " << all_detections.size() << ": ";
                    std::cout << "class=" << det.label << ", ";
                    std::cout << "conf=" << confidence << "%, ";
                    std::cout << "bbox=[" << (int)x1 << "," << (int)y1 << ","
                              << (int)box_width << "," << (int)box_height << "]" << std::endl;
                }
            }
        }
    }

    std::cout << "NMS前检测数: " << all_detections.size() << std::endl;

    // 应用NMS
    if (!all_detections.empty()) {
        std::vector<cv::Rect> boxes;
        std::vector<float> scores;

        for (const auto& det : all_detections) {
            boxes.push_back(det.bbox);
            scores.push_back(det.conf);  // 概率值(0-1)
        }

        std::vector<int> indices;
        // 使用概率阈值
        cv::dnn::NMSBoxes(boxes, scores, prob_threshold, iou_threshold, indices);

        for (int idx : indices) {
            detections.push_back(all_detections[idx]);
        }
    }

    std::cout << "NMS后检测数: " << detections.size() << std::endl;

    return detections;
}
#else
std::vector<Detection> YOLO_ONNX::postprocess(const std::vector<float>& output,
                                              float conf_threshold, float iou_threshold,
                                              int original_width, int original_height) {
    std::vector<Detection> detections;

    if (output.empty()) {
        return detections;
    }

    // 现在传入的conf_threshold是0-1的概率值
    float prob_threshold = conf_threshold;

    std::cout << "后处理 - 原始图像尺寸: " << original_width << "x" << original_height << std::endl;
    std::cout << "置信度阈值 (概率): " << prob_threshold
              << ", 对应百分比: " << prob_threshold * 100.0f << "%" << std::endl;

    // 模型输出形状为 [1, 10, 8400]
    int num_boxes = 8400;  // 锚框数量
    int num_attributes = 10;  // 每个框的属性数 (4坐标 + 6类别)

    // 验证输出大小
    if (output.size() != (size_t)(num_attributes * num_boxes)) {
        std::cout << "警告: 输出大小不匹配。期望: "
                  << num_attributes * num_boxes << ", 实际: " << output.size() << std::endl;
        num_boxes = static_cast<int>(output.size()) / num_attributes;
        std::cout << "重新计算的锚框数: " << num_boxes << std::endl;
    }

    // 调试：打印几个锚框的原始数据
    std::cout << "前3个锚框的原始数据:" << std::endl;
    for (int i = 0; i < (std::min)(3, num_boxes); ++i) {
        std::cout << "锚框 " << i << ": ";
        std::cout << "cx=" << output[0 * num_boxes + i] << ", ";
        std::cout << "cy=" << output[1 * num_boxes + i] << ", ";
        std::cout << "w=" << output[2 * num_boxes + i] << ", ";
        std::cout << "h=" << output[3 * num_boxes + i] << ", ";
        std::cout << "cls_scores=[";
        for (int c = 0; c < (std::min)(3, num_classes_); ++c) {
            std::cout << output[(4 + c) * num_boxes + i];
            if (c < (std::min)(2, num_classes_ - 1)) std::cout << ", ";
        }
        std::cout << "]" << std::endl;
    }

    std::vector<Detection> all_detections;
    int candidate_count = 0;

    for (int i = 0; i < num_boxes; ++i) {
        // 重要：输出数据是按属性存储的！
        // 对于第i个框，第j个属性的索引是：j * num_boxes + i

        // 提取坐标（cx, cy, w, h 格式）
        float cx = output[0 * num_boxes + i];
        float cy = output[1 * num_boxes + i];
        float w = output[2 * num_boxes + i];
        float h = output[3 * num_boxes + i];

        // 提取类别分数并找到最大值
        float max_cls_score = -FLT_MAX;
        int class_id = -1;

        // 直接使用原始分数，不应用sigmoid
        for (int c = 0; c < num_classes_; ++c) {
            float raw_score = output[(4 + c) * num_boxes + i];
            if (raw_score > max_cls_score) {
                max_cls_score = raw_score;
                class_id = c;
            }
        }

        // 检查坐标值是否合理
        // 如果cx, cy, w, h值很大（超过640），那么它们可能是未经处理的原始值
        // 我们需要应用sigmoid来得到归一化的坐标
        float cx_norm, cy_norm, w_norm, h_norm;

        // 检查坐标值范围，如果超过5，很可能需要sigmoid激活
        if (cx > 5.0f || cy > 5.0f || w > 5.0f || h > 5.0f) {
            // 应用sigmoid激活
            cx_norm = 1.0f / (1.0f + expf(-cx));
            cy_norm = 1.0f / (1.0f + expf(-cy));
            w_norm = 1.0f / (1.0f + expf(-w));
            h_norm = 1.0f / (1.0f + expf(-h));

            // 对类别分数应用sigmoid（因为坐标需要sigmoid，类别分数也应该需要）
            max_cls_score = 1.0f / (1.0f + expf(-max_cls_score));
        } else {
            // 坐标值看起来已经是归一化的
            cx_norm = cx;
            cy_norm = cy;
            w_norm = w;
            h_norm = h;

            // 注意：如果坐标已经归一化，类别分数可能已经过sigmoid？
            // 但根据之前的数据，原始分数非常小，所以这里仍然应用sigmoid
            // 或者我们可以根据值的大小决定
            if (max_cls_score < 0) {
                // 如果是负数，可能需要sigmoid
                max_cls_score = 1.0f / (1.0f + expf(-max_cls_score));
            }
        }

        // 计算置信度（概率值，0-1之间）
        float confidence = max_cls_score;

        // 对defect1类别使用更高的阈值，减少误检
        float class_threshold = prob_threshold;
        if (class_id == 4) {  // defect1的ID是4
            class_threshold = prob_threshold * 1.2f;  // 提高20%的阈值
        }

        // 应用置信度阈值过滤
        if (confidence >= class_threshold && class_id >= 0) {
            // 将归一化坐标转换为像素坐标
            float cx_pix = cx_norm * input_width_;
            float cy_pix = cy_norm * input_height_;
            float w_pix = w_norm * input_width_;
            float h_pix = h_norm * input_height_;

            // 使用letterbox参数映射回原始图像
            float real_cx = (cx_pix - letterbox_dw_) / letterbox_scale_;
            float real_cy = (cy_pix - letterbox_dh_) / letterbox_scale_;
            float real_w = w_pix / letterbox_scale_;
            float real_h = h_pix / letterbox_scale_;

            // 计算边界框
            float x1 = real_cx - real_w / 2.0f;
            float y1 = real_cy - real_h / 2.0f;
            float x2 = real_cx + real_w / 2.0f;
            float y2 = real_cy + real_h / 2.0f;

            // 确保坐标在图像范围内
            x1 = (std::max)(0.0f, (std::min)(x1, static_cast<float>(original_width - 1)));
            y1 = (std::max)(0.0f, (std::min)(y1, static_cast<float>(original_height - 1)));
            x2 = (std::max)(0.0f, (std::min)(x2, static_cast<float>(original_width - 1)));
            y2 = (std::max)(0.0f, (std::min)(y2, static_cast<float>(original_height - 1)));

            float box_width = x2 - x1;
            float box_height = y2 - y1;

            // 过滤无效框
            if (box_width > 1.0f && box_height > 1.0f) {
                // 额外过滤：去除覆盖面积过大的框（超过图像面积的50%）
                float box_area = box_width * box_height;
                float image_area = original_width * original_height;
                if (box_area > image_area * 0.5f) {
                    continue;  // 跳过过大的框
                }

                // 特别针对defect1类别，进行更严格的过滤
                if (class_id == 4) {
                    // 检查边界框的宽高比是否合理
                    float aspect_ratio = box_width / box_height;
                    if (aspect_ratio < 0.2f || aspect_ratio > 5.0f) {
                        continue;  // 跳过宽高比异常的框
                    }
                }

                Detection det;
                det.bbox = cv::Rect(
                    static_cast<int>(x1),
                    static_cast<int>(y1),
                    static_cast<int>(box_width),
                    static_cast<int>(box_height)
                    );
                det.conf = confidence;  // 存储0-1之间的概率值
                det.class_id = class_id;
                det.label = (class_id < static_cast<int>(class_names_.size()))
                                ? class_names_[class_id]
                                : "class_" + std::to_string(class_id);

                all_detections.push_back(det);

                // 调试输出
                candidate_count++;
                if (candidate_count <= 5) {
                    std::cout << "候选框 " << candidate_count << ": ";
                    std::cout << "class=" << det.label << ", ";
                    std::cout << "conf=" << confidence * 100.0f << "%, ";
                    std::cout << "bbox=[" << (int)x1 << "," << (int)y1 << ","
                              << (int)box_width << "," << (int)box_height << "]" << std::endl;
                }

                // 特别调试defect1的检测
                if (class_id == 4) {
                    std::cout << "DEBUG defect1检测: ";
                    std::cout << "锚框=" << i << ", ";
                    std::cout << "原始分数=" << output[(4 + class_id) * num_boxes + i] << ", ";
                    std::cout << "处理后置信度=" << confidence * 100.0f << "%, ";
                    std::cout << "阈值要求=" << class_threshold * 100.0f << "%" << std::endl;
                }
            }
        }
    }

    std::cout << "NMS前检测数: " << all_detections.size() << std::endl;

    // 应用NMS
    if (!all_detections.empty()) {
        std::vector<cv::Rect> boxes;
        std::vector<float> scores;

        for (const auto& det : all_detections) {
            boxes.push_back(det.bbox);
            scores.push_back(det.conf);  // 概率值(0-1)
        }

        std::vector<int> indices;
        // 使用概率阈值
        cv::dnn::NMSBoxes(boxes, scores, prob_threshold, iou_threshold, indices);

        for (int idx : indices) {
            detections.push_back(all_detections[idx]);
        }
    }

    std::cout << "NMS后检测数: " << detections.size() << std::endl;

    return detections;
}
#endif


std::vector<Detection> YOLO_ONNX::nms(const std::vector<Detection>& detections,
                                      float iou_threshold) {
    if (detections.empty()) return {};

    std::vector<Detection> result;
    std::vector<bool> suppressed(detections.size(), false);

    // 按置信度降序排序
    std::vector<size_t> indices(detections.size());
    std::iota(indices.begin(), indices.end(), 0);

    std::sort(indices.begin(), indices.end(),
              [&detections](size_t i1, size_t i2) {
                  return detections[i1].conf > detections[i2].conf;
              });

    for (size_t i = 0; i < indices.size(); ++i) {
        if (suppressed[indices[i]]) continue;

        result.push_back(detections[indices[i]]);

        for (size_t j = i + 1; j < indices.size(); ++j) {
            if (suppressed[indices[j]]) continue;

            // 计算IoU（交并比）
            const cv::Rect& rect1 = detections[indices[i]].bbox;
            const cv::Rect& rect2 = detections[indices[j]].bbox;

            // 计算交集矩形的左上角和右下角
            int x1 = (rect1.x > rect2.x) ? rect1.x : rect2.x;
            int y1 = (rect1.y > rect2.y) ? rect1.y : rect2.y;
            int x2 = (rect1.x + rect1.width < rect2.x + rect2.width) ?
                         (rect1.x + rect1.width) : (rect2.x + rect2.width);
            int y2 = (rect1.y + rect1.height < rect2.y + rect2.height) ?
                         (rect1.y + rect1.height) : (rect2.y + rect2.height);

            if (x2 > x1 && y2 > y1) {
                int intersection = (x2 - x1) * (y2 - y1);
                int union_area = rect1.area() + rect2.area() - intersection;

                if (union_area > 0) {
                    float iou = static_cast<float>(intersection) / union_area;

                    if (iou > iou_threshold) {
                        suppressed[indices[j]] = true;
                    }
                }
            }
        }
    }

    return result;
}

void YOLO_ONNX::drawDetections(cv::Mat& image, const std::vector<Detection>& detections) {
    // 定义颜色
    std::vector<cv::Scalar> colors = {
        cv::Scalar(255, 0, 0),   // 蓝色 - module1
        cv::Scalar(0, 255, 0),   // 绿色 - module2
        cv::Scalar(0, 0, 255),   // 红色 - module3
        cv::Scalar(255, 255, 0), // 青色 - module4
        cv::Scalar(255, 0, 255), // 紫色 - defect1
        cv::Scalar(0, 255, 255), // 黄色 - defect2
        cv::Scalar(128, 0, 128), // 深紫色
        cv::Scalar(128, 128, 0), // 橄榄色
        cv::Scalar(0, 128, 128), // 深青色
        cv::Scalar(128, 0, 0)    // 海军蓝
    };

    for (const auto& det : detections) {
        // 选择颜色
        int color_idx = det.class_id % colors.size();
        cv::Scalar color = colors[color_idx];

        // 绘制边界框（使用更粗的线宽）
        cv::rectangle(image, det.bbox, color, 2);

        // 创建标签文本（显示类别和置信度百分比）
        std::string label = det.label + ": " +
                            cv::format("%.1f%%", det.conf * 100.0f);

        // 获取文本大小
        int baseline;
        cv::Size text_size = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX,
                                             0.5, 1, &baseline);

        // 计算标签位置（确保在图像内）
        int label_x = det.bbox.x;
        int label_y = det.bbox.y - 10;
        if (label_y < 20) {
            label_y = det.bbox.y + 20;
        }

        // 绘制标签背景
        cv::rectangle(image,
                      cv::Point(label_x, label_y - text_size.height - 5),
                      cv::Point(label_x + text_size.width + 10, label_y + 5),
                      color, cv::FILLED);

        // 绘制标签文本
        cv::putText(image, label,
                    cv::Point(label_x + 5, label_y - 5),
                    cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 255), 1);
    }
}
