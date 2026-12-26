//使用外置 YOLOv8 模型识别数字
#include "number_plate.hpp"
#include "maix_nn_yolov8.hpp"
#include "maix_image.hpp"
#include "maix_image_cv.hpp"
#include <unistd.h>
#include <algorithm>
#include <iostream>
#include <cstdio>

static void localLog(const char* msg) {
    FILE* f = fopen("/tmp/vision_new_boot.log", "a");
    if (f) { fprintf(f, "NP: %s\n", msg); fclose(f); }
}

namespace {//私有
//单例加载模型（强制读取纯外置路径）
maix::nn::YOLOv8* getDetector()
{
    static maix::nn::YOLOv8* detector = nullptr;
    if (!detector) {
        std::string mud_path = "/root/vision_models/model_11875.mud";//模型存放的路径
        //检查文件是否存在
        if (access(mud_path.c_str(), F_OK) != 0) {
            localLog("Fatal: /root/vision_models/model_11875.mud NOT FOUND!");
            return nullptr;
        }
        localLog("Loading external model from /root/vision_models/...");
        try {
            detector = new maix::nn::YOLOv8(mud_path, true);//dual_buff=true可cpu预处理提高推理速度但1帧延迟，静态可接受
            localLog("Model ok");
        } catch (const std::exception& e) {
            localLog(e.what());
            return nullptr;
        }
    }
    return detector;
}
}//namespace

bool initNumberPlate()
{
    return getDetector() != nullptr;//getDetector()在首次调用时实际读取外置模型并构造YOLOv8；失败返回nullptr
}

PlateResult processNumberPlate(const cv::Mat& bgrImage)
{
    PlateResult result;
    if (bgrImage.empty()) return result;
    maix::nn::YOLOv8* detector = getDetector();
    if (!detector) {//如果模型加载失败，直接返回空结果
        return result;
    }
    //格式转换
    cv::Mat rgb;
    cv::cvtColor(bgrImage, rgb, cv::COLOR_BGR2RGB);
    //copy=true确保内存由MaixCDK管理
    maix::image::Image* maixImg = maix::image::cv2image(rgb, false, true);
    if (!maixImg) {
        localLog("cv2image failed");
        return result;
    }
    maix::nn::Objects* objs = nullptr;
    try {
        objs = detector->detect(
            *maixImg,
            0.45f,                        // 置信度下限conf_th
            0.45f,                        // 检测框交并比阈值iou_th
            maix::image::FIT_CONTAIN,     // 缩放方式
            0.5f,                         // keypoint_th
            1                             // sort by area
        );
    } catch (const std::exception& e) {
        localLog(e.what());
        delete maixImg;
        return result;
    }
    delete maixImg;

    if (!objs || objs->size() == 0) {
        if (objs) delete objs;
        return result;
    }

    //寻找置信度最高的目标
    maix::nn::Object* best = nullptr;
    for (size_t i = 0; i < objs->size(); ++i) {
        auto& o = (*objs)[i];
        if (!best || o.score > best->score) best = &o;
    }

    if (best) {
        result.found = true;
        result.confidence = best->score;
        result.box = cv::Rect(best->x, best->y, best->w, best->h);

        // 安全读取标签
        if (best->class_id >= 0 && best->class_id < (int)detector->labels.size()) {
            result.text = detector->labels[best->class_id];
        } else {
            result.text = std::to_string(best->class_id);
        }
    }

    delete objs;
    return result;
}
