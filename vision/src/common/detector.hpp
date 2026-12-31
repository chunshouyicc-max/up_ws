#pragma once
#include "pose.hpp"
#include <filesystem>
#include <onnxruntime_cxx_api.h>

class Detector {
  public:
    Detector(const std::filesystem::path &root, const YAML::Node &config, const std::string &model,
             int threads);
    std::vector<Detection> predict(const cv::Mat &color);

  private:
    Ort::Env env{ORT_LOGGING_LEVEL_WARNING, "cube"};
    Ort::Session session{nullptr};
    std::string input;
    std::vector<std::string> outputs;
    int size, limit;
    float threshold, startThreshold, nms, minOverlap, maxAge;
    std::vector<cv::Mat> previous;
    int64_t previousTick = 0;
};
