#ifndef AUTO_AIM__YOLO_HPP
#define AUTO_AIM__YOLO_HPP

#include <opencv2/opencv.hpp>

#include "armor.hpp"

namespace auto_aim
{
class YOLOBase
{
public:
  virtual ~YOLOBase() = default;

  virtual std::list<Armor> detect(const cv::Mat & img, int frame_count) = 0;

  virtual std::list<Armor> postprocess(
    double scale, cv::Mat & output, const cv::Mat & bgr_img, int frame_count) = 0;

  // 异步推理接口：start_detect 发起推理（立即返回），finish_detect 等待并返回结果。
  // 默认实现退化为同步 detect（在 finish_detect 中执行）；YOLOV5 覆写为真正的异步推理，
  // 主循环可在等待推理的同时处理上一帧的跟踪/绘制/显示。
  virtual void start_detect(const cv::Mat & /*img*/, int /*frame_count*/) {}
  virtual std::list<Armor> finish_detect(const cv::Mat & img, int frame_count)
  {
    return detect(img, frame_count);
  }
};

class YOLO
{
public:
  YOLO(const std::string & config_path, bool debug = true);

  std::list<Armor> detect(const cv::Mat & img, int frame_count = -1);

  void start_detect(const cv::Mat & img, int frame_count = -1);
  std::list<Armor> finish_detect(const cv::Mat & img, int frame_count = -1);

  std::list<Armor> postprocess(
    double scale, cv::Mat & output, const cv::Mat & bgr_img, int frame_count);

private:
  std::unique_ptr<YOLOBase> yolo_;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__YOLO_HPP