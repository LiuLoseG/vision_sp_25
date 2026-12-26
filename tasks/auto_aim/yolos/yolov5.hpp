#ifndef AUTO_AIM__YOLOV5_HPP
#define AUTO_AIM__YOLOV5_HPP

#include <chrono>
#include <list>
#include <opencv2/opencv.hpp>
#include <openvino/openvino.hpp>
#include <string>
#include <vector>

#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/detector.hpp"
#include "tasks/auto_aim/yolo.hpp"

namespace auto_aim
{
class YOLOV5 : public YOLOBase
{
public:
  YOLOV5(const std::string & config_path, bool debug);

  std::list<Armor> detect(const cv::Mat & bgr_img, int frame_count) override;

  void start_detect(const cv::Mat & bgr_img, int frame_count) override;
  std::list<Armor> finish_detect(const cv::Mat & bgr_img, int frame_count) override;

  std::list<Armor> postprocess(
    double scale, cv::Mat & output, const cv::Mat & bgr_img, int frame_count) override;

private:
  bool pending_ = false;
  double pending_scale_ = 1.0;
  int pending_frame_ = -1;
  std::chrono::steady_clock::time_point pending_prep_start_, pending_infer_start_;
  std::string device_, model_path_;
  std::string save_path_, debug_path_;
  bool debug_, use_roi_, use_traditional_;
  // 仿真/新场地：网络对编号的判别不可靠，开启后统一按普通步兵小装甲板处理，
  // 避免同一块装甲板在相邻帧被判成不同编号，导致跟踪器反复丢失目标。
  bool relax_type_check_ = false;
  // 放宽模式下忽略前哨站/基地例外，全部强制按普通步兵小装甲处理（编号/兵种头不可信时用）
  bool relax_force_infantry_ = false;
  // 用图像像素颜色校验红/蓝，丢弃白/灰等误检，并修正网络颜色头误判
  bool pixel_color_check_ = false;

  // 装甲几何校验参数（与 Detector 的传统几何门限同一语义）
  double min_armor_ratio_ = 1.0;
  double max_armor_ratio_ = 5.0;
  double max_side_ratio_ = 1.5;
  double max_rectangular_error_ = 25.0 / 57.3;
  double min_lightbar_length_ = 8.0;

  const int class_num_ = 13;
  const float nms_threshold_ = 0.3;
  // 可由 yaml 的 score_threshold 覆盖（部署到仿真/不同相机时需要放宽）
  float score_threshold_ = 0.7;
  double min_confidence_, binary_threshold_;

  ov::Core core_;
  ov::CompiledModel compiled_model_;
  ov::InferRequest infer_request_;

  cv::Rect roi_;
  cv::Point2f offset_;
  cv::Mat tmp_img_;
  cv::Mat input_img_;  // 复用 640x640 输入缓冲，避免每帧分配+清零
  int input_w_ = 0, input_h_ = 0;

  Detector detector_;
  friend class MultiThreadDetector;

  bool check_name(const Armor & armor) const;
  bool check_type(const Armor & armor) const;
  bool check_geometry(const Armor & armor) const;
  Color get_pixel_color(const cv::Mat & bgr_img, const Armor & armor) const;

  cv::Point2f get_center_norm(const cv::Mat & bgr_img, const cv::Point2f & center) const;

  std::list<Armor> parse(double scale, cv::Mat & output, const cv::Mat & bgr_img, int frame_count);

  void save(const Armor & armor) const;
  void draw_detections(const cv::Mat & img, const std::list<Armor> & armors, int frame_count) const;
  double sigmoid(double x);
};

}  // namespace auto_aim

#endif  //AUTO_AIM__YOLOV5_HPP