#ifndef AUTO_AIM__UVL_HPP
#define AUTO_AIM__UVL_HPP

#include <Eigen/Dense>
#include <array>
#include <opencv2/opencv.hpp>
#include <vector>

#include "armor.hpp"

namespace auto_aim
{
// 灯条 UVL 观测：z = [angle, center_x, center_y, length]^T
// 参考 WUST-RM/awakening 的 UVLMeasure（图像平面观测，不经过 PnP）
constexpr int UVL_N = 4;
using UvlVec = Eigen::Matrix<double, UVL_N, 1>;

// 每帧从 Solver 取出的相机/云台位姿上下文
struct UvlCameraContext
{
  cv::Mat camera_matrix;
  cv::Mat distort_coeffs;
  Eigen::Matrix3d R_camera2gimbal = Eigen::Matrix3d::Identity();
  Eigen::Vector3d t_camera2gimbal = Eigen::Vector3d::Zero();
  Eigen::Matrix3d R_gimbal2world = Eigen::Matrix3d::Identity();
};

// UVL 观测/匹配参数（默认值取自 awakening 的 armor_tracker 配置）
struct UvlParams
{
  // 观测噪声：sigma 与灯条像素长度成比例
  double sigma_px_by_length = 0.1;       // 灯条中心点像素噪声
  double sigma_length_by_length = 0.3;   // 灯条长度噪声
  double sigma_angle = 0.2;              // 灯条倾角噪声 (rad)
  // 装甲板编号匹配代价权重与门限（= awakening armor_match_* ）
  double match_w_center = 5.0;
  double match_w_angle = 10.0;
  double match_w_side_length = 1.0;
  double match_gate = 300.0;
  double match_gate_not_init = 1000.0;
};

// 由整车状态生成装甲板/灯条位姿，再投影成图像观测（无 PnP）
class UvlModel
{
public:
  UvlModel(
    const UvlCameraContext & ctx, int armor_num, ArmorType type, ArmorName name);

  // 图像灯条端点 -> UVL 观测量
  static UvlVec observe(const cv::Point2f & top, const cv::Point2f & bottom);

  // 状态 -> 预测 UVL
  UvlVec predict(const Eigen::VectorXd & x, int id, bool is_left) const;

  // 状态 -> 预测灯条端点（像素，[top, bottom]）
  std::array<cv::Point2f, 2> project_light(const Eigen::VectorXd & x, int id, bool is_left) const;

  // 状态 -> 预测装甲板四点（像素，left_top/right_top/right_bottom/left_bottom）
  std::array<cv::Point2f, 4> project_armor(const Eigen::VectorXd & x, int id) const;

  // 状态 -> 装甲板中心（world）
  Eigen::Vector3d armor_xyz(const Eigen::VectorXd & x, int id) const;

  // 状态 -> 装甲板到世界系的旋转（与 Solver::reproject_armor 同一约定）
  Eigen::Matrix3d R_armor2world(const Eigen::VectorXd & x, int id) const;

  // 状态 -> 装甲板在相机系下的位姿
  void armor_pose_in_camera(
    const Eigen::VectorXd & x, int id, Eigen::Matrix3d & R_armor2camera,
    Eigen::Vector3d & t_armor2camera) const;

  // 装甲板正面朝向相机的程度（越大越正对）
  double visibility(const Eigen::VectorXd & x, int id) const;

  // 数值雅可比 dz/dx
  Eigen::Matrix<double, UVL_N, Eigen::Dynamic> jacobian(
    const Eigen::VectorXd & x, int id, bool is_left) const;

  // 装甲板半宽（world），由装甲类型决定
  double half_width() const;

  // 灯条高度（world）
  static double half_height();

  // 装甲板俯仰（outpost 为 -15°，其余 +15°）
  static double armor_pitch_of(ArmorName name);

  const UvlCameraContext & ctx() const { return ctx_; }

private:
  UvlCameraContext ctx_;
  int armor_num_;
  ArmorType type_;
  ArmorName name_;

  // 装甲板坐标系下的灯条上下端点
  std::vector<cv::Point3f> lightbar_points(bool is_left) const;
  // 装甲板坐标系下的四角点（顺序与 Armor::points 一致）
  std::vector<cv::Point3f> armor_points() const;
  void project(
    const std::vector<cv::Point3f> & object_points, const Eigen::VectorXd & x, int id,
    std::vector<cv::Point2f> & image_points) const;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__UVL_HPP
