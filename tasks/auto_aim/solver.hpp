#ifndef AUTO_AIM__SOLVER_HPP
#define AUTO_AIM__SOLVER_HPP

#include <Eigen/Dense>  // 必须在opencv2/core/eigen.hpp上面
#include <Eigen/Geometry>
#include <limits>
#include <opencv2/core/eigen.hpp>

#include "armor.hpp"

namespace auto_aim
{
class Solver
{
public:
  explicit Solver(const std::string & config_path);

  Eigen::Matrix3d R_gimbal2world() const;

  void set_R_gimbal2world(const Eigen::Quaterniond & q);

  // 仿真/在线标定用：运行时覆盖 yaml 中的内外参
  void set_camera_matrix(double fx, double fy, double cx, double cy);
  void set_camera_extrinsic(const Eigen::Matrix3d & R_camera2gimbal, const Eigen::Vector3d & t_camera2gimbal);
  Eigen::Matrix3d R_camera2gimbal() const { return R_camera2gimbal_; }
  Eigen::Vector3d t_camera2gimbal() const { return t_camera2gimbal_; }
  cv::Mat camera_matrix() const { return camera_matrix_; }
  const cv::Mat & distort_coeffs() const { return distort_coeffs_; }

  // 常规观测：单帧 solvePnP + yaw 搜索
  // yaw_hint: 上一帧/预测的装甲法向 yaw（世界系 rad）；传入后可避免正面观察时
  // 两个镜像 yaw 解因重投影误差几乎相等而逐帧翻转。不传则使用 PnP 原始 yaw。
  void solve(
    Armor & armor, double yaw_hint = std::numeric_limits<double>::quiet_NaN()) const;

  // UVL 观测链的初始化：完全不调用 solvePnP，
  // 用灯条像素长度给出单目距离，再对装甲板 yaw 做一维重投影搜索；
  // 只用于给出目标初始状态，后续观测全部由 Target 的 UVL 观测模型完成。
  // 返回四点重投影误差（像素），> 阈值说明初始化不可信。
  double solve_uvl(Armor & armor) const;

  static const std::vector<cv::Point3f> & armor_points(ArmorType type);

  std::vector<cv::Point2f> reproject_armor(
    const Eigen::Vector3d & xyz_in_world, double yaw, ArmorType type, ArmorName name) const;

  double oupost_reprojection_error(Armor armor, const double & picth);

  std::vector<cv::Point2f> world2pixel(const std::vector<cv::Point3f> & worldPoints);

private:
  cv::Mat camera_matrix_;
  cv::Mat distort_coeffs_;
  Eigen::Matrix3d R_gimbal2imubody_;
  Eigen::Matrix3d R_camera2gimbal_;
  Eigen::Vector3d t_camera2gimbal_;
  Eigen::Matrix3d R_gimbal2world_;

  void optimize_yaw(Armor & armor, double yaw_hint) const;

  double armor_reprojection_error(const Armor & armor, double yaw, const double & inclined) const;
  double SJTU_cost(
    const std::vector<cv::Point2f> & cv_refs, const std::vector<cv::Point2f> & cv_pts,
    const double & inclined) const;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__SOLVER_HPP