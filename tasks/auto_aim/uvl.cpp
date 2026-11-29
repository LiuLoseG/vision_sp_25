#include "uvl.hpp"

#include <Eigen/Geometry>
#include <opencv2/core/eigen.hpp>

#include <algorithm>
#include <cmath>

#include "tools/math_tools.hpp"

namespace auto_aim
{
namespace
{
constexpr double LIGHTBAR_LENGTH = 56e-3;     // m
constexpr double BIG_ARMOR_WIDTH = 230e-3;    // m
constexpr double SMALL_ARMOR_WIDTH = 135e-3;  // m
constexpr double ARMOR_PITCH_DEG = 15.0;

// 与 Target 的状态定义一致（x vx y vy z vz a w r l h）
constexpr int IDX_CX = 0;
constexpr int IDX_CY = 2;
constexpr int IDX_CZ = 4;
constexpr int IDX_ANGLE = 6;
constexpr int IDX_R = 8;
constexpr int IDX_L = 9;
constexpr int IDX_H = 10;
}  // namespace

UvlModel::UvlModel(
  const UvlCameraContext & ctx, int armor_num, ArmorType type, ArmorName name)
: ctx_(ctx), armor_num_(std::max(armor_num, 1)), type_(type), name_(name)
{
}

double UvlModel::half_width() const
{
  return ((type_ == ArmorType::big) ? BIG_ARMOR_WIDTH : SMALL_ARMOR_WIDTH) / 2.0;
}

double UvlModel::half_height() { return LIGHTBAR_LENGTH / 2.0; }

double UvlModel::armor_pitch_of(ArmorName name)
{
  const double deg = (name == ArmorName::outpost) ? -ARMOR_PITCH_DEG : ARMOR_PITCH_DEG;
  return deg * CV_PI / 180.0;
}

UvlVec UvlModel::observe(const cv::Point2f & top, const cv::Point2f & bottom)
{
  const cv::Point2f delta = top - bottom;
  const cv::Point2f center = (top + bottom) / 2.0F;
  UvlVec z;
  z << std::atan2(delta.x, delta.y), center.x, center.y, cv::norm(delta);
  return z;
}

Eigen::Vector3d UvlModel::armor_xyz(const Eigen::VectorXd & x, int id) const
{
  const auto angle = tools::limit_rad(x[IDX_ANGLE] + id * 2 * CV_PI / armor_num_);
  // 与 Target::h_armor_xyz 完全一致：r2/h 只影响奇数编号装甲板（四装甲目标）
  const bool use_l_h = (armor_num_ == 4) && (id == 1 || id == 3);
  const auto r = use_l_h ? x[IDX_R] + x[IDX_L] : x[IDX_R];
  return {
    x[IDX_CX] - r * std::cos(angle), x[IDX_CY] - r * std::sin(angle),
    use_l_h ? x[IDX_CZ] + x[IDX_H] : x[IDX_CZ]};
}

Eigen::Matrix3d UvlModel::R_armor2world(const Eigen::VectorXd & x, int id) const
{
  const auto yaw = tools::limit_rad(x[IDX_ANGLE] + id * 2 * CV_PI / armor_num_);
  const auto pitch = armor_pitch_of(name_);
  const auto cy = std::cos(yaw), sy = std::sin(yaw);
  const auto cp = std::cos(pitch), sp = std::sin(pitch);

  // clang-format off
  Eigen::Matrix3d R;
  R << cy * cp, -sy, cy * sp,
       sy * cp,  cy, sy * sp,
            -sp,   0,     cp;
  // clang-format on
  return R;
}

void UvlModel::armor_pose_in_camera(
  const Eigen::VectorXd & x, int id, Eigen::Matrix3d & R_armor2camera,
  Eigen::Vector3d & t_armor2camera) const
{
  const Eigen::Matrix3d R_world2camera =
    ctx_.R_camera2gimbal.transpose() * ctx_.R_gimbal2world.transpose();
  const Eigen::Vector3d t_world2camera = -ctx_.R_camera2gimbal.transpose() * ctx_.t_camera2gimbal;

  R_armor2camera = R_world2camera * R_armor2world(x, id);
  t_armor2camera = R_world2camera * armor_xyz(x, id) + t_world2camera;
}

double UvlModel::visibility(const Eigen::VectorXd & x, int id) const
{
  Eigen::Matrix3d R;
  Eigen::Vector3d t;
  armor_pose_in_camera(x, id, R, t);
  // 装甲板正面法向：与 Solver 里的约定相反方向（-x 轴朝外）
  const Eigen::Vector3d front_normal = -R.col(0);
  return front_normal.dot(-t);
}

std::vector<cv::Point3f> UvlModel::lightbar_points(bool is_left) const
{
  const float y = static_cast<float>((is_left ? 1.0 : -1.0) * half_width());
  const float h = static_cast<float>(half_height());
  return {{0.0F, y, h}, {0.0F, y, -h}};
}

std::vector<cv::Point3f> UvlModel::armor_points() const
{
  const float y = static_cast<float>(half_width());
  const float h = static_cast<float>(half_height());
  return {
    {0.0F, y, h}, {0.0F, -y, h}, {0.0F, -y, -h}, {0.0F, y, -h}};
}

void UvlModel::project(
  const std::vector<cv::Point3f> & object_points, const Eigen::VectorXd & x, int id,
  std::vector<cv::Point2f> & image_points) const
{
  Eigen::Matrix3d R_armor2camera;
  Eigen::Vector3d t_armor2camera;
  armor_pose_in_camera(x, id, R_armor2camera, t_armor2camera);

  cv::Mat R_cv, rvec;
  cv::eigen2cv(R_armor2camera, R_cv);
  cv::Rodrigues(R_cv, rvec);
  const cv::Vec3d tvec(t_armor2camera[0], t_armor2camera[1], t_armor2camera[2]);

  cv::projectPoints(object_points, rvec, tvec, ctx_.camera_matrix, ctx_.distort_coeffs, image_points);
}

UvlVec UvlModel::predict(const Eigen::VectorXd & x, int id, bool is_left) const
{
  std::vector<cv::Point2f> image_points;
  project(lightbar_points(is_left), x, id, image_points);
  return observe(image_points[0], image_points[1]);
}

std::array<cv::Point2f, 2> UvlModel::project_light(
  const Eigen::VectorXd & x, int id, bool is_left) const
{
  std::vector<cv::Point2f> image_points;
  project(lightbar_points(is_left), x, id, image_points);
  return {image_points[0], image_points[1]};
}

std::array<cv::Point2f, 4> UvlModel::project_armor(const Eigen::VectorXd & x, int id) const
{
  std::vector<cv::Point2f> image_points;
  project(armor_points(), x, id, image_points);
  return {image_points[0], image_points[1], image_points[2], image_points[3]};
}

Eigen::Matrix<double, UVL_N, Eigen::Dynamic> UvlModel::jacobian(
  const Eigen::VectorXd & x, int id, bool is_left) const
{
  // 前向差分：h(x) 只有 4 维，状态 11 维，代价可忽略
  constexpr double EPS = 1e-5;
  const auto z0 = predict(x, id, is_left);

  Eigen::Matrix<double, UVL_N, Eigen::Dynamic> H(UVL_N, x.size());
  for (int i = 0; i < x.size(); i++) {
    Eigen::VectorXd x_pert = x;
    x_pert[i] += EPS;
    UvlVec dz = predict(x_pert, id, is_left) - z0;
    dz[0] = tools::limit_rad(dz[0]);
    H.col(i) = dz / EPS;
  }
  return H;
}

}  // namespace auto_aim
