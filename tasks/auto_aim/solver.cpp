#include "solver.hpp"

#include <yaml-cpp/yaml.h>

#include <vector>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
constexpr double LIGHTBAR_LENGTH = 56e-3;     // m
constexpr double BIG_ARMOR_WIDTH = 230e-3;    // m
constexpr double SMALL_ARMOR_WIDTH = 135e-3;  // m

const std::vector<cv::Point3f> BIG_ARMOR_POINTS{
  {0, BIG_ARMOR_WIDTH / 2, LIGHTBAR_LENGTH / 2},
  {0, -BIG_ARMOR_WIDTH / 2, LIGHTBAR_LENGTH / 2},
  {0, -BIG_ARMOR_WIDTH / 2, -LIGHTBAR_LENGTH / 2},
  {0, BIG_ARMOR_WIDTH / 2, -LIGHTBAR_LENGTH / 2}};
const std::vector<cv::Point3f> SMALL_ARMOR_POINTS{
  {0, SMALL_ARMOR_WIDTH / 2, LIGHTBAR_LENGTH / 2},
  {0, -SMALL_ARMOR_WIDTH / 2, LIGHTBAR_LENGTH / 2},
  {0, -SMALL_ARMOR_WIDTH / 2, -LIGHTBAR_LENGTH / 2},
  {0, SMALL_ARMOR_WIDTH / 2, -LIGHTBAR_LENGTH / 2}};

const std::vector<cv::Point3f> & Solver::armor_points(ArmorType type)
{
  return type == ArmorType::big ? BIG_ARMOR_POINTS : SMALL_ARMOR_POINTS;
}

Solver::Solver(const std::string & config_path) : R_gimbal2world_(Eigen::Matrix3d::Identity())
{
  auto yaml = YAML::LoadFile(config_path);

  auto R_gimbal2imubody_data = yaml["R_gimbal2imubody"].as<std::vector<double>>();
  auto R_camera2gimbal_data = yaml["R_camera2gimbal"].as<std::vector<double>>();
  auto t_camera2gimbal_data = yaml["t_camera2gimbal"].as<std::vector<double>>();
  R_gimbal2imubody_ = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>(R_gimbal2imubody_data.data());
  R_camera2gimbal_ = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>(R_camera2gimbal_data.data());
  t_camera2gimbal_ = Eigen::Matrix<double, 3, 1>(t_camera2gimbal_data.data());

  auto camera_matrix_data = yaml["camera_matrix"].as<std::vector<double>>();
  auto distort_coeffs_data = yaml["distort_coeffs"].as<std::vector<double>>();
  Eigen::Matrix<double, 3, 3, Eigen::RowMajor> camera_matrix(camera_matrix_data.data());
  Eigen::Matrix<double, 1, 5> distort_coeffs(distort_coeffs_data.data());
  cv::eigen2cv(camera_matrix, camera_matrix_);
  cv::eigen2cv(distort_coeffs, distort_coeffs_);
}

Eigen::Matrix3d Solver::R_gimbal2world() const { return R_gimbal2world_; }

void Solver::set_R_gimbal2world(const Eigen::Quaterniond & q)
{
  Eigen::Matrix3d R_imubody2imuabs = q.toRotationMatrix();
  R_gimbal2world_ = R_gimbal2imubody_.transpose() * R_imubody2imuabs * R_gimbal2imubody_;
}

void Solver::set_camera_matrix(double fx, double fy, double cx, double cy)
{
  camera_matrix_ = (cv::Mat_<double>(3, 3) << fx, 0, cx, 0, fy, cy, 0, 0, 1);
  distort_coeffs_ = cv::Mat::zeros(1, 5, CV_64F);
}

void Solver::set_camera_extrinsic(
  const Eigen::Matrix3d & R_camera2gimbal, const Eigen::Vector3d & t_camera2gimbal)
{
  R_camera2gimbal_ = R_camera2gimbal;
  t_camera2gimbal_ = t_camera2gimbal;
}

// UVL 观测链初始化：灯条像素长度 -> 单目距离 -> 一维 yaw 重投影搜索（无 solvePnP）
// 返回最终的四点重投影误差（像素），用于判断初始化是否可信。
double Solver::solve_uvl(Armor & armor) const
{
  // 没有灯条几何时什么也做不了，交给调用方处理
  if (armor.points.size() != 4) return 1e9;

  const double fy = camera_matrix_.at<double>(1, 1);
  constexpr double MIN_PX = 1.0;

  // 图像上左右灯条的长度
  const double len_left = std::max(cv::norm(armor.points[0] - armor.points[3]), MIN_PX);
  const double len_right = std::max(cv::norm(armor.points[1] - armor.points[2]), MIN_PX);

  // 灯条像素中心
  const cv::Point2f center =
    (armor.points[0] + armor.points[1] + armor.points[2] + armor.points[3]) * 0.25F;
  std::vector<cv::Point2f> undistorted;
  cv::undistortPoints(
    std::vector<cv::Point2f>{center}, undistorted, camera_matrix_, distort_coeffs_);
  const Eigen::Vector3d ray(undistorted[0].x, undistorted[0].y, 1.0);
  const Eigen::Vector3d ray_unit = ray.normalized();

  // d 取左右灯条的均值：d = f * L / l_px（只依赖灯条高度，与装甲宽无关）
  const double d0 = fy * LIGHTBAR_LENGTH * 2.0 / (len_left + len_right);

  // 从距离得到世界系位置
  auto xyz_in_world_of = [&](double distance) {
    const Eigen::Vector3d xyz_in_camera = ray_unit * distance;
    const Eigen::Vector3d xyz_in_gimbal = R_camera2gimbal_ * xyz_in_camera + t_camera2gimbal_;
    return Eigen::Vector3d(R_gimbal2world_ * xyz_in_gimbal);
  };

  constexpr double SEARCH_RANGE_DEG = 90.0;

  // 对给定装甲尺寸做「yaw 搜索 + 距离校正」，返回最终四点误差（像素）
  auto fit = [&](ArmorType type, double & best_yaw, double & best_d) {
    auto mean_error = [&](const Eigen::Vector3d & xyz, double yaw) {
      const auto points = reproject_armor(xyz, yaw, type, armor.name);
      double error = 0.0;
      for (int i = 0; i < 4; i++) error += cv::norm(points[i] - armor.points[i]);
      return error / 4.0;
    };

    double d = d0;
    Eigen::Vector3d xyz = xyz_in_world_of(d);
    // 搜索起点：从相机（云台原点）指向装甲板的方向。这与 PnP 的配对约定一致
    // （object_points 的 +y 对应图像左侧），取反 180° 会让四点拟合直接失效。
    const double yaw0 = std::atan2(xyz[1], xyz[0]);
    best_yaw = yaw0;

    for (int iter = 0; iter < 2; iter++) {
      xyz = xyz_in_world_of(d);

      double min_error = 1e10;
      for (double deg = -SEARCH_RANGE_DEG; deg <= SEARCH_RANGE_DEG; deg += 1.5) {
        const double yaw = yaw0 + deg * CV_PI / 180.0;
        const double error = mean_error(xyz, yaw);
        if (error < min_error) {
          min_error = error;
          best_yaw = yaw;
        }
      }
      // 细化：必须在固定的中心附近搜索，不能边搜边更新 best_yaw（会累加成随机游走）
      const double center = best_yaw;
      for (double deg = -1.5; deg <= 1.5; deg += 0.05) {
        const double yaw = center + deg * CV_PI / 180.0;
        const double error = mean_error(xyz, yaw);
        if (error < min_error) {
          min_error = error;
          best_yaw = yaw;
        }
      }

      // 距离校正：投影灯条长度 / 实际像素长度
      const auto points = reproject_armor(xyz, best_yaw, type, armor.name);
      const double scale_left = cv::norm(points[0] - points[3]) / len_left;
      const double scale_right = cv::norm(points[1] - points[2]) / len_right;
      const double scale = tools::limit_min_max(0.5 * (scale_left + scale_right), 0.7, 1.4);
      d *= scale;
    }

    best_d = d;
    xyz = xyz_in_world_of(d);
    return mean_error(xyz, best_yaw);
  };

  // 装甲尺寸（大/小）的估测不可依赖分类器：两者宽度差 70%，判错会让四点拟合失效。
  // 直接对小/大两种尺寸各做一次拟合，取重投影误差较小者。
  double yaw_small = 0.0, yaw_big = 0.0, d_small = d0, d_big = d0;
  const double err_small = fit(ArmorType::small, yaw_small, d_small);
  double err_big = 1e9;
  const bool candidate_big = armor.type == ArmorType::big || err_small > 4.0;
  if (candidate_big) {
    err_big = fit(ArmorType::big, yaw_big, d_big);
  }

  ArmorType type = ArmorType::small;
  double best_yaw = yaw_small;
  double d = d_small;
  double best_err = err_small;
  if (err_big < err_small) {
    type = ArmorType::big;
    best_yaw = yaw_big;
    d = d_big;
    best_err = err_big;
  }
  armor.type = type;
  best_yaw = tools::limit_rad(best_yaw);

  const Eigen::Vector3d xyz_in_world = xyz_in_world_of(d);
  armor.xyz_in_world = xyz_in_world;
  armor.xyz_in_gimbal = R_gimbal2world_.transpose() * xyz_in_world;

  // 与 reproject_armor 相同的装甲板旋转约定
  const auto sin_yaw = std::sin(best_yaw);
  const auto cos_yaw = std::cos(best_yaw);
  const auto pitch = (armor.name == ArmorName::outpost) ? -15.0 * CV_PI / 180.0
                                                       : 15.0 * CV_PI / 180.0;
  const auto sin_pitch = std::sin(pitch);
  const auto cos_pitch = std::cos(pitch);
  // clang-format off
  Eigen::Matrix3d R_armor2world {
    {cos_yaw * cos_pitch, -sin_yaw, cos_yaw * sin_pitch},
    {sin_yaw * cos_pitch,  cos_yaw, sin_yaw * sin_pitch},
    {         -sin_pitch,        0,           cos_pitch}
  };
  // clang-format on

  armor.ypr_in_world = tools::eulers(R_armor2world, 2, 1, 0);
  armor.ypr_in_gimbal = tools::eulers(R_gimbal2world_.transpose() * R_armor2world, 2, 1, 0);
  armor.ypd_in_world = tools::xyz2ypd(xyz_in_world);
  armor.yaw_raw = best_yaw;

  tools::logger()->debug(
    "[Solver] UVL 初始化: d={:.3f}m yaw={:.1f}° 四点误差={:.2f}px 灯条像素={:.1f}/{:.1f} type={}", d,
    best_yaw * 57.3, best_err, len_left, len_right,
    armor.type == ArmorType::big ? "big" : "small");
  if (best_err > 8.0) {
    tools::logger()->debug("[Solver]   初始化拟合偏差较大，建议检查灯条角点/内参");
  }
  return best_err;
}

//solvePnP（获得姿态）
void Solver::solve(Armor & armor, double yaw_hint) const
{
  const auto & object_points = armor_points(armor.type);

  cv::Vec3d rvec, tvec;
  cv::solvePnP(
    object_points, armor.points, camera_matrix_, distort_coeffs_, rvec, tvec, false,
    cv::SOLVEPNP_IPPE);

  Eigen::Vector3d xyz_in_camera;
  cv::cv2eigen(tvec, xyz_in_camera);
  armor.xyz_in_gimbal = R_camera2gimbal_ * xyz_in_camera + t_camera2gimbal_;
  armor.xyz_in_world = R_gimbal2world_ * armor.xyz_in_gimbal;

  cv::Mat rmat;
  cv::Rodrigues(rvec, rmat);
  Eigen::Matrix3d R_armor2camera;
  cv::cv2eigen(rmat, R_armor2camera);
  Eigen::Matrix3d R_armor2gimbal = R_camera2gimbal_ * R_armor2camera;
  Eigen::Matrix3d R_armor2world = R_gimbal2world_ * R_armor2gimbal;
  armor.ypr_in_gimbal = tools::eulers(R_armor2gimbal, 2, 1, 0);
  armor.ypr_in_world = tools::eulers(R_armor2world, 2, 1, 0);

  armor.ypd_in_world = tools::xyz2ypd(armor.xyz_in_world);

  armor.yaw_raw = armor.ypr_in_world[0];
  // 平衡不做yaw优化，因为pitch假设不成立
  auto is_balance = (armor.type == ArmorType::big) &&
                    (armor.name == ArmorName::three || armor.name == ArmorName::four ||
                     armor.name == ArmorName::five);
  if (is_balance) return;

  optimize_yaw(armor, yaw_hint);
}

std::vector<cv::Point2f> Solver::reproject_armor(
  const Eigen::Vector3d & xyz_in_world, double yaw, ArmorType type, ArmorName name) const
{
  auto sin_yaw = std::sin(yaw);
  auto cos_yaw = std::cos(yaw);

  auto pitch = (name == ArmorName::outpost) ? -15.0 * CV_PI / 180.0 : 15.0 * CV_PI / 180.0;
  auto sin_pitch = std::sin(pitch);
  auto cos_pitch = std::cos(pitch);

  // clang-format off
  const Eigen::Matrix3d R_armor2world {
    {cos_yaw * cos_pitch, -sin_yaw, cos_yaw * sin_pitch},
    {sin_yaw * cos_pitch,  cos_yaw, sin_yaw * sin_pitch},
    {         -sin_pitch,        0,           cos_pitch}
  };
  // clang-format on

  // get R_armor2camera t_armor2camera
  const Eigen::Vector3d & t_armor2world = xyz_in_world;
  Eigen::Matrix3d R_armor2camera =
    R_camera2gimbal_.transpose() * R_gimbal2world_.transpose() * R_armor2world;
  Eigen::Vector3d t_armor2camera =
    R_camera2gimbal_.transpose() * (R_gimbal2world_.transpose() * t_armor2world - t_camera2gimbal_);

  // get rvec tvec
  cv::Vec3d rvec;
  cv::Mat R_armor2camera_cv;
  cv::eigen2cv(R_armor2camera, R_armor2camera_cv);
  cv::Rodrigues(R_armor2camera_cv, rvec);
  cv::Vec3d tvec(t_armor2camera[0], t_armor2camera[1], t_armor2camera[2]);

  // reproject
  std::vector<cv::Point2f> image_points;
  const auto & object_points = armor_points(type);
  cv::projectPoints(object_points, rvec, tvec, camera_matrix_, distort_coeffs_, image_points);
  return image_points;
}

double Solver::oupost_reprojection_error(Armor armor, const double & pitch)
{
  // solve
  const auto & object_points = armor_points(armor.type);

  cv::Vec3d rvec, tvec;
  cv::solvePnP(
    object_points, armor.points, camera_matrix_, distort_coeffs_, rvec, tvec, false,
    cv::SOLVEPNP_IPPE);

  Eigen::Vector3d xyz_in_camera;
  cv::cv2eigen(tvec, xyz_in_camera);
  armor.xyz_in_gimbal = R_camera2gimbal_ * xyz_in_camera + t_camera2gimbal_;
  armor.xyz_in_world = R_gimbal2world_ * armor.xyz_in_gimbal;

  cv::Mat rmat;
  cv::Rodrigues(rvec, rmat);
  Eigen::Matrix3d R_armor2camera;
  cv::cv2eigen(rmat, R_armor2camera);
  Eigen::Matrix3d R_armor2gimbal = R_camera2gimbal_ * R_armor2camera;
  Eigen::Matrix3d R_armor2world = R_gimbal2world_ * R_armor2gimbal;
  armor.ypr_in_gimbal = tools::eulers(R_armor2gimbal, 2, 1, 0);
  armor.ypr_in_world = tools::eulers(R_armor2world, 2, 1, 0);

  armor.ypd_in_world = tools::xyz2ypd(armor.xyz_in_world);

  auto yaw = armor.ypr_in_world[0];
  auto xyz_in_world = armor.xyz_in_world;

  auto sin_yaw = std::sin(yaw);
  auto cos_yaw = std::cos(yaw);

  auto sin_pitch = std::sin(pitch);
  auto cos_pitch = std::cos(pitch);

  // clang-format off
  const Eigen::Matrix3d _R_armor2world {
    {cos_yaw * cos_pitch, -sin_yaw, cos_yaw * sin_pitch},
    {sin_yaw * cos_pitch,  cos_yaw, sin_yaw * sin_pitch},
    {         -sin_pitch,        0,           cos_pitch}
  };
  // clang-format on

  // get R_armor2camera t_armor2camera
  const Eigen::Vector3d & t_armor2world = xyz_in_world;
  Eigen::Matrix3d _R_armor2camera =
    R_camera2gimbal_.transpose() * R_gimbal2world_.transpose() * _R_armor2world;
  Eigen::Vector3d t_armor2camera =
    R_camera2gimbal_.transpose() * (R_gimbal2world_.transpose() * t_armor2world - t_camera2gimbal_);

  // get rvec tvec
  cv::Vec3d _rvec;
  cv::Mat R_armor2camera_cv;
  cv::eigen2cv(_R_armor2camera, R_armor2camera_cv);
  cv::Rodrigues(R_armor2camera_cv, _rvec);
  cv::Vec3d _tvec(t_armor2camera[0], t_armor2camera[1], t_armor2camera[2]);

  // reproject
  std::vector<cv::Point2f> image_points;
  cv::projectPoints(object_points, _rvec, _tvec, camera_matrix_, distort_coeffs_, image_points);

  auto error = 0.0;
  for (int i = 0; i < 4; i++) error += cv::norm(armor.points[i] - image_points[i]);
  return error;
}

void Solver::optimize_yaw(Armor & armor, double yaw_hint) const
{
  Eigen::Vector3d gimbal_ypr = tools::eulers(R_gimbal2world_, 2, 1, 0);

  constexpr double SEARCH_RANGE = 140;  // degree
  auto yaw0 = tools::limit_rad(gimbal_ypr[0] - SEARCH_RANGE / 2 * CV_PI / 180.0);

  // 正面观察时装甲板左右对称的两个 yaw 解重投影误差几乎相等，纯取下最小误差会
  // 逐帧翻转，导致 EKF 的 target yaw/w 抖动、重投影装甲框发散。这里加入围绕
  // yaw_hint 的时间先验惩罚（px/rad），预测真值变化不大时保持原解分支。
  const double hint = std::isfinite(yaw_hint) ? yaw_hint : armor.ypr_in_world[0];
  constexpr double YAW_HINT_WEIGHT = 25.0;  // px per rad

  auto min_cost = 1e10;
  auto best_yaw = armor.ypr_in_world[0];

  for (int i = 0; i < SEARCH_RANGE; i++) {
    double yaw = tools::limit_rad(yaw0 + i * CV_PI / 180.0);
    auto error = armor_reprojection_error(armor, yaw, (i - SEARCH_RANGE / 2) * CV_PI / 180.0);
    error += YAW_HINT_WEIGHT * std::abs(tools::limit_rad(yaw - hint));

    if (error < min_cost) {
      min_cost = error;
      best_yaw = yaw;
    }
  }

  armor.ypr_in_world[0] = best_yaw;
}

double Solver::SJTU_cost(
  const std::vector<cv::Point2f> & cv_refs, const std::vector<cv::Point2f> & cv_pts,
  const double & inclined) const
{
  std::size_t size = cv_refs.size();
  std::vector<Eigen::Vector2d> refs;
  std::vector<Eigen::Vector2d> pts;
  for (std::size_t i = 0u; i < size; ++i) {
    refs.emplace_back(cv_refs[i].x, cv_refs[i].y);
    pts.emplace_back(cv_pts[i].x, cv_pts[i].y);
  }
  double cost = 0.;
  for (std::size_t i = 0u; i < size; ++i) {
    std::size_t p = (i + 1u) % size;
    // i - p 构成线段。过程：先移动起点，再补长度，再旋转
    Eigen::Vector2d ref_d = refs[p] - refs[i];  // 标准
    Eigen::Vector2d pt_d = pts[p] - pts[i];
    // 长度差代价 + 起点差代价(1 / 2)（0 度左右应该抛弃)
    double pixel_dis =  // dis 是指方差平面内到原点的距离
      (0.5 * ((refs[i] - pts[i]).norm() + (refs[p] - pts[p]).norm()) +
       std::fabs(ref_d.norm() - pt_d.norm())) /
      ref_d.norm();
    double angular_dis = ref_d.norm() * tools::get_abs_angle(ref_d, pt_d) / ref_d.norm();
    // 平方可能是为了配合 sin 和 cos
    // 弧度差代价（0 度左右占比应该大）
    double cost_i =
      tools::square(pixel_dis * std::sin(inclined)) +
      tools::square(angular_dis * std::cos(inclined)) * 2.0;  // DETECTOR_ERROR_PIXEL_BY_SLOPE
    // 重投影像素误差越大，越相信斜率
    cost += std::sqrt(cost_i);
  }
  return cost;
}

double Solver::armor_reprojection_error(
  const Armor & armor, double yaw, const double & inclined) const
{
  auto image_points = reproject_armor(armor.xyz_in_world, yaw, armor.type, armor.name);
  auto error = 0.0;
  for (int i = 0; i < 4; i++) error += cv::norm(armor.points[i] - image_points[i]);
  // auto error = SJTU_cost(image_points, armor.points, inclined);

  return error;
}

// 世界坐标到像素坐标的转换
std::vector<cv::Point2f> Solver::world2pixel(const std::vector<cv::Point3f> & worldPoints)
{
  Eigen::Matrix3d R_world2camera = R_camera2gimbal_.transpose() * R_gimbal2world_.transpose();
  Eigen::Vector3d t_world2camera = -R_camera2gimbal_.transpose() * t_camera2gimbal_;

  cv::Mat rvec;
  cv::Mat tvec;
  cv::eigen2cv(R_world2camera, rvec);
  cv::eigen2cv(t_world2camera, tvec);

  std::vector<cv::Point3f> valid_world_points;
  for (const auto & world_point : worldPoints) {
    Eigen::Vector3d world_point_eigen(world_point.x, world_point.y, world_point.z);
    Eigen::Vector3d camera_point = R_world2camera * world_point_eigen + t_world2camera;

    if (camera_point.z() > 0) {
      valid_world_points.push_back(world_point);
    }
  }
  // 如果没有有效点，返回空vector
  if (valid_world_points.empty()) {
    return std::vector<cv::Point2f>();
  }
  std::vector<cv::Point2f> pixelPoints;
  cv::projectPoints(valid_world_points, rvec, tvec, camera_matrix_, distort_coeffs_, pixelPoints);
  return pixelPoints;
}
}  // namespace auto_aim
