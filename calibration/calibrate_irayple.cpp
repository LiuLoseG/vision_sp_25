#include <fmt/core.h>
#include <fmt/format.h>
#include <yaml-cpp/yaml.h>

#include <Eigen/Dense>  // 必须在 opencv2/core/eigen.hpp 之前
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <opencv2/core/eigen.hpp>
#include <opencv2/opencv.hpp>
#include <stdexcept>
#include <string>
#include <vector>

#include "calibration/board_detect.hpp"
#include "tools/img_tools.hpp"
#include "tools/math_tools.hpp"

// iRAYPLE + MC02 专用标定程序（离线）
// 输入数据由 capture_irayple 采集：
//   内参：folder/1.jpg, 2.jpg, ...
//   外参：folder/1.jpg + 1.txt, 2.jpg + 2.txt, ...（txt 为四元数 w x y z）
//
// 模式：
//   -mode=intrinsics  相机内参标定（圆点板/棋盘格，参数从 yaml 的 pattern_type 读取）
//   -mode=handeye     手眼外参（cv::calibrateHandEye）
//   -mode=robotworld  手眼外参 + 标定板世界位姿/距离（cv::calibrateRobotWorldHandEye）

const std::string keys =
  "{help h usage ? |                                   | 输出命令行参数说明}"
  "{config-path c  | configs/calibration_irayple.yaml | yaml 配置文件路径 }"
  "{input-folder i | assets/img_irayple_calib          | 输入文件夹路径（jpg；外参还需 txt） }"
  "{mode m         | intrinsics                        | intrinsics / handeye / robotworld }"
  "{rotate-input-180 | false | 旧手眼图片与内参方向相反时，读取后旋转 180 度 }"
  "{show           | false                             | true=逐张显示标定板识别结果（需 GUI） }";

template <typename T>
T required(const YAML::Node & yaml, const std::string & key)
{
  if (!yaml[key]) throw std::runtime_error(fmt::format("配置缺少必需键: {}", key));
  try {
    return yaml[key].as<T>();
  } catch (const std::exception & e) {
    throw std::runtime_error(fmt::format("配置键 {} 解析失败: {}", key, e.what()));
  }
}

std::vector<double> checked_vector(
  const YAML::Node & yaml, const std::string & key, std::size_t expected_size)
{
  auto data = required<std::vector<double>>(yaml, key);
  if (data.size() != expected_size) {
    throw std::runtime_error(
      fmt::format("配置键 {} 应有 {} 个数，实际 {} 个", key, expected_size, data.size()));
  }
  return data;
}

std::vector<cv::Point3f> centers_3d_yz(const cv::Size & pattern_size, const float center_distance)
{
  std::vector<cv::Point3f> centers;
  for (int i = 0; i < pattern_size.height; i++) {
    for (int j = 0; j < pattern_size.width; j++) {
      float x = 0;
      float y = (-j + 0.5f * pattern_size.width) * center_distance;
      float z = (-i + 0.5f * pattern_size.height) * center_distance;
      centers.push_back({x, y, z});
    }
  }
  return centers;
}

Eigen::Quaterniond read_q(const std::string & q_path)
{
  std::ifstream q_file(q_path);
  double w, x, y, z;
  if (!(q_file >> w >> x >> y >> z)) {
    throw std::runtime_error(fmt::format("无法读取四元数文件（格式应为 w x y z）: {}", q_path));
  }
  return Eigen::Quaterniond(w, x, y, z).normalized();
}

std::string yaml_flow(const std::vector<double> & values)
{
  std::string text = "[";
  for (std::size_t i = 0; i < values.size(); ++i) {
    if (i) text += ", ";
    text += fmt::format("{:.12g}", values[i]);
  }
  text += "]";
  return text;
}

std::vector<double> mat_to_vector(const cv::Mat & mat)
{
  if (!mat.isContinuous()) return std::vector<double>(mat.begin<double>(), mat.end<double>());
  return std::vector<double>(mat.begin<double>(), mat.end<double>());
}

Eigen::Vector3d camera_mount_deviation(const cv::Mat & R_camera2gimbal)
{
  Eigen::Matrix3d R_camera2gimbal_eigen;
  cv::cv2eigen(R_camera2gimbal, R_camera2gimbal_eigen);
  const Eigen::Matrix3d R_gimbal2ideal{{0, -1, 0}, {0, 0, -1}, {1, 0, 0}};
  const Eigen::Matrix3d R_camera2ideal = R_gimbal2ideal * R_camera2gimbal_eigen;
  return tools::eulers(R_camera2ideal, 1, 0, 2) * 57.3;  // degree
}

void show_board_if_needed(
  const cv::Mat & img, const cv::Size & pattern_size, const std::vector<cv::Point2f> & centers,
  bool success, bool show)
{
  if (!show) return;
  cv::Mat drawing = img.clone();
  cv::drawChessboardCorners(drawing, pattern_size, centers, success);
  cv::resize(drawing, drawing, {}, 0.5, 0.5);
  cv::imshow("calibration board (any key)", drawing);
  cv::waitKey(0);
}

// ============================================================================
// 内参标定
// ============================================================================
int run_intrinsics(const std::string & config_path, const std::string & input_folder, bool show)
{
  auto yaml = YAML::LoadFile(config_path);
  const calib::BoardSpec board = calib::load_board_spec(yaml);
  const cv::Size pattern_size = board.pattern_size;

  std::vector<std::vector<cv::Point3f>> obj_points;
  std::vector<std::vector<cv::Point2f>> img_points;
  std::vector<int> used_indices;
  cv::Size img_size;
  int seen = 0;

  fmt::print("[intrinsics] 输入目录: {}\n", input_folder);
  fmt::print("[intrinsics] 标定板: {}\n", calib::board_description(board));

  for (int i = 1;; ++i) {
    const auto img_path = fmt::format("{}/{}.jpg", input_folder, i);
    if (!std::filesystem::exists(img_path)) break;
    ++seen;

    cv::Mat img = cv::imread(img_path);
    if (img.empty()) {
      fmt::print(stderr, "[warn] 无法读取图片，跳过: {}\n", img_path);
      continue;
    }

    std::vector<cv::Point2f> centers;
    const bool success = calib::detect_board(img, board, centers);
    show_board_if_needed(img, pattern_size, centers, success, show);

    if (!success) {
      fmt::print(stderr, "[warn] {} 未识别到标定板，跳过\n", img_path);
      continue;
    }
    if (img_size.width == 0) {
      img_size = img.size();
    } else if (img.size() != img_size) {
      fmt::print(
        stderr, "[warn] {} 分辨率 {}x{} 与首张 {}x{} 不一致，跳过\n", img_path, img.cols,
        img.rows, img_size.width, img_size.height);
      continue;
    }

    obj_points.emplace_back(calib::make_board_points_xy(board));
    img_points.emplace_back(std::move(centers));
    used_indices.push_back(i);
  }

  if (img_points.size() < 3) {
    throw std::runtime_error(fmt::format(
      "有效标定图不足（{} 张，至少需要 3 张，建议 20~30 张）", img_points.size()));
  }

  cv::Mat camera_matrix, distort_coeffs;
  std::vector<cv::Mat> rvecs, tvecs;
  auto criteria =
    cv::TermCriteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 100, DBL_EPSILON);
  const double calib_error = cv::calibrateCamera(
    obj_points, img_points, img_size, camera_matrix, distort_coeffs, rvecs, tvecs,
    cv::CALIB_FIX_K3, criteria);

  if (!std::isfinite(calib_error) || camera_matrix.empty()) {
    throw std::runtime_error("cv::calibrateCamera 失败，请检查标定图片质量与数量");
  }

  struct ViewError
  {
    int index;
    double mean_error;
  };
  std::vector<ViewError> view_errors;
  double error_sum = 0.0;
  std::size_t point_sum = 0;

  for (std::size_t i = 0; i < obj_points.size(); ++i) {
    std::vector<cv::Point2f> reprojected;
    cv::projectPoints(
      obj_points[i], rvecs[i], tvecs[i], camera_matrix, distort_coeffs, reprojected);

    double view_sum = 0.0;
    for (std::size_t j = 0; j < reprojected.size(); ++j)
      view_sum += cv::norm(img_points[i][j] - reprojected[j]);

    const double view_mean = view_sum / reprojected.size();
    view_errors.push_back({used_indices[i], view_mean});
    error_sum += view_sum;
    point_sum += reprojected.size();
  }

  const double mean_error = error_sum / static_cast<double>(point_sum);

  std::sort(
    view_errors.begin(), view_errors.end(),
    [](const ViewError & a, const ViewError & b) { return a.mean_error > b.mean_error; });

  fmt::print(
    "\n[intrinsics] 读取图片 {} 张，有效标定 {} 张，分辨率 {}x{}\n", seen, obj_points.size(),
    img_size.width, img_size.height);
  fmt::print("[intrinsics] 平均重投影误差: {:.4f} px（calibrateCamera 返回 {:.4f}）\n",
             mean_error, calib_error);
  fmt::print("[intrinsics] 误差最大的 5 张：\n");
  for (std::size_t i = 0; i < std::min<std::size_t>(5, view_errors.size()); ++i) {
    fmt::print(
      "  - {}.jpg: {:.4f} px\n", view_errors[i].index, view_errors[i].mean_error);
  }

  if (mean_error > 1.0) {
    fmt::print(
      stderr,
      "[warn] 重投影误差 > 1px：建议检查标定板/分辨率/模糊图，或重新采集 20~30 张多角度图片\n");
  } else if (mean_error > 0.5) {
    fmt::print(stderr, "[warn] 重投影误差 > 0.5px：一般可用，但建议优化采集后重标\n");
  } else {
    fmt::print("[ok] 内参重投影误差 < 0.5px，精度良好\n");
  }

  const auto camera_matrix_data = mat_to_vector(camera_matrix);
  const auto distort_coeffs_data = mat_to_vector(distort_coeffs);

  fmt::print("\n# 内参标定结果（请核对同一车辆的标定与运行配置）\n");
  fmt::print(
    "# 重投影误差: {:.4f}px（{} 张 {}x{}）\n", mean_error, obj_points.size(), img_size.width,
    img_size.height);
  fmt::print("camera_matrix: {}\n", yaml_flow(camera_matrix_data));
  fmt::print("distort_coeffs: {}\n\n", yaml_flow(distort_coeffs_data));

  return 0;
}

// ============================================================================
// 外参标定（handeye / robotworld 共用数据加载）
// ============================================================================
struct HandEyeData
{
  std::vector<double> R_gimbal2imubody;
  std::vector<cv::Mat> R_base2gripper_list;
  std::vector<cv::Mat> t_base2gripper_list;
  std::vector<cv::Mat> rvecs;
  std::vector<cv::Mat> tvecs;
  int jpg_count = 0;
  int valid_count = 0;
  double max_board_reproj_error = 0.0;
};

HandEyeData load_handeye_data(
  const std::string & config_path, const std::string & input_folder, bool show, bool robotworld,
  bool rotate_input)
{
  auto yaml = YAML::LoadFile(config_path);
  const calib::BoardSpec board = calib::load_board_spec(yaml);
  const auto R_gimbal2imubody = checked_vector(yaml, "R_gimbal2imubody", 9);
  const auto camera_matrix_data = checked_vector(yaml, "camera_matrix", 9);
  const auto distort_coeffs_data = checked_vector(yaml, "distort_coeffs", 5);

  const cv::Size pattern_size = board.pattern_size;
  Eigen::Matrix<double, 3, 3, Eigen::RowMajor> R_gimbal2imubody_eigen(
    R_gimbal2imubody.data());
  cv::Matx33d camera_matrix(camera_matrix_data.data());
  cv::Mat distort_coeffs(distort_coeffs_data);

  const auto board_points_xy = calib::make_board_points_xy(board);
  const auto board_points_yz =
    centers_3d_yz(pattern_size, static_cast<float>(board.spacing_mm));

  HandEyeData data;
  data.R_gimbal2imubody = R_gimbal2imubody;

  fmt::print(
    "[{}] 输入目录: {}，标定板: {}\n", robotworld ? "robotworld" : "handeye",
    input_folder, calib::board_description(board));

  for (int i = 1;; ++i) {
    const auto img_path = fmt::format("{}/{}.jpg", input_folder, i);
    if (!std::filesystem::exists(img_path)) break;
    ++data.jpg_count;

    const auto q_path = fmt::format("{}/{}.txt", input_folder, i);
    cv::Mat img = cv::imread(img_path);
    if (img.empty()) {
      fmt::print(stderr, "[warn] 无法读取图片，跳过: {}\n", img_path);
      continue;
    }
    if (!std::filesystem::exists(q_path)) {
      fmt::print(
        stderr,
        "[warn] {} 缺少四元数文件 {}，跳过（请用 capture_irayple 采集且不要加 -no-gimbal）\n",
        img_path, q_path);
      continue;
    }

    Eigen::Quaterniond q;
    try {
      q = read_q(q_path);
    } catch (const std::exception & e) {
      fmt::print(stderr, "[warn] {}，跳过 {}\n", e.what(), img_path);
      continue;
    }

    // io::Camera already rotates new captures. Only legacy raw images need conversion.
    if (rotate_input) cv::rotate(img, img, cv::ROTATE_180);
    std::vector<cv::Point2f> centers_2d;
    // FAST_CHECK rejects some valid low-light frames in offline calibration.
    const bool success = calib::detect_board(img, board, centers_2d, false);
    show_board_if_needed(img, pattern_size, centers_2d, success, show);
    if (!success) {
      fmt::print(stderr, "[warn] {} 未识别到标定板，跳过\n", img_path);
      continue;
    }

    // 与运行时完全一致：R_gimbal2world = R_gimbal2imubody^T * R(q) * R_gimbal2imubody
    const Eigen::Matrix3d R_imubody2imuabs = q.toRotationMatrix();
    const Eigen::Matrix3d R_gimbal2world =
      R_gimbal2imubody_eigen.transpose() * R_imubody2imuabs * R_gimbal2imubody_eigen;

    cv::Mat R_gimbal2world_cv;
    cv::eigen2cv(R_gimbal2world, R_gimbal2world_cv);

    cv::Vec3d rvec, tvec;
    const auto & board_points = robotworld ? board_points_yz : board_points_xy;
    // 标定离线运行，优先精度：IPPE 在平板上存在小偏差（合成精确数据也会引入 ~1cm 平移误差），
    // 改用 ITERATIVE + LM 精化可精确还原位姿。运行时自瞄 Solver 仍可用 IPPE 换速度。
    cv::solvePnP(
      board_points, centers_2d, camera_matrix, distort_coeffs, rvec, tvec, false,
      cv::SOLVEPNP_ITERATIVE);
    cv::solvePnPRefineLM(
      board_points, centers_2d, camera_matrix, distort_coeffs, rvec, tvec);

    if (!std::isfinite(rvec[0]) || !std::isfinite(tvec[0])) {
      fmt::print(stderr, "[warn] {} solvePnP 结果无效，跳过\n", img_path);
      continue;
    }

    // 顺带检查单张标定板 PnP 重投影误差，帮助筛掉拍糊/角点异常的图片
    std::vector<cv::Point2f> reprojected;
    cv::projectPoints(board_points, rvec, tvec, camera_matrix, distort_coeffs, reprojected);
    double view_error = 0.0;
    for (std::size_t j = 0; j < centers_2d.size(); ++j)
      view_error += cv::norm(centers_2d[j] - reprojected[j]);
    view_error /= static_cast<double>(centers_2d.size());
    data.max_board_reproj_error = std::max(data.max_board_reproj_error, view_error);

    cv::Mat R_calib_cv;
    if (robotworld) {
      Eigen::Matrix3d R_world2gimbal = R_gimbal2world.transpose();
      cv::eigen2cv(R_world2gimbal, R_calib_cv);
    } else {
      R_calib_cv = R_gimbal2world_cv;
    }

    data.R_base2gripper_list.emplace_back(R_calib_cv);
    data.t_base2gripper_list.emplace_back((cv::Mat_<double>(3, 1) << 0, 0, 0));
    data.rvecs.emplace_back(rvec);
    data.tvecs.emplace_back(tvec);
    ++data.valid_count;

    fmt::print(
      "[{}] [{:02d}] 有效：板重投影 {:.3f}px，tvec {:.1f}mm\n",
      robotworld ? "robotworld" : "handeye", i, view_error, cv::norm(tvec));
  }

  if (data.valid_count < 3) {
    throw std::runtime_error(fmt::format(
      "有效外参数据不足（有效 {} 组 / 图片 {} 张，至少需要 3 组，建议 15~30 组）",
      data.valid_count, data.jpg_count));
  }
  if (data.valid_count < 10) {
    fmt::print(
      stderr, "[warn] 有效外参数据只有 {} 组，建议 15~30 组且包含 pitch 变化\n",
      data.valid_count);
  }
  if (data.max_board_reproj_error > 1.0) {
    fmt::print(
      stderr,
      "[warn] 单张标定板 PnP 重投影误差最大值 {:.3f}px > 1px，建议检查模糊/错图\n",
      data.max_board_reproj_error);
  }

  return data;
}

void print_handeye_result(
  const std::vector<double> & R_gimbal2imubody, const cv::Mat & R_camera2gimbal,
  const cv::Mat & t_camera2gimbal, const std::vector<std::string> & extra_comments)
{
  const Eigen::Vector3d ypr = camera_mount_deviation(R_camera2gimbal);
  if (R_camera2gimbal.at<double>(2, 1) > 0) {
    fmt::print(stderr, "[warn] 图像向下轴指向云台上方。请核对内参、手眼照片与运行画面方向。\n");
  }
  const auto R_data = mat_to_vector(R_camera2gimbal);
  const auto t_data = mat_to_vector(t_camera2gimbal);

  fmt::print("\n# 外参标定结果（请核对同一车辆的标定与运行配置）\n");
  fmt::print("# 相机同理想情况的偏角: yaw{:.2f} pitch{:.2f} roll{:.2f} degree\n",
             ypr[0], ypr[1], ypr[2]);
  for (const auto & line : extra_comments) fmt::print("# {}\n", line);
  fmt::print("R_gimbal2imubody: {}\n", yaml_flow(R_gimbal2imubody));
  fmt::print("R_camera2gimbal: {}\n", yaml_flow(R_data));
  fmt::print("t_camera2gimbal: {}\n", yaml_flow(t_data));
  fmt::print("# |t_camera2gimbal| = {:.4f} m\n\n",
             std::sqrt(t_data[0] * t_data[0] + t_data[1] * t_data[1] + t_data[2] * t_data[2]));
}

int run_handeye(
  const std::string & config_path, const std::string & input_folder, bool show, bool rotate_input)
{
  const auto data = load_handeye_data(config_path, input_folder, show, false, rotate_input);

  cv::Mat R_camera2gimbal, t_camera2gimbal;
  cv::calibrateHandEye(
    data.R_base2gripper_list, data.t_base2gripper_list, data.rvecs, data.tvecs,
    R_camera2gimbal, t_camera2gimbal);
  t_camera2gimbal /= 1e3;  // mm -> m

  fmt::print(
    "\n[handeye] 使用 {} 组有效数据（图片 {} 张）\n", data.valid_count, data.jpg_count);
  print_handeye_result(data.R_gimbal2imubody, R_camera2gimbal, t_camera2gimbal, {});
  return 0;
}

int run_robotworld(
  const std::string & config_path, const std::string & input_folder, bool show, bool rotate_input)
{
  const auto data = load_handeye_data(config_path, input_folder, show, true, rotate_input);

  cv::Mat R_gimbal2camera, t_gimbal2camera;
  cv::Mat R_world2board, t_world2board;
  cv::calibrateRobotWorldHandEye(
    data.rvecs, data.tvecs, data.R_base2gripper_list, data.t_base2gripper_list, R_world2board,
    t_world2board, R_gimbal2camera, t_gimbal2camera);
  t_gimbal2camera /= 1e3;  // mm -> m
  t_world2board /= 1e3;    // mm -> m

  cv::Mat R_camera2gimbal, t_camera2gimbal;
  cv::Mat R_board2world, t_board2world;
  cv::transpose(R_gimbal2camera, R_camera2gimbal);
  cv::transpose(R_world2board, R_board2world);
  t_camera2gimbal = -R_camera2gimbal * t_gimbal2camera;
  t_board2world = -R_board2world * t_world2board;

  // 交叉验证信息：标定板到世界系原点（云台旋转轴）的水平距离与板偏角
  const double x = t_board2world.at<double>(0);
  const double y = t_board2world.at<double>(1);
  const double distance = std::sqrt(x * x + y * y);

  Eigen::Matrix3d R_board2world_eigen;
  cv::cv2eigen(R_board2world, R_board2world_eigen);
  const Eigen::Vector3d board_ypr = tools::eulers(R_board2world_eigen, 2, 1, 0) * 57.3;

  fmt::print(
    "\n[robotworld] 使用 {} 组有效数据（图片 {} 张）\n", data.valid_count, data.jpg_count);
  print_handeye_result(
    data.R_gimbal2imubody, R_camera2gimbal, t_camera2gimbal,
    {fmt::format("标定板到世界坐标系原点的水平距离: {:.2f} m（请用卷尺核对）", distance),
     fmt::format(
       "标定板同竖直摆放时的偏角: yaw{:.2f} pitch{:.2f} roll{:.2f} degree", board_ypr[0],
       board_ypr[1], board_ypr[2])});
  return 0;
}

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }

  const auto config_path = cli.get<std::string>("config-path");
  const auto input_folder = cli.get<std::string>("input-folder");
  const auto mode = cli.get<std::string>("mode");
  const bool show = cli.get<bool>("show");
  const bool rotate_input = cli.get<bool>("rotate-input-180");
  if (!cli.check()) {
    cli.printErrors();
    return 1;
  }
  if (rotate_input && mode == "intrinsics") {
    fmt::print(stderr, "--rotate-input-180 仅用于手眼数据\n");
    return 1;
  }
  if (rotate_input) fmt::print("旧手眼输入图像将旋转 180 度，原图保持不变。\n");

  try {
    if (mode == "intrinsics") return run_intrinsics(config_path, input_folder, show);
    if (mode == "handeye") return run_handeye(config_path, input_folder, show, rotate_input);
    if (mode == "robotworld") return run_robotworld(config_path, input_folder, show, rotate_input);
    throw std::runtime_error(
      fmt::format("未知 mode: {}（可选 intrinsics / handeye / robotworld）", mode));
  } catch (const std::exception & e) {
    fmt::print(stderr, "[calibrate_irayple] 错误: {}\n", e.what());
    return 1;
  }
}
