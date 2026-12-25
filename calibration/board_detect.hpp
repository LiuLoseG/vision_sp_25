#ifndef CALIBRATION__BOARD_DETECT_HPP
#define CALIBRATION__BOARD_DETECT_HPP

#include <fmt/format.h>
#include <yaml-cpp/yaml.h>

#include <opencv2/opencv.hpp>
#include <stdexcept>
#include <string>
#include <vector>

namespace calib
{
// 标定板规格：
//   circles    : 对称圆点板，pattern_cols × pattern_rows 个圆，间距 center_distance_mm
//   chessboard : 棋盘格，pattern_cols × pattern_rows 个【内角点】，方格边长 square_size_mm
struct BoardSpec
{
  std::string type = "circles";
  cv::Size pattern_size{10, 7};
  double spacing_mm = 40.0;
};

inline BoardSpec load_board_spec(const YAML::Node & yaml)
{
  BoardSpec spec;
  spec.type = yaml["pattern_type"] ? yaml["pattern_type"].as<std::string>() : "circles";
  if (spec.type != "circles" && spec.type != "chessboard") {
    throw std::runtime_error(
      fmt::format("不支持的 pattern_type: {}（可选 circles / chessboard）", spec.type));
  }
  const int cols = yaml["pattern_cols"] ? yaml["pattern_cols"].as<int>() : 10;
  const int rows = yaml["pattern_rows"] ? yaml["pattern_rows"].as<int>() : 7;
  if (cols <= 2 || rows <= 2) {
    throw std::runtime_error(
      fmt::format("标定板 pattern_cols/rows 无效: {}x{}", cols, rows));
  }
  spec.pattern_size = cv::Size(cols, rows);

  if (spec.type == "chessboard") {
    spec.spacing_mm =
      yaml["square_size_mm"] ? yaml["square_size_mm"].as<double>()
                             : (yaml["center_distance_mm"] ? yaml["center_distance_mm"].as<double>() : 40.0);
  } else {
    spec.spacing_mm = yaml["center_distance_mm"] ? yaml["center_distance_mm"].as<double>() : 40.0;
  }
  if (spec.spacing_mm <= 0.0) throw std::runtime_error("标定板间距/方格尺寸必须为正数");
  return spec;
}

// 检测标定板，返回按行优先排列的角点/圆心坐标
inline bool detect_board(
  const cv::Mat & img, const BoardSpec & spec, std::vector<cv::Point2f> & centers,
  bool fast_check = true)
{
  centers.clear();
  if (spec.type == "chessboard") {
    cv::Mat gray;
    if (img.channels() == 3)
      cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
    else
      gray = img;

    // FAST_CHECK rejects frames that clearly do not contain a chessboard before
    // running the expensive full detector. It preserves the full-resolution
    // corner refinement on accepted frames.
    const int flags =
      cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE |
      (fast_check ? cv::CALIB_CB_FAST_CHECK : 0);
    const bool found = cv::findChessboardCorners(gray, spec.pattern_size, centers, flags);
    if (found) {
      cv::cornerSubPix(
        gray, centers, cv::Size(11, 11), cv::Size(-1, -1),
        cv::TermCriteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 30, 0.001));
    }
    return found;
  }

  return cv::findCirclesGrid(
    img, spec.pattern_size, centers, cv::CALIB_CB_SYMMETRIC_GRID);
}

// 生成标定板坐标系下的 3D 点（XY 平面，z=0，行优先；单位 mm）
inline std::vector<cv::Point3f> make_board_points_xy(const BoardSpec & spec)
{
  std::vector<cv::Point3f> points;
  points.reserve(static_cast<std::size_t>(spec.pattern_size.width * spec.pattern_size.height));
  for (int i = 0; i < spec.pattern_size.height; ++i) {
    for (int j = 0; j < spec.pattern_size.width; ++j) {
      points.emplace_back(
        static_cast<float>(j * spec.spacing_mm),
        static_cast<float>(i * spec.spacing_mm), 0.0f);
    }
  }
  return points;
}

// 棋盘格/圆点板的描述文字
inline std::string board_description(const BoardSpec & spec)
{
  if (spec.type == "chessboard") {
    return fmt::format(
      "棋盘格，{}x{} 内角点，方格 {} mm", spec.pattern_size.width,
      spec.pattern_size.height, spec.spacing_mm);
  }
  return fmt::format(
    "圆点板，{}x{} 圆点，圆心距 {} mm", spec.pattern_size.width,
    spec.pattern_size.height, spec.spacing_mm);
}

}  // namespace calib

#endif  // CALIBRATION__BOARD_DETECT_HPP
