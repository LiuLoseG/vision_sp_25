#include <fmt/chrono.h>
#include <fmt/format.h>

#include <chrono>
#include <ctime>
#include <list>
#include <memory>
#include <opencv2/opencv.hpp>
#include <string>

#include "io/camera.hpp"
#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/detector.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/exiter.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

const std::string keys =
  "{help h usage ? |                             | 输出命令行参数说明}"
  "{@config-path   | configs/irayple_armor.yaml  | yaml配置文件的路径}"
  "{tradition t    | false                       | true=传统灯条+分类器；false=YOLO 模型}"
  "{image i        |                             | 离线模式：对指定图片检测并保存结果}"
  "{output o       | /tmp/armor_detect_image.png | 离线模式输出图片路径}";

std::string describe(const std::list<auto_aim::Armor> & armors)
{
  std::string text;
  for (const auto & armor : armors) {
    if (!text.empty()) text += ", ";
    text += fmt::format(
      "{}/{} {} conf={:.2f}", auto_aim::ARMOR_NAMES[armor.name],
      auto_aim::ARMOR_TYPES[armor.type], auto_aim::COLORS[armor.color], armor.confidence);
  }
  return text;
}

void draw_detections(
  cv::Mat & img, const std::list<auto_aim::Armor> & armors, double fps, double detect_ms,
  bool use_traditional)
{
  for (const auto & armor : armors) {
    if (armor.points.size() != 4) continue;

    std::vector<cv::Point> points(armor.points.begin(), armor.points.end());
    // 用最小外接旋转矩形画框，兼容传统法与 YOLO 不同的关键点顺序
    const cv::RotatedRect rect = cv::minAreaRect(points);
    cv::Point2f corners[4];
    rect.points(corners);
    for (int i = 0; i < 4; ++i) {
      cv::line(
        img, corners[i], corners[(i + 1) % 4], cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
    }
    for (const auto & p : points) {
      cv::circle(img, p, 4, cv::Scalar(0, 255, 255), -1, cv::LINE_AA);
    }

    const auto label = fmt::format(
      "{} {} {} {:.2f}", auto_aim::COLORS[armor.color], auto_aim::ARMOR_NAMES[armor.name],
      auto_aim::ARMOR_TYPES[armor.type], armor.confidence);
    const cv::Rect box = cv::boundingRect(points);
    int baseline = 0;
    const cv::Size text_size =
      cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, 0.7, 2, &baseline);
    const int y = std::max(box.y - 8, text_size.height + 8);
    cv::putText(
      img, label, {box.x, y}, cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 0, 0), 4, cv::LINE_AA);
    cv::putText(
      img, label, {box.x, y}, cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
  }

  const auto info = fmt::format(
    "FPS: {:.2f} | armors: {} | detect: {:.1f} ms | {}", fps, armors.size(), detect_ms,
    use_traditional ? "traditional" : "yolo");
  cv::putText(
    img, info, {12, 32}, cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 0, 0), 4, cv::LINE_AA);
  cv::putText(
    img, info, {12, 32}, cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
}

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }

  auto config_path = cli.get<std::string>(0);
  const bool use_tradition = cli.get<bool>("tradition");
  const bool image_mode = cli.has("image");

  tools::Exiter exiter;

  // 只构造选中的后端，避免传统模式还要加载 YOLO/OpenVINO 模型
  std::unique_ptr<auto_aim::Detector> detector;
  std::unique_ptr<auto_aim::YOLO> yolo;
  if (use_tradition) {
    detector = std::make_unique<auto_aim::Detector>(config_path, false);
  } else {
    yolo = std::make_unique<auto_aim::YOLO>(config_path, false);
  }

  auto detect = [&](const cv::Mat & image, int frame_count) {
    return use_tradition ? detector->detect(image, frame_count)
                         : yolo->detect(image, frame_count);
  };

  if (image_mode) {
    const auto image_path = cli.get<std::string>("image");
    cv::Mat img = cv::imread(image_path);
    if (img.empty()) {
      tools::logger()->warn("无法读取图片: {}", image_path);
      return 1;
    }
    const auto t0 = std::chrono::steady_clock::now();
    auto armors = detect(img, 0);
    const double detect_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    tools::logger()->info(
      "离线检测 armors={} ({:.1f}ms) {}", armors.size(), detect_ms, describe(armors));
    draw_detections(img, armors, 0.0, detect_ms, use_tradition);
    const auto output_path = cli.get<std::string>("output");
    cv::imwrite(output_path, img);
    tools::logger()->info("结果已保存: {}", output_path);
    return 0;
  }

  io::Camera camera(config_path);

  cv::Mat img;
  std::chrono::steady_clock::time_point timestamp;
  auto last_stamp = std::chrono::steady_clock::now();
  double display_fps = 0.0;
  int frame_count = 0;
  int last_armor_count = -1;
  // imshow 在软件渲染下开销随像素数增长：半尺寸显示（1280x1024 → 640x512）可省 ~15ms/帧
  constexpr double kDisplayScale = 0.5;
  cv::Mat display;

  // 使用精简窗口（WINDOW_GUI_NORMAL）：去掉 OpenCV Qt 工具栏/状态栏，
  // 避免高 DPI 下工具栏撑出 1200+ 宽的白色空白区与文字截断。
  cv::namedWindow(
    "armor detection", cv::WINDOW_NORMAL | cv::WINDOW_GUI_NORMAL | cv::WINDOW_KEEPRATIO);
  cv::resizeWindow("armor detection", 640, 512);

  while (!exiter.exit()) {
    camera.read(img, timestamp);
    if (img.empty()) continue;

    const auto dt = tools::delta_time(timestamp, last_stamp);
    last_stamp = timestamp;
    const double fps = dt > 0 ? 1.0 / dt : 0.0;
    display_fps = display_fps <= 0.0 ? fps : display_fps * 0.8 + fps * 0.2;

    const auto t0 = std::chrono::steady_clock::now();
    auto armors = detect(img, frame_count);
    const double detect_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();

    if (!armors.empty()) {
      tools::logger()->info(
        "armors={} ({:.1f}ms) {}", armors.size(), detect_ms, describe(armors));
      last_armor_count = static_cast<int>(armors.size());
    } else if (last_armor_count != 0) {
      tools::logger()->info("armors=0");
      last_armor_count = 0;
    }

    cv::resize(img, display, cv::Size(), kDisplayScale, kDisplayScale, cv::INTER_LINEAR);
    auto display_armors = armors;
    for (auto & armor : display_armors) {
      for (auto & p : armor.points) p *= static_cast<float>(kDisplayScale);
    }
    draw_detections(display, display_armors, display_fps, detect_ms, use_tradition);
    cv::imshow("armor detection", display);
    cv::setWindowTitle(
      "armor detection",
      fmt::format(
        "armor detection - {:.2f} fps, {} armors (press q to quit)", display_fps,
        armors.size()));
    const int key = cv::waitKey(1);
    if (key == 'q' || key == 27) break;
    if (key == 's') {
      const auto path = fmt::format(
        "/tmp/armor_detect_{:%Y%m%d_%H%M%S}.png", std::chrono::system_clock::now());
      cv::Mat annotated = img.clone();
      draw_detections(annotated, armors, display_fps, detect_ms, use_tradition);
      cv::imwrite(path, annotated);
      tools::logger()->info("截图已保存: {}", path);
    }
    ++frame_count;
  }

  return 0;
}