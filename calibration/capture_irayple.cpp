#include <fmt/core.h>
#include <fmt/format.h>
#include <yaml-cpp/yaml.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <memory>
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

#include "calibration/board_detect.hpp"
#include "io/camera.hpp"
#include "io/gimbal/gimbal.hpp"
#include "tools/exiter.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

// iRAYPLE + MC02 专用标定数据采集程序
// - 图像来自 io::Camera（configs/calibration_irayple.yaml 的 irayple 配置）
// - 四元数来自 io::Gimbal（MC02 串口 0x5A 协议，与 standard_mpc 同一来源）
// - 手动模式：窗口内按 s 保存 i.jpg + i.txt（txt 顺序 w x y z）；按 q / Esc 退出
// - 自动模式（--auto-capture=true）：识别到圆点板且位姿变化足够时自动保存，
//   达到 --max-images 后退出；适合后台/无人值守采集
// - --no-gimbal=true 时只采图（仅内参标定可用），不要求连接 MC02
// - --no-display=true 时不显示窗口

const std::string keys =
  "{help h usage ? |                                   | 输出命令行参数说明}"
  "{config-path c  | configs/calibration_irayple.yaml | yaml 配置文件路径 }"
  "{output-folder o| assets/img_irayple_calib          | 输出文件夹路径 }"
  "{no-gimbal n    | false                             | true=只采图，不读 MC02 四元数（仅内参标定用）}"
  "{auto-capture a | false                             | true=自动采集：识别到圆点板且位姿变化足够时自动保存}"
  "{max-images     | 0                                 | 自动模式最多保存张数（0=不自动退出）}"
  "{interval       | 800                               | 自动模式两次保存的最小间隔（ms）}"
  "{min-move       | 12.0                              | 自动模式判定位姿变化的最小平均点位移（px）}"
  "{no-display     | false                             | true=不显示 OpenCV 窗口}"
  "{display-scale  | 0.25                              | 预览窗口缩放比例，不影响保存图像}"
  "{preview-path   |                                   | 可选：周期性把最新帧写到该路径（如 /tmp/calib_preview.jpg）}";

int find_next_index(const std::string & output_folder)
{
  for (int i = 1;; ++i) {
    const auto img_path = fmt::format("{}/{}.jpg", output_folder, i);
    if (!std::filesystem::exists(img_path)) return i;
  }
}

void write_q(const std::string & q_path, const Eigen::Quaterniond & q)
{
  std::ofstream q_file(q_path);
  if (!q_file.is_open()) throw std::runtime_error(fmt::format("无法写入 {}", q_path));
  const auto & xyzw = q.coeffs();
  // 输出顺序为 w x y z，与 calibrate_irayple / 原 calibrate_handeye 的 read_q 一致
  q_file << fmt::format("{:.9f} {:.9f} {:.9f} {:.9f}\n", xyzw[3], xyzw[0], xyzw[1], xyzw[2]);
}

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }

  const auto config_path = cli.get<std::string>("config-path");
  const auto output_folder = cli.get<std::string>("output-folder");
  const bool no_gimbal = cli.get<bool>("no-gimbal");
  const bool auto_capture = cli.get<bool>("auto-capture");
  const int max_images = cli.get<int>("max-images");
  const int interval_ms = cli.get<int>("interval");
  const double min_move = cli.get<double>("min-move");
  const bool no_display = cli.get<bool>("no-display");
  const double display_scale = cli.get<double>("display-scale");
  const std::string preview_path = cli.get<std::string>("preview-path");

  try {
    if (!auto_capture && no_display) {
      throw std::runtime_error(
        "手动模式需要显示窗口；后台采集请使用 --auto-capture=true --no-display=true");
    }
    if (interval_ms < 0) throw std::runtime_error("--interval 必须 >= 0");
    if (min_move < 0) throw std::runtime_error("--min-move 必须 >= 0");
    if (!(display_scale > 0.0 && display_scale <= 1.0))
      throw std::runtime_error("--display-scale 必须在 (0,1] 范围内");

    auto yaml = YAML::LoadFile(config_path);
    const calib::BoardSpec board = calib::load_board_spec(yaml);

    std::filesystem::create_directories(output_folder);

    tools::Exiter exiter;
    io::Camera camera(config_path);

    std::unique_ptr<io::Gimbal> gimbal;
    if (!no_gimbal) {
      gimbal = std::make_unique<io::Gimbal>(config_path);
    } else {
      tools::logger()->warn(
        "已启用 -no-gimbal：只保存 jpg，不保存四元数 txt。仅适用于内参标定；"
        "手眼外参标定需要 MC02 四元数。");
    }

    tools::logger()->info(
      "iRAYPLE 标定采集：{}，输出目录 {}", calib::board_description(board), output_folder);
    if (auto_capture) {
      tools::logger()->info(
        "自动采集模式：max_images={} interval={}ms min_move={:.1f}px；"
        "识别到标定板且位姿变化足够时自动保存",
        max_images, interval_ms, min_move);
    } else {
      tools::logger()->info("窗口内按 s 保存（需识别到标定板），按 q / Esc 退出");
    }

    if (!no_display) {
      cv::namedWindow(
        "iRAYPLE calibration capture", cv::WINDOW_NORMAL | cv::WINDOW_GUI_NORMAL |
                                          cv::WINDOW_KEEPRATIO);
      cv::resizeWindow("iRAYPLE calibration capture", 640, 512);
    }

    int next_index = find_next_index(output_folder);
    int saved_count = 0;
    auto last_stamp = std::chrono::steady_clock::now();
    double display_fps = 0.0;

    // 自动模式状态：上一次保存时的圆心位置与时间
    std::vector<cv::Point2f> last_saved_centers;
    bool has_saved = false;
    std::chrono::steady_clock::time_point last_save_time;
    std::chrono::steady_clock::time_point last_status_log =
      std::chrono::steady_clock::now() - std::chrono::seconds(1);
    bool has_preview = false;
    std::chrono::steady_clock::time_point last_preview_time;

    cv::Mat img;
    std::chrono::steady_clock::time_point timestamp;

    while (!exiter.exit()) {
      camera.read(img, timestamp);
      if (img.empty()) continue;

      const double dt = tools::delta_time(timestamp, last_stamp);
      last_stamp = timestamp;
      const double fps = dt > 0 ? 1.0 / dt : 0.0;
      display_fps = display_fps <= 0.0 ? fps : display_fps * 0.8 + fps * 0.2;

      Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
      bool has_q = false;
      if (gimbal) {
        q = gimbal->q(timestamp);
        has_q = true;
      }

      std::vector<cv::Point2f> centers_2d;
      const bool found = calib::detect_board(img, board, centers_2d);

      // 标定板在画面中太小/太远时，角点定位和内参标定质量都会变差
      bool large_enough = false;
      if (found) {
        const cv::Rect bbox = cv::boundingRect(centers_2d);
        large_enough = bbox.width >= 0.15 * img.cols && bbox.height >= 0.15 * img.rows;
      }
      const bool usable = found && large_enough;

      // 与上次保存时的平均圆心位移（px），用于自动模式避开原地重复拍摄
      double movement = -1.0;
      if (usable && !last_saved_centers.empty() &&
          centers_2d.size() == last_saved_centers.size()) {
        double sum = 0.0;
        for (std::size_t i = 0; i < centers_2d.size(); ++i)
          sum += cv::norm(centers_2d[i] - last_saved_centers[i]);
        movement = sum / static_cast<double>(centers_2d.size());
      } else if (usable) {
        movement = 1e9;  // 首次识别或点数变化，视为可拍
      }

      int key = -1;
      if (!no_display) {
        cv::Mat display = img.clone();
        if (found) cv::drawChessboardCorners(display, board.pattern_size, centers_2d, true);

        tools::draw_text(
          display, fmt::format("FPS: {:.1f}", display_fps), {24, 40}, {0, 255, 0}, 0.8);
        tools::draw_text(
          display,
          fmt::format(
            "board {}x{}: {} | saved: {}", board.pattern_size.width,
            board.pattern_size.height,
            !found ? "not found" : (large_enough ? "FOUND" : "too small"), saved_count),
          {24, 78}, usable ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255), 0.8);

        if (has_q) {
          const Eigen::Vector3d ypr = tools::eulers(q, 2, 1, 0) * 57.3;
          tools::draw_text(
            display,
            fmt::format("yaw {:.2f}  pitch {:.2f}  roll {:.2f} (q)", ypr[0], ypr[1], ypr[2]),
            {24, 116}, {0, 255, 255}, 0.8);
        } else {
          tools::draw_text(
            display, "MC02 quaternion disabled (images only)", {24, 116}, {0, 180, 255}, 0.8);
        }
        tools::draw_text(
          display,
          auto_capture
            ? fmt::format(
                "auto: saved {}/{}  move {:.1f}px  |  q / Esc: quit", saved_count, max_images,
                movement)
            : std::string("s: save  |  q / Esc: quit"),
          {24, 154}, {255, 255, 255}, 0.8);

        cv::Mat resized;
        cv::resize(display, resized, {}, display_scale, display_scale);
        cv::imshow("iRAYPLE calibration capture", resized);
        key = cv::waitKey(1);
        if (key == 'q' || key == 27) break;
      }

      // 可选：周期性写出最新预览帧，便于远程/后台确认当前画面
      if (!preview_path.empty()) {
        const auto now = std::chrono::steady_clock::now();
        if (!has_preview || now - last_preview_time >= std::chrono::milliseconds(500)) {
          cv::imwrite(preview_path, img);
          last_preview_time = now;
          has_preview = true;
        }
      }

      bool should_save = false;
      if (auto_capture) {
        const auto now = std::chrono::steady_clock::now();
        const bool moved = !has_saved || movement >= min_move;
        const bool interval_ok =
          !has_saved || (now - last_save_time) >= std::chrono::milliseconds(interval_ms);
        should_save = usable && moved && interval_ok;

        if (now - last_status_log >= std::chrono::seconds(1)) {
          last_status_log = now;
          if (!found) {
            tools::logger()->info("[auto] 等待识别标定板... saved={}/{}", saved_count, max_images);
          } else if (!large_enough) {
            tools::logger()->info(
              "[auto] 标定板在画面中太小，请靠近一些... saved={}/{}", saved_count, max_images);
          } else if (!moved) {
            tools::logger()->info(
              "[auto] 已识别，请移动/转动到新位置（当前位移 {:.1f}px < {:.1f}px）saved={}/{}",
              movement, min_move, saved_count, max_images);
          } else if (!interval_ok) {
            tools::logger()->info(
              "[auto] 位姿已变化 {:.1f}px，等待间隔... saved={}/{}", movement, saved_count,
              max_images);
          }
        }
      } else if (key == 's') {
        if (!found) {
          tools::logger()->warn(
            "未识别到 {}x{} 标定板，本帧不保存", board.pattern_size.width,
            board.pattern_size.height);
          continue;
        }
        if (!large_enough) {
          tools::logger()->warn("标定板在画面中太小，请靠近一些再保存");
          continue;
        }
        should_save = true;
      }

      if (!should_save) continue;

      const auto img_path = fmt::format("{}/{}.jpg", output_folder, next_index);
      const auto q_path = fmt::format("{}/{}.txt", output_folder, next_index);
      if (!cv::imwrite(img_path, img)) {
        tools::logger()->error("保存图片失败: {}", img_path);
        continue;
      }
      if (gimbal) {
        write_q(q_path, q);
      }
      tools::logger()->info(
        "[{}] 已保存 {}{}{}", next_index, img_path,
        gimbal ? fmt::format(" + {}", q_path) : "",
        auto_capture ? fmt::format("（auto, move={:.1f}px）", movement) : "");
      ++next_index;
      ++saved_count;

      last_saved_centers = centers_2d;
      has_saved = true;
      last_save_time = std::chrono::steady_clock::now();

      if (auto_capture && max_images > 0 && saved_count >= max_images) {
        tools::logger()->info("自动采集完成：已保存 {} 张，目录 {}", saved_count, output_folder);
        break;
      }
    }

    tools::logger()->info("退出采集，本次保存 {} 张，目录 {}", saved_count, output_folder);
    return 0;
  } catch (const std::exception & e) {
    fmt::print(stderr, "[capture_irayple] 错误: {}\n", e.what());
    return 1;
  }
}
