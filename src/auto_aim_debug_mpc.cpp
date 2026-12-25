#include <fmt/core.h>

#include <atomic>
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>
#include <thread>

#include "io/camera.hpp"
#include "io/gimbal/gimbal.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/exiter.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/plotter.hpp"
#include "tools/thread_safe_queue.hpp"

using namespace std::chrono_literals;

const std::string keys =
  "{help h usage ? |                        | 输出命令行参数说明}"
  "{@config-path   | configs/sentry.yaml | 位置参数，yaml配置文件路径 }"
  "{no-control     | false             | 只观测和显示，不向云台发送控制帧 }";

namespace
{
using Quad = std::vector<cv::Point2f>;

cv::Point2f center(const Quad & q)
{
  return (q[0] + q[1] + q[2] + q[3]) * 0.25F;
}

// Preserve the detector's TL, TR, BR, BL correspondence. Reordering here
// would mask an upside-down camera frame.
double corner_rms(const Quad & a, const Quad & b)
{
  double sum = 0;
  for (int i = 0; i < 4; ++i) {
    const auto d = a[i] - b[i];
    sum += d.dot(d);
  }
  return std::sqrt(sum / 4.0);
}

void draw_reprojection(
  cv::Mat & img, const auto_aim::Solver & solver, const auto_aim::Target & target,
  const std::list<auto_aim::Armor> & armors, const std::optional<Eigen::Vector4d> & aim,
  bool debug, bool log_frame, int frame, const std::string & state)
{
  const auto project = [&](const Eigen::Vector4d & pose) {
    return solver.reproject_armor(pose.head<3>(), pose[3], target.armor_type, target.name);
  };
  const auto poses = target.armor_xyza_list();
  const auto id = target.last_id;
  if (id < 0 || id >= static_cast<int>(poses.size())) return;
  const auto tracked = project(poses[id]);
  for (int i = 0; i < static_cast<int>(poses.size()); ++i) {
    if (i != id) tools::draw_points(img, project(poses[i]), {255, 255, 0}, 1);
  }
  tools::draw_points(img, tracked, {0, 255, 0}, 3);
  const auto predicted = aim ? project(*aim) : Quad{};

  // One line per observation so metrics from different plates cannot mix.
  int observation = 0;
  for (const auto & armor : armors) {
    if (armor.name != target.name || armor.type != target.armor_type || armor.points.size() != 4)
      continue;
    tools::draw_points(img, armor.points, {0, 255, 255}, 1);
    if (!debug) continue;
    const auto & object = auto_aim::Solver::armor_points(armor.type);
    cv::Vec3d rvec, tvec;
    if (!cv::solvePnP(object, armor.points, solver.camera_matrix(), solver.distort_coeffs(),
                      rvec, tvec, false, cv::SOLVEPNP_IPPE) || !(tvec[2] > 0)) continue;
    Quad fit;
    cv::projectPoints(object, rvec, tvec, solver.camera_matrix(), solver.distort_coeffs(), fit);
    for (const auto & pt : fit) tools::draw_point(img, pt, {255, 0, 255}, 2);
    if (!log_frame) continue;
    cv::Mat rotation;
    cv::Rodrigues(rvec, rotation);
    Eigen::Matrix3d camera_rotation;
    cv::cv2eigen(rotation, camera_rotation);
    const Eigen::Matrix3d world_rotation =
      solver.R_gimbal2world() * solver.R_camera2gimbal() * camera_rotation;
    const auto ypr = tools::eulers(world_rotation, 2, 1, 0);
    const auto measured = center(armor.points);
    const auto aim_error = predicted.empty() ? std::numeric_limits<double>::quiet_NaN()
                                             : cv::norm(center(predicted) - measured);
    tools::logger()->info(
      "[ReprojDbg] id={} tracked center={:.1f}px aim center={:.1f}px tracked quad RMS={:.1f}px "
      "full-PnP RMS={:.2f}px PnP-world-ypr=({:.3f},{:.3f},{:.3f})rad model-yaw={:.3f} "
      "det=({:.0f},{:.0f}) frame={} observation={} state={}",
      id, cv::norm(center(tracked) - measured), aim_error, corner_rms(tracked, armor.points),
      corner_rms(fit, armor.points), ypr[0], ypr[1], ypr[2], poses[id][3], measured.x,
      measured.y, frame, observation++, state);
  }
  if (!predicted.empty()) tools::draw_points(img, predicted, {0, 0, 255}, 1);
}
}  // namespace

int main(int argc, char * argv[])
{
  tools::Exiter exiter;
  tools::Plotter plotter;

  cv::CommandLineParser cli(argc, argv, keys);
  auto config_path = cli.get<std::string>(0);
  if (cli.has("help") || config_path.empty()) {
    cli.printMessage();
    return 0;
  }

  const bool no_control = cli.get<bool>("no-control");

  if (!cli.check()) {
    cli.printErrors();
    return 1;
  }
  io::Gimbal gimbal(config_path);
  io::Camera camera(config_path);

  auto_aim::YOLO yolo(config_path, false);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Planner planner(config_path);

  // Keep the images at sensor resolution even on a HiDPI Qt desktop.
  setenv("QT_AUTO_SCREEN_SCALE_FACTOR", "0", 1);
  setenv("QT_SCALE_FACTOR", "1", 1);
  const int win_flags = cv::WINDOW_AUTOSIZE | cv::WINDOW_GUI_NORMAL;
  cv::namedWindow("detection", win_flags);
  cv::namedWindow("reprojection", win_flags);
  cv::moveWindow("detection", 0, 40);
  cv::moveWindow("reprojection", 1260, 40);

  tools::ThreadSafeQueue<std::optional<auto_aim::Target>, true> target_queue(1);
  target_queue.push(std::nullopt);

  std::atomic<bool> quit = false;
  auto plan_thread = std::thread([&]() {
    auto t0 = std::chrono::steady_clock::now();
    uint16_t last_bullet_count = 0;
    bool last_control = false;
    std::ofstream csv;
    if (const char * path = std::getenv("SP_MON_CSV")) {
      csv.open(path);
      if (csv)
        tools::logger()->info("[Monitor] 记录 MPC 输出到 {}", path);
    }

    while (!quit) {
      auto target = target_queue.front();
      auto gs = gimbal.state();
      auto plan = planner.plan(target, gs.bullet_speed);

      if (!no_control) {
        gimbal.send(
          plan.control, plan.fire, plan.yaw, plan.yaw_vel, plan.yaw_acc, plan.pitch, plan.pitch_vel,
          plan.pitch_acc);
      }

      if (plan.control != last_control) {
        if (plan.control) {
          tools::logger()->info(
            no_control ? "[AutoAim] 目标已确认（只观测）: yaw={:.3f} pitch={:.3f} fire={}"
                       : "[AutoAim] 目标已确认，下发云台目标数据: yaw={:.3f} pitch={:.3f} fire={}",
            plan.yaw, plan.pitch, plan.fire ? 1 : 0);
        } else {
          tools::logger()->info("[AutoAim] 无有效目标，停止下发控制 (mode=0)");
        }
        last_control = plan.control;
      }

      auto fired = gs.bullet_count > last_bullet_count;
      last_bullet_count = gs.bullet_count;

      nlohmann::json data;
      data["t"] = tools::delta_time(std::chrono::steady_clock::now(), t0);

      data["gimbal_yaw"] = gs.yaw;
      data["gimbal_yaw_vel"] = gs.yaw_vel;
      data["gimbal_pitch"] = gs.pitch;
      data["gimbal_pitch_vel"] = gs.pitch_vel;

      data["target_yaw"] = plan.target_yaw;
      data["target_pitch"] = plan.target_pitch;

      data["plan_yaw"] = plan.yaw;
      data["plan_yaw_vel"] = plan.yaw_vel;
      data["plan_yaw_acc"] = plan.yaw_acc;

      data["plan_pitch"] = plan.pitch;
      data["plan_pitch_vel"] = plan.pitch_vel;
      data["plan_pitch_acc"] = plan.pitch_acc;

      data["fire"] = plan.fire ? 1 : 0;
      data["center_aim"] = plan.center_aim ? 1 : 0;
      data["fired"] = fired ? 1 : 0;

      if (target.has_value()) {
        data["target_z"] = target->ekf_x()[4];   //z
        data["target_vz"] = target->ekf_x()[5];  //vz
        const auto x = target->ekf_x();
        data["target_x"] = x[0];
        data["target_vx"] = x[1];
        data["target_y"] = x[2];
        data["target_vy"] = x[3];
        data["target_a"] = x[6];
        data["target_r"] = x[8];
        data["target_l"] = x[9];
        data["target_h"] = x[10];
        data["last_id"] = target->last_id;
      }

      if (target.has_value()) {
        data["w"] = target->ekf_x()[7];
      } else {
        data["w"] = 0.0;
      }

      plotter.plot(data);
      if (csv.is_open()) csv << data.dump() << '\n';

      std::this_thread::sleep_for(10ms);
    }
  });

  cv::Mat img;
  std::chrono::steady_clock::time_point t;
  std::string last_tracker_state = "lost";
  auto last_tracker_log = std::chrono::steady_clock::now() - 5s;
  auto last_reprojection_log = std::chrono::steady_clock::now() - 2s;

  const bool debug = std::getenv("SP_REPROJ_DEBUG") != nullptr;
  int frame = 0, last_frame = 0;
  double fps = 0.0;
  auto last_update = std::chrono::steady_clock::now();
  while (!exiter.exit()) {
    camera.read(img, t);
    auto q = gimbal.q(t);

    solver.set_R_gimbal2world(q);
    auto armors = yolo.detect(img, ++frame);
    const auto now = std::chrono::steady_clock::now();
    if (now - last_update >= 1s) {
      fps = (frame - last_frame) / std::chrono::duration<double>(now - last_update).count();
      last_frame = frame;
      last_update = now;
    }
    const auto status = fmt::format("#{}  {:.1f} FPS{}", frame, fps, no_control ? "  OBSERVE" : "");
    auto detection = img.clone();
    tools::draw_text(detection, status, {12, 30}, {255, 255, 255}, 0.7);
    for (const auto & armor : armors) {
      tools::draw_points(detection, armor.points, {0, 255, 0});
      const auto label = fmt::format(
        "{:.2f} {} {} {}", armor.confidence, auto_aim::COLORS[armor.color],
        auto_aim::ARMOR_NAMES[armor.name], auto_aim::ARMOR_TYPES[armor.type]);
      tools::draw_text(detection, label, armor.center + cv::Point2f(0, -32), {0, 255, 0}, 0.7);
    }
    cv::imshow("detection", detection);
    auto targets = tracker.track(armors, t);
    const auto tracker_state = tracker.state();
    if (tracker_state != last_tracker_state) {
      const auto now = std::chrono::steady_clock::now();
      // temp_lost <-> tracking 抖动时限制日志频率，避免刷屏
      if (tracker_state == "lost" || now - last_tracker_log > 1s) {
        tools::logger()->info("[Tracker] state: {} -> {}", last_tracker_state, tracker_state);
        last_tracker_log = now;
      }
      last_tracker_state = tracker_state;
    }
    if (!targets.empty())
      target_queue.push(targets.front());
    else
      target_queue.push(std::nullopt);

    if (!targets.empty()) {
      const bool log_frame = debug && now - last_reprojection_log >= 1s;
      if (log_frame) last_reprojection_log = now;
      draw_reprojection(img, solver, targets.front(), armors, planner.debug_xyza_snapshot(),
                        debug, log_frame, frame, tracker_state);
    }
    tools::draw_text(img, status + "  " + tracker_state, {12, 30}, {255, 255, 255}, 0.7);
    tools::draw_text(
      img, std::string("green=tracked  yellow=detected  cyan=other model  red=prediction") +
             (debug ? "  magenta=PnP corners" : ""),
      {12, 60}, {255, 255, 255}, 0.65);
    cv::imshow("reprojection", img);
    auto key = cv::waitKey(1);
    if (key == 'q') break;
  }

  quit = true;
  if (plan_thread.joinable()) plan_thread.join();
  if (!no_control) gimbal.send(false, false, 0, 0, 0, 0, 0, 0);

  return 0;
}
