// 用 rm_aim_sim 自瞄仿真器（Godot）跑 MPC(tinympc) 自瞄调试入口。
//
// 与 src/auto_aim_debug_mpc.cpp 的差别只在“相机输入”和“云台通信”：
//   io::SimClient 通过 /dev/shm/rm_aim_sim_<channel>/ 收图像/姿态、下发云台指令。
// 检测、PnP/UVL 跟踪、MPC 规划、重投影可视化全部复用本仓库 auto_aim 模块。
//
// 用法：
//   ./build/auto_aim_debug_mpc_sim configs/sim.yaml            # 一直跑
//   ./build/auto_aim_debug_mpc_sim configs/sim.yaml --duration=20 --show
//   ./build/auto_aim_debug_mpc_sim configs/sim.yaml --channel=default --no-fire
//
// 注意：仿真器窗口必须可见（被遮挡时 rm_aim_sim 会读回空白纹理，等价于没有目标）。

#include <fmt/core.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <list>
#include <memory>
#include <optional>
#include <thread>
#include <vector>

#include <Eigen/Dense>
#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>

#include "io/command.hpp"
#include "io/sim/sim_client.hpp"
#include "io/sim/sim_time_mapper.hpp"
#include "tasks/auto_aim/detector.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/target.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/exiter.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/plotter.hpp"

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

const std::string keys =
  "{help h usage ? |                   | 输出命令行参数说明}"
  "{@config-path   | configs/sim.yaml  | 位置参数，yaml配置文件路径 }"
  "{channel        |                   | 覆盖 yaml 中的 sim.channel }"
  "{show           |                   | 打开重投影/检测窗口（需要图形环境）}"
  "{no-fire        |                   | 只跟踪不发弹 }"
  "{duration       | 0                 | 运行时长（秒），0 表示一直运行 }";

namespace
{
using io::SimTimeMapper;

std::vector<double> numbers(const nlohmann::json & node, const char * key, std::size_t expected)
{
  const auto it = node.find(key);
  if (it == node.end() || !it->is_array() || it->size() != expected)
    throw std::runtime_error(std::string("仿真元数据缺少字段: ") + key);
  return it->get<std::vector<double>>();
}

// 跟踪状态 -> 数值（PlotJuggler 只画数值曲线）
int track_state_code(const std::string & state)
{
  if (state == "lost") return 0;
  if (state == "detecting") return 1;
  if (state == "tracking") return 2;
  if (state == "temp_lost") return 3;
  if (state == "switching") return 4;
  return -1;
}

// 与 auto_aim_debug_mpc.cpp 一致的可视化：
//   绿框 = 滤波器输出的每块装甲重投影
//   红框 = MPC 本次实际瞄准的装甲（planner.debug_xyza）
void draw_debug(
  cv::Mat & img, auto_aim::Solver & solver, const std::list<auto_aim::Armor> & armors,
  const std::list<auto_aim::Target> & targets, const auto_aim::Planner & planner,
  const auto_aim::Plan & plan, const std::string & state)
{
  for (const auto & armor : armors) {
    std::vector<cv::Point> pts;
    for (const auto & p : armor.points) pts.emplace_back(cv::Point2i(p));
    if (pts.size() == 4) cv::polylines(img, pts, true, {0, 255, 0}, 1);
  }

  for (const auto & target : targets) {
    for (const auto & xyza : target.armor_xyza_list()) {
      const auto image_points =
        solver.reproject_armor(xyza.head(3), xyza[3], target.armor_type, target.name);
      tools::draw_points(img, image_points, {0, 255, 0});
    }
    const auto aim_xyza = planner.debug_xyza_snapshot();
    if (aim_xyza) {
      const auto image_points =
        solver.reproject_armor(
          aim_xyza->head(3), (*aim_xyza)[3], target.armor_type, target.name);
      tools::draw_points(img, image_points, {0, 0, 255});
    }
  }

  cv::putText(
    img,
    fmt::format("state={} armors={} targets={} plan=({:.2f},{:.2f})° fire={}", state, armors.size(),
                targets.size(), plan.yaw * 57.3, plan.pitch * 57.3, plan.fire ? 1 : 0),
    {10, 25}, cv::FONT_HERSHEY_SIMPLEX, 0.6, {0, 255, 255}, 2);
}

void publish_plot(
  tools::Plotter & plotter, double sim_time, const Eigen::Vector3d & gimbal_pos,
  const auto_aim::Plan & plan, size_t detected, const std::string & track_state,
  const std::list<auto_aim::Target> & targets, const nlohmann::json & sim_state)
{
  nlohmann::json d;
  d["t"] = sim_time;  // 仿真时间(s)
  d["gimbal_yaw"] = gimbal_pos[0] * 57.3;
  d["gimbal_pitch"] = gimbal_pos[1] * 57.3;
  d["plan_yaw"] = plan.yaw * 57.3;
  d["plan_pitch"] = plan.pitch * 57.3;
  d["plan_yaw_vel"] = plan.yaw_vel;
  d["plan_pitch_vel"] = plan.pitch_vel;
  d["plan_yaw_acc"] = plan.yaw_acc;
  d["plan_pitch_acc"] = plan.pitch_acc;
  d["target_yaw"] = plan.target_yaw * 57.3;
  d["target_pitch"] = plan.target_pitch * 57.3;
  d["fire"] = plan.fire ? 1 : 0;
  d["control"] = plan.control ? 1 : 0;
  d["detected"] = static_cast<double>(detected);
  d["targets"] = static_cast<double>(targets.size());
  d["state_code"] = track_state_code(track_state);
  if (sim_state.contains("ipc"))
    d["external_control"] = sim_state.at("ipc").value("enabled", false) ? 1 : 0;

  if (!targets.empty()) {
    const Eigen::VectorXd x = targets.front().ekf_x();
    static const char * names[] = {"x", "vx", "y", "vy", "z", "vz", "a", "w", "r", "l", "h",
                                   "ax", "ay"};
    for (int i = 0; i < x.size() && i < 13; i++) d[std::string("est_") + names[i]] = x[i];
    d["est_a_deg"] = x[6] * 57.3;
  }

  if (sim_state.contains("stats")) {
    const auto & s = sim_state.at("stats");
    d["fired"] = s.value("fired", 0);
    d["hit"] = s.value("hit", 0);
    d["resolved"] = s.value("resolved", 0);
    d["hit_rate"] = s.value("hit_rate", 0.0) * 100.0;
  }

  plotter.plot(d);
}

}  // namespace

int run(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  auto config_path = cli.get<std::string>("@config-path");
  if (cli.has("help") || config_path.empty()) {
    cli.printMessage();
    return 0;
  }

  // 与仿真器窗口共存：强制 Qt5 + xcb 后端，避免 GTK 主题插件崩溃
  setenv("OPENCV_UI_BACKEND", "QT5", 1);
  setenv("QT_QPA_PLATFORMTHEME", "", 1);
  setenv("QT_QPA_PLATFORM", "xcb", 1);

  auto yaml = YAML::LoadFile(config_path);

  std::string channel = cli.get<std::string>("channel");
  if (channel.empty()) {
    channel = (yaml["sim"] && yaml["sim"]["channel"]) ? yaml["sim"]["channel"].as<std::string>()
                                                      : "default";
  }

  std::string detector_backend = "traditional";
  if (yaml["sim"] && yaml["sim"]["detector"])
    detector_backend = yaml["sim"]["detector"].as<std::string>();

  // 控制延迟补偿：把目标预测到“这条指令生效的时刻”
  double aim_delay = 0.02;
  if (yaml["sim"] && yaml["sim"]["aim_delay"]) aim_delay = yaml["sim"]["aim_delay"].as<double>();

  bool plotter_enabled = true;
  int plotter_port = 9870;
  if (yaml["sim"]) {
    if (yaml["sim"]["plotter"]) plotter_enabled = yaml["sim"]["plotter"].as<bool>();
    if (yaml["sim"]["plotter_port"]) plotter_port = yaml["sim"]["plotter_port"].as<int>();
  }

  const bool show = cli.has("show");
  const bool no_fire = cli.has("no-fire");
  const double duration = cli.get<double>("duration");

  tools::Exiter exiter;

  io::SimClient sim(channel);

  // 检测器 debug 默认关闭（每帧十几行日志会拖垮终端/CPU）
  const bool detector_debug = std::getenv("SP_DETECTOR_DEBUG") != nullptr ||
                              (yaml["sim"] && yaml["sim"]["detector_debug"] &&
                               yaml["sim"]["detector_debug"].as<bool>());
  std::unique_ptr<auto_aim::YOLO> yolo;
  std::unique_ptr<auto_aim::Detector> traditional;
  if (detector_backend == "traditional") {
    traditional = std::make_unique<auto_aim::Detector>(config_path, detector_debug);
  } else {
    yolo = std::make_unique<auto_aim::YOLO>(config_path, detector_debug);
  }
  tools::logger()->info(
    "[MPC-Sim] 检测后端: {}{}", detector_backend, detector_debug ? "（debug）" : "");

  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Planner planner(config_path);
  tools::Plotter plotter("127.0.0.1", static_cast<uint16_t>(plotter_port));
  if (plotter_enabled)
    tools::logger()->info(
      "[MPC-Sim] PlotJuggler: Streaming -> UDP Server -> JSON，端口 {}", plotter_port);

  SimTimeMapper mapper;
  std::string calibration_key;
  bool calibrated = false;

  const auto begin = Clock::now();
  auto last_state = Clock::now();
  auto last_report = Clock::now();
  auto last_command = Clock::now();
  auto last_disabled_report = Clock::now();
  uint64_t frames = 0, control_ticks = 0;

  // 仿真画面的「本机自瞄控制」开关
  std::optional<bool> last_external_control;

  std::list<auto_aim::Target> latest_targets;
  double latest_observation_sim_time = -1.0;
  size_t last_detected = 0;

  constexpr double kObservationTimeout = 0.25;  // 仿真时间域
  constexpr auto kIdleStopPeriod = 50ms;

  auto_aim::Plan plan{false};
  Eigen::Vector3d gimbal_pos = Eigen::Vector3d::Zero();

  while (!exiter.exit()) {
    if (duration > 0 && std::chrono::duration<double>(Clock::now() - begin).count() > duration)
      break;

    if (sim.poll_state()) {
      last_state = Clock::now();
      mapper.update(sim.sim_time());
    }

    const bool external_control = sim.external_control();
    if (
      sim.ready() &&
      (!last_external_control.has_value() || *last_external_control != external_control)) {
      const bool first_read = !last_external_control.has_value();
      last_external_control = external_control;
      if (!first_read) {
        latest_targets.clear();
        latest_observation_sim_time = -1.0;
        plan = auto_aim::Plan{false};
      }
      tools::logger()->info(
        "[MPC-Sim] 仿真器「本机自瞄控制」{}；{}", external_control ? "开启" : "关闭",
        external_control ? "等待下一帧图像后恢复 MPC 控制"
                         : "已清除目标快照，不再下发指令（可在画面里随时再开）");
    }
    if (!external_control) {
      if (Clock::now() - last_disabled_report > 2s) {
        last_disabled_report = Clock::now();
        tools::logger()->info(
          "[MPC-Sim] 等待仿真器开启「本机自瞄控制」（画面左侧云台面板的复选框）…");
      }
      std::this_thread::sleep_for(2ms);
      continue;
    }
    if (Clock::now() - last_state > 5s) {
      tools::logger()->error("[MPC-Sim] 状态停止更新，退出");
      break;
    }
    if (!sim.fresh()) {
      std::this_thread::sleep_for(2ms);
      continue;
    }

    // ---------- 1) 有新图像时做一次检测 + 跟踪 ----------
    sim.request_frame();
    cv::Mat img;
    nlohmann::json meta;
    bool got_new_frame = false;
    if (sim.try_frame(img, meta)) {
      ++frames;

      // 同帧标定：使用图像采样时刻的内外参
      const auto & camera = meta.at("camera");
      const auto k = numbers(camera, "K", 9);
      const auto r_camera2gimbal = numbers(camera, "R_camera2gimbal", 9);
      const auto t_camera2gimbal = numbers(camera, "t_camera2gimbal", 3);
      const std::string key = fmt::format("{:.6f},{:.6f},{:.6f},{:.6f}", k[0], k[4], k[2], k[5]);
      if (!calibrated || key != calibration_key) {
        solver.set_camera_matrix(k[0], k[4], k[2], k[5]);
        Eigen::Matrix3d R = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>(r_camera2gimbal.data());
        Eigen::Vector3d t(t_camera2gimbal[0], t_camera2gimbal[1], t_camera2gimbal[2]);
        solver.set_camera_extrinsic(R, t);
        calibration_key = key;
        calibrated = true;
        tools::logger()->info(
          "[MPC-Sim] 标定: fx={:.2f} fy={:.2f} cx={:.2f} cy={:.2f} {}x{}", k[0], k[4], k[2], k[5],
          camera.at("width").get<int>(), camera.at("height").get<int>());
      }

      // 同帧姿态
      const auto q = numbers(meta.at("gimbal"), "quaternion_wxyz", 4);
      Eigen::Quaterniond quat(q[0], q[1], q[2], q[3]);
      solver.set_R_gimbal2world(quat);

      const double frame_sim_time = meta.value("sim_time", sim.sim_time());
      const auto t = mapper.to_point(frame_sim_time);

      auto armors = traditional ? traditional->detect(img) : yolo->detect(img, static_cast<int>(frames));
      last_detected = armors.size();
      auto targets = tracker.track(armors, t);

      latest_targets = targets;
      latest_observation_sim_time = frame_sim_time;

      if (show) {
        draw_debug(img, solver, armors, targets, planner, plan, tracker.state());
        cv::imshow("auto_aim_debug_mpc_sim", img);
        const auto key_pressed = cv::waitKey(1);
        if (key_pressed == 'q' || key_pressed == 27) break;
      }
      got_new_frame = true;
    }

    // ---------- 2) 控制 tick（每个检测帧一次，与 standard_sim 一致） ----------
    gimbal_pos = tools::eulers(solver.R_gimbal2world(), 2, 1, 0);
    const double now_sim_time = sim.sim_time();
    const double observation_age = now_sim_time - latest_observation_sim_time;
    const bool have_target = !latest_targets.empty() && latest_observation_sim_time >= 0 &&
                             observation_age <= kObservationTimeout;

    if (!have_target) {
      if (!latest_targets.empty()) {
        tools::logger()->debug("[MPC-Sim] 观测超时 {:.2f}s，停止控制", observation_age);
        latest_targets.clear();
      }
      if (Clock::now() - last_command > kIdleStopPeriod) {
        // 丢目标后不要停在随手位置：缓慢回中（yaw=0、pitch≈俯角 4°）找目标。
        // 否则云台冻结在上一姿态，目标移出 FOV 后永远无法重新捕获。
        sim.send(true, false, 0.0, 0.066, 0.0, 0.0, 0.0, 0.0);
        last_command = Clock::now();
      }
      std::this_thread::sleep_for(1ms);
      continue;
    }
    if (!got_new_frame) {
      std::this_thread::sleep_for(1ms);
      continue;
    }

    // 把目标预测到“指令生效时刻”，再交给 MPC 规划
    auto control_targets = latest_targets;
    const auto predict_t = mapper.to_point(latest_observation_sim_time) +
                           std::chrono::microseconds(static_cast<int64_t>(aim_delay * 1e6));
    for (auto & target : control_targets) target.predict(predict_t);

    plan = planner.plan(control_targets.front(), sim.bullet_speed());
    if (!plan.control) plan.fire = false;
    if (no_fire) plan.fire = false;

    sim.send(
      plan.control, plan.fire, plan.yaw, plan.pitch, plan.yaw_vel, plan.pitch_vel, plan.yaw_acc,
      plan.pitch_acc);
    last_command = Clock::now();
    ++control_ticks;

    if (plotter_enabled && got_new_frame)
      publish_plot(
        plotter, now_sim_time, gimbal_pos, plan, last_detected, tracker.state(), latest_targets,
        sim.state());

    if (Clock::now() - last_report > 1s) {
      last_report = Clock::now();
      const auto stats = sim.stats();
      tools::logger()->info(
        "[MPC-Sim] frames={} ctrl={} state={} targets={} plan=({:.2f},{:.2f})° fire={} | "
        "fired={} hit={} resolved={} rate={:.1f}%",
        frames, control_ticks, tracker.state(), control_targets.size(), plan.yaw * 57.3,
        plan.pitch * 57.3, plan.fire, stats.value("fired", 0), stats.value("hit", 0),
        stats.value("resolved", 0), stats.value("hit_rate", 0.0) * 100);
    }

    if (!got_new_frame && !show) std::this_thread::sleep_for(1ms);
  }

  sim.send(false, false, 0.0, 0.0);
  if (show) cv::destroyAllWindows();

  const auto stats = sim.stats();
  tools::logger()->info(
    "[MPC-Sim] 结束: frames={} fired={} hit={} resolved={} rate={:.1f}%", frames,
    stats.value("fired", 0), stats.value("hit", 0), stats.value("resolved", 0),
    stats.value("hit_rate", 0.0) * 100);
  return 0;
}

int main(int argc, char * argv[])
{
  try {
    return run(argc, argv);
  } catch (const std::exception & e) {
    tools::logger()->error("[MPC-Sim] 致命错误，退出：{}", e.what());
    return 1;
  } catch (...) {
    tools::logger()->error("[MPC-Sim] 致命错误（未知异常），退出");
    return 1;
  }
}
