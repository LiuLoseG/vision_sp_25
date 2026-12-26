#include "planner.hpp"

#include <cmath>
#include <algorithm>
#include <limits>
#include <vector>

#include "tools/math_tools.hpp"
#include "tools/trajectory.hpp"
#include "tools/yaml.hpp"

using namespace std::chrono_literals;

namespace auto_aim
{
Planner::Planner(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  yaw_offset_ = tools::read<double>(yaml, "yaw_offset") / 57.3;
  pitch_offset_ = tools::read<double>(yaml, "pitch_offset") / 57.3;
  fire_thresh_ = tools::read<double>(yaml, "fire_thresh");
  if (yaml["fire_delay_time"]) fire_delay_time_ = yaml["fire_delay_time"].as<double>();
  decision_speed_ = tools::read<double>(yaml, "decision_speed");
  high_speed_delay_time_ = tools::read<double>(yaml, "high_speed_delay_time");
  low_speed_delay_time_ = tools::read<double>(yaml, "low_speed_delay_time");
  if (yaml["bullet_speed_fallback"] && yaml["bullet_speed_fallback"].as<double>() > 10.0 &&
      yaml["bullet_speed_fallback"].as<double>() <= 25.0) {
    bullet_speed_fallback_ = yaml["bullet_speed_fallback"].as<double>();
  }
  if (yaml["spin_center_speed"]) spin_center_speed_ = yaml["spin_center_speed"].as<double>();
  if (yaml["spin_fire_thresh"]) spin_fire_thresh_ = yaml["spin_fire_thresh"].as<double>();
  if (yaml["aim_select"]) {
    const auto select = yaml["aim_select"].as<std::string>();
    if (select == "nearest_facing") aim_nearest_facing_ = true;
  }

  setup_yaw_solver(config_path);
  setup_pitch_solver(config_path);
}

std::optional<Eigen::Vector4d> Planner::debug_xyza_snapshot() const
{
  std::lock_guard<std::mutex> lock(debug_mutex_);
  return debug_xyza_;
}

void Planner::set_debug_xyza(const Eigen::Vector4d & xyza)
{
  std::lock_guard<std::mutex> lock(debug_mutex_);
  debug_xyza_ = xyza;
}

void Planner::clear_debug_xyza()
{
  std::lock_guard<std::mutex> lock(debug_mutex_);
  debug_xyza_.reset();
}

Plan Planner::plan(Target target, double bullet_speed)
{
  // 0. Check bullet speed
  // MCU 占位/无弹时上报 10.0 m/s 也视为无效（<=10），回退到配置的弹速。
  if (bullet_speed <= 10 || bullet_speed > 25) {
    bullet_speed = bullet_speed_fallback_;
  }

  // 1. Predict fly_time
  Eigen::Vector3d xyz;
  auto min_dist = 1e10;
  for (auto & xyza : target.armor_xyza_list()) {
    auto dist = xyza.head<2>().norm();
    if (dist < min_dist) {
      min_dist = dist;
      xyz = xyza.head<3>();
    }
  }
  auto bullet_traj = tools::Trajectory(bullet_speed, min_dist, xyz.z());
  target.predict(bullet_traj.fly_time);

  // 2. Get trajectory
  // 高速自转时瞄准旋转中心（不再追逐切换的装甲板），只在装甲板经过
  // 瞄准线时开火；低速/静止目标仍跟随最近装甲板。
  // 用滞回避免 |w| 在阈值附近抖动时模式反复切换：进入阈值 spin_center_speed_，
  // 退出阈值 0.75 * spin_center_speed_。
  if (spin_center_speed_ <= 0 || target.armor_num() != 4) {
    center_mode_active_ = false;
  } else {
    const double abs_w = std::abs(target.ekf_x()[7]);
    if (!center_mode_active_)
      center_mode_active_ = abs_w > spin_center_speed_;
    else
      center_mode_active_ = abs_w >= spin_center_speed_ * 0.75;
  }
  const bool center_mode = center_mode_active_;
  Eigen::Vector4d debug_pose;
  double yaw0 = 0.0, pitch0 = 0.0;
  Trajectory traj;
  Eigen::Vector2d armor_fire_aim(
    std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::quiet_NaN());
  try {
    const auto aim0 = (center_mode ? aim_center(target, bullet_speed) : aim(target, bullet_speed));
    yaw0 = aim0(0);
    pitch0 = aim0(1);
    // The target here corresponds to HALF_HORIZON. Later samples are only
    // trajectory references and must not overwrite the displayed pose.
    if (center_mode) {
      const auto x = target.ekf_x();
      debug_pose << x[0], x[2], x[4], x[6];
    } else {
      // 射击轨迹当前瞄准的装甲板（README：距离云台最近的板）
      debug_pose = aim_armor(target);
    }
    traj = get_trajectory(target, yaw0, bullet_speed, center_mode, &armor_fire_aim);
  } catch (const std::exception & e) {
    clear_debug_xyza();
    tools::logger()->warn("Unsolvable target {:.2f}", bullet_speed);
    return {false};
  }

  // 3. Solve yaw
  Eigen::VectorXd x0(2);
  x0 << traj(0, 0), traj(1, 0);
  tiny_set_x0(yaw_solver_, x0);

  yaw_solver_->work->Xref = traj.block(0, 0, 2, HORIZON);
  tiny_solve(yaw_solver_);

  // 4. Solve pitch
  x0 << traj(2, 0), traj(3, 0);
  tiny_set_x0(pitch_solver_, x0);

  pitch_solver_->work->Xref = traj.block(2, 0, 2, HORIZON);
  tiny_solve(pitch_solver_);

  Plan plan;
  plan.control = true;
  plan.center_aim = center_mode;

  plan.target_yaw = tools::limit_rad(traj(0, HALF_HORIZON) + yaw0);
  plan.target_pitch = traj(2, HALF_HORIZON);

  // TinyMPC 的 work->x/u 是 ADMM 迭代中的未投影变量，可能明显超过 max_yaw_acc；
  // solution->x/u 才是投影到输入约束后的可行轨迹，规划输出和开火判断都应使用它。
  plan.yaw = tools::limit_rad(yaw_solver_->solution->x(0, HALF_HORIZON) + yaw0);
  plan.yaw_vel = yaw_solver_->solution->x(1, HALF_HORIZON);
  plan.yaw_acc = yaw_solver_->solution->u(0, HALF_HORIZON);

  plan.pitch = pitch_solver_->solution->x(0, HALF_HORIZON);
  plan.pitch_vel = pitch_solver_->solution->x(1, HALF_HORIZON);
  plan.pitch_acc = pitch_solver_->solution->u(0, HALF_HORIZON);

  const int fire_col = fire_col_index();
  if (center_mode) {
    // 规划轨迹指向旋转中心，枪管指向与某块装甲板预测方位的角误差足够小才开火。
    const double plan_yaw_abs = tools::limit_rad(yaw_solver_->solution->x(0, fire_col) + yaw0);
    const double plan_pitch_abs = pitch_solver_->solution->x(0, fire_col);
    const double yaw_err = tools::limit_rad(armor_fire_aim(0) - plan_yaw_abs);
    const double pitch_err = armor_fire_aim(1) - plan_pitch_abs;
    plan.fire = std::isfinite(yaw_err) && std::isfinite(pitch_err) &&
                std::hypot(yaw_err, pitch_err) < spin_fire_thresh_;
  } else {
    plan.fire =
      std::hypot(
        traj(0, fire_col) - yaw_solver_->solution->x(0, fire_col),
        traj(2, fire_col) - pitch_solver_->solution->x(0, fire_col)) < fire_thresh_;
  }
  // 红框：把射击轨迹瞄准板按 MPC 规划角与射击轨迹瞄准角之差旋转到“规划瞄准方向”，
  // 即 MPC 规划轨迹（solution）对应的瞄准点；换板过渡期间随 MPC 平滑移动，不跳变。
  if (!center_mode) {
    const double dyaw = tools::limit_rad(plan.yaw - yaw0);
    const double delev = -(plan.pitch - pitch0);  // 抬头为正的变化量
    const double c = std::cos(dyaw), s = std::sin(dyaw);
    const double x = debug_pose[0], y = debug_pose[1];
    const double d_h = std::hypot(x, y);
    debug_pose[0] = c * x - s * y;
    debug_pose[1] = s * x + c * y;
    debug_pose[2] += d_h * std::tan(delev);
    // 红框朝向取规划瞄准方向的方位角（正对相机），避免换板时装甲板 yaw 差 90° 引起翻转
    debug_pose[3] = std::atan2(debug_pose[1], debug_pose[0]);
  }
  set_debug_xyza(debug_pose);
  return plan;
}

Plan Planner::plan(std::optional<Target> target, double bullet_speed)
{
  if (!target.has_value()) {
    center_mode_active_ = false;
    clear_debug_xyza();
    return {false};
  }

  double delay_time =
    std::abs(target->ekf_x()[7]) > decision_speed_ ? high_speed_delay_time_ : low_speed_delay_time_;

  auto future = std::chrono::steady_clock::now() + std::chrono::microseconds(int(delay_time * 1e6));

  target->predict(future);

  return plan(*target, bullet_speed);
}

void Planner::setup_yaw_solver(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  auto max_yaw_acc = tools::read<double>(yaml, "max_yaw_acc");
  auto Q_yaw = tools::read<std::vector<double>>(yaml, "Q_yaw");
  auto R_yaw = tools::read<std::vector<double>>(yaml, "R_yaw");

  Eigen::MatrixXd A{{1, DT}, {0, 1}};
  Eigen::MatrixXd B{{0}, {DT}};
  Eigen::VectorXd f{{0, 0}};
  Eigen::Matrix<double, 2, 1> Q(Q_yaw.data());
  Eigen::Matrix<double, 1, 1> R(R_yaw.data());
  tiny_setup(&yaw_solver_, A, B, f, Q.asDiagonal(), R.asDiagonal(), 1.0, 2, 1, HORIZON, 0);

  Eigen::MatrixXd x_min = Eigen::MatrixXd::Constant(2, HORIZON, -1e17);
  Eigen::MatrixXd x_max = Eigen::MatrixXd::Constant(2, HORIZON, 1e17);
  Eigen::MatrixXd u_min = Eigen::MatrixXd::Constant(1, HORIZON - 1, -max_yaw_acc);
  Eigen::MatrixXd u_max = Eigen::MatrixXd::Constant(1, HORIZON - 1, max_yaw_acc);
  tiny_set_bound_constraints(yaw_solver_, x_min, x_max, u_min, u_max);

  yaw_solver_->settings->max_iter =
    yaml["mpc_max_iter"] ? yaml["mpc_max_iter"].as<int>() : 10;
}

void Planner::setup_pitch_solver(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  auto max_pitch_acc = tools::read<double>(yaml, "max_pitch_acc");
  auto Q_pitch = tools::read<std::vector<double>>(yaml, "Q_pitch");
  auto R_pitch = tools::read<std::vector<double>>(yaml, "R_pitch");

  Eigen::MatrixXd A{{1, DT}, {0, 1}};
  Eigen::MatrixXd B{{0}, {DT}};
  Eigen::VectorXd f{{0, 0}};
  Eigen::Matrix<double, 2, 1> Q(Q_pitch.data());
  Eigen::Matrix<double, 1, 1> R(R_pitch.data());
  tiny_setup(&pitch_solver_, A, B, f, Q.asDiagonal(), R.asDiagonal(), 1.0, 2, 1, HORIZON, 0);

  Eigen::MatrixXd x_min = Eigen::MatrixXd::Constant(2, HORIZON, -1e17);
  Eigen::MatrixXd x_max = Eigen::MatrixXd::Constant(2, HORIZON, 1e17);
  Eigen::MatrixXd u_min = Eigen::MatrixXd::Constant(1, HORIZON - 1, -max_pitch_acc);
  Eigen::MatrixXd u_max = Eigen::MatrixXd::Constant(1, HORIZON - 1, max_pitch_acc);
  tiny_set_bound_constraints(pitch_solver_, x_min, x_max, u_min, u_max);

  pitch_solver_->settings->max_iter =
    yaml["mpc_max_iter"] ? yaml["mpc_max_iter"].as<int>() : 10;
}

Eigen::Vector4d Planner::aim_armor(const Target & target) const
{
  const auto armor_xyza_list = target.armor_xyza_list();
  if (armor_xyza_list.empty()) throw std::runtime_error("Target has no armor candidates");

  // README 4.2/4.4：yaw_target(t) 取距离云台最近的装甲板（4 装甲自转时即正面最靠近
  // 相机的那块）。未来换板会体现在射击轨迹 yaw_target(t + t_fly) 中，由 TinyMPC
  // 按 max_yaw_acc 做“提前减速”过渡，而不是在换板瞬间跳变；这正是规划器输出
  // 速度/加速度前馈（云台实际跟随）的来源，不能改成只瞄 last_id 的单板轨迹。
  Eigen::Vector4d best = armor_xyza_list.front();
  double min_dist = best.head<2>().norm();
  bool found_facing = !aim_nearest_facing_;
  for (const auto & xyza : armor_xyza_list) {
    const double dist = xyza.head<2>().norm();
    if (aim_nearest_facing_) {
      // 额外要求板面朝向相机（仿真多板 UVL 用）：cos(yaw)*x + sin(yaw)*y > 0
      const double facing = std::cos(xyza[3]) * xyza[0] + std::sin(xyza[3]) * xyza[1];
      if (facing <= 0.0) continue;
    }
    if (dist < min_dist || !found_facing) {
      min_dist = dist;
      best = xyza;
      found_facing = true;
    }
  }
  return best;
}

Eigen::Matrix<double, 2, 1> Planner::aim(const Target & target, double bullet_speed)
{
  const Eigen::Vector4d xyza = aim_armor(target);
  const Eigen::Vector3d xyz = xyza.head<3>();
  const double min_dist = xyz.head<2>().norm();

  auto azim = std::atan2(xyz.y(), xyz.x());
  auto bullet_traj = tools::Trajectory(bullet_speed, min_dist, xyz.z());
  if (bullet_traj.unsolvable) throw std::runtime_error("Unsolvable bullet trajectory!");

  return {tools::limit_rad(azim + yaw_offset_), -bullet_traj.pitch - pitch_offset_};
}

Eigen::Matrix<double, 2, 1> Planner::aim_center(const Target & target, double bullet_speed) const
{
  const auto & x = target.ekf_x();
  const Eigen::Vector3d xyz(x[0], x[2], x[4]);  // 旋转中心
  const auto dist = xyz.head<2>().norm();
  auto bullet_traj = tools::Trajectory(bullet_speed, dist, xyz.z());
  if (bullet_traj.unsolvable) throw std::runtime_error("Unsolvable bullet trajectory!");

  auto azim = std::atan2(xyz.y(), xyz.x());
  return {tools::limit_rad(azim + yaw_offset_), -bullet_traj.pitch - pitch_offset_};
}

Trajectory Planner::get_trajectory(
  Target & target, double yaw0, double bullet_speed, bool aim_at_center,
  Eigen::Vector2d * armor_aim_at_fire)
{
  Trajectory traj;

  auto get_aim = [&](const Target & t) {
    return aim_at_center ? aim_center(t, bullet_speed) : aim(t, bullet_speed);
  };

  target.predict(-DT * (HALF_HORIZON + 1));
  auto yaw_pitch_last = get_aim(target);

  target.predict(DT);  // [0] = -HALF_HORIZON * DT -> [HHALF_HORIZON] = 0
  auto yaw_pitch = get_aim(target);

  for (int i = 0; i < HORIZON; i++) {
    if (aim_at_center && armor_aim_at_fire && i == fire_col_index()) {
      *armor_aim_at_fire = aim(target, bullet_speed);
    }

    target.predict(DT);
    auto yaw_pitch_next = get_aim(target);

    auto yaw_vel = tools::limit_rad(yaw_pitch_next(0) - yaw_pitch_last(0)) / (2 * DT);
    auto pitch_vel = (yaw_pitch_next(1) - yaw_pitch_last(1)) / (2 * DT);

    traj.col(i) << tools::limit_rad(yaw_pitch(0) - yaw0), yaw_vel, yaw_pitch(1), pitch_vel;

    yaw_pitch_last = yaw_pitch;
    yaw_pitch = yaw_pitch_next;
  }

  return traj;
}

}  // namespace auto_aim
