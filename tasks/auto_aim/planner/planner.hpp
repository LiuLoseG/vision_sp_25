#ifndef AUTO_AIM__PLANNER_HPP
#define AUTO_AIM__PLANNER_HPP

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <list>
#include <mutex>
#include <optional>

#include "tasks/auto_aim/target.hpp"
#include "tinympc/tiny_api.hpp"

namespace auto_aim
{
constexpr double DT = 0.01;
constexpr int HALF_HORIZON = 50;
constexpr int HORIZON = HALF_HORIZON * 2;

using Trajectory = Eigen::Matrix<double, 4, HORIZON>;  // yaw, yaw_vel, pitch, pitch_vel

struct Plan
{
  bool control;
  bool fire;
  float target_yaw;
  float target_pitch;
  float yaw;
  float yaw_vel;
  float yaw_acc;
  float pitch;
  float pitch_vel;
  float pitch_acc;
  bool center_aim;  // 是否处于高速自转“瞄准旋转中心”模式（仅调试/监控用）
};

class Planner
{
public:
  Planner(const std::string & config_path);

  // Planner runs on a worker thread while the debug window reads its aim point.
  // Keep this snapshot synchronized so the reprojection overlay cannot observe a
  // partially-written Eigen vector (or an uninitialized first-frame value).
  std::optional<Eigen::Vector4d> debug_xyza_snapshot() const;
  void clear_debug_xyza();

  Plan plan(Target target, double bullet_speed);
  Plan plan(std::optional<Target> target, double bullet_speed);

private:
  mutable std::mutex debug_mutex_;
  std::optional<Eigen::Vector4d> debug_xyza_;
  void set_debug_xyza(const Eigen::Vector4d & xyza);
  double yaw_offset_;
  double pitch_offset_;
  double fire_thresh_;
  // 开火延迟 t_fire（README 4.4）：开火命令发送到子弹出膛的时间，用于开火决策
  // 查询 t+fire_delay_time 时刻“射击轨迹 vs 规划后轨迹”的误差。
  double fire_delay_time_ = 0.02;
  int fire_col_index() const
  {
    const int col = HALF_HORIZON + static_cast<int>(std::lround(fire_delay_time_ / DT));
    return std::clamp(col, 0, HORIZON - 1);
  }
  double low_speed_delay_time_, high_speed_delay_time_, decision_speed_;
  // 下位机上报弹速无效（<=10 或 >25，常见于固件写死 10.0 占位）时使用的回退弹速。
  double bullet_speed_fallback_ = 22.0;
  // 高速自转目标（小陀螺）策略：|w| 超过阈值时瞄准旋转中心，
  // 并在某块装甲板预测方位与规划朝向重合时开火，避免云台随装甲板
  // 切换左右快速摆动。spin_center_speed_ <= 0 时关闭该策略。
  double spin_center_speed_ = 0.0;
  double spin_fire_thresh_ = 0.045;
  // 瞄准板选择策略（README 轨迹视角）：yaw_target(t) 取距离云台最近的装甲板；
  // 4 装甲自转时未来换板会出现在射击轨迹 yaw_target(t + t_fly) 中，由 TinyMPC
  // 按 max_yaw_acc 做“提前减速”过渡。aim_select: nearest_facing 额外要求板面
  // 朝前（仿真多板 UVL 用）。
  bool aim_nearest_facing_ = false;
  // 中心瞄准模式状态（滞回）：进入后要等到 |w| 跌回 0.75 倍阈值才退出，
  // 避免 w 在阈值附近抖动时云台在“逐板跟踪/中心瞄准”间反复切换。
  bool center_mode_active_ = false;

  TinySolver * yaw_solver_;
  TinySolver * pitch_solver_;

  void setup_yaw_solver(const std::string & config_path);
  void setup_pitch_solver(const std::string & config_path);

  Eigen::Vector4d aim_armor(const Target & target) const;
  Eigen::Matrix<double, 2, 1> aim(const Target & target, double bullet_speed);
  Eigen::Matrix<double, 2, 1> aim_center(const Target & target, double bullet_speed) const;
  Trajectory get_trajectory(
    Target & target, double yaw0, double bullet_speed, bool aim_at_center = false,
    Eigen::Vector2d * armor_aim_at_fire = nullptr);
};

}  // namespace auto_aim

#endif  // AUTO_AIM__PLANNER_HPP
