#ifndef AUTO_AIM__TRACKER_HPP
#define AUTO_AIM__TRACKER_HPP

#include <Eigen/Dense>
#include <chrono>
#include <list>
#include <string>

#include "armor.hpp"
#include "solver.hpp"
#include "target.hpp"
#include "tasks/omniperception/perceptron.hpp"
#include "tools/thread_safe_queue.hpp"
#include "uvl.hpp"

namespace auto_aim
{
// 观测源：pnp = 每帧 solvePnP 后对位姿滤波（旧行为）；
//        uvl = 图像灯条 UVL 观测 + 整车状态投影（awakening 方案）
enum class Observation
{
  pnp,
  uvl
};

class Tracker
{
public:
  Tracker(const std::string & config_path, Solver & solver);

  std::string state() const;

  std::list<Target> track(
    std::list<Armor> & armors, std::chrono::steady_clock::time_point t,
    bool use_enemy_color = true);

  std::tuple<omniperception::DetectionResult, std::list<Target>> track(
    const std::vector<omniperception::DetectionResult> & detection_queue, std::list<Armor> & armors,
    std::chrono::steady_clock::time_point t, bool use_enemy_color = true);

private:
  Solver & solver_;
  Color enemy_color_;
  int min_detect_count_;
  int max_temp_lost_count_;
  int detect_count_;
  int detect_miss_count_ = 0;
  // detecting 阶段允许的连续漏检次数（0 = 旧行为，漏检一帧即回 lost）
  int max_detect_miss_count_ = 0;
  int temp_lost_count_;
  int outpost_max_temp_lost_count_;
  int normal_temp_lost_count_;
  // 图像中心像素坐标：用于“优先选择靠近图像中心的装甲板”。
  // 默认 1440x1080，仿真/其它分辨率可通过 yaml 的 image_center 覆盖。
  cv::Point2f image_center_{1440.0F / 2, 1080.0F / 2};
  // EKF 过程噪声（默认与原实现一致），可由 yaml 的 ekf_acc_var / ekf_omega_acc_var 覆盖
  double acc_var_ = 100.0;
  double omega_acc_var_ = 400.0;
  // 匀加速（CA）模型：额外估计 x/y 加速度，变速端点跟随更紧
  bool use_ca_ = true;
  double jerk_var_ = 200.0;
  // 半径初值方差：默认 1e-3；PnP 模式下可放大以自适应单板自转(r→0)或整车绕心自转
  double radius_var_ = 1e-3;
  // 普通四装甲目标的安装半径，单位 m。相邻装甲板中心距约为 sqrt(2) * radius。
  double four_armor_radius_ = 0.2;
  // 初始角速度方差（默认 9 = σ 3rad/s）：越大越容易收敛自转目标，但单装甲/噪声下
  // 也更容易把观测残差当成角速度，造成 yaw/w 游走；可用 ekf_init_w_var 收紧
  double init_w_var_ = 9.0;
  std::string state_, pre_state_;
  Target target_;
  std::chrono::steady_clock::time_point last_timestamp_;
  ArmorPriority omni_target_priority_;

  // 观测源（默认 UVL，可用 yaml 的 observation: pnp 回退到旧 PnP 链路）
  Observation observation_ = Observation::uvl;
  UvlParams uvl_params_;

  UvlCameraContext camera_context() const;

  void state_machine(bool found);

  bool set_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t);

  bool update_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t);
};

}  // namespace auto_aim

#endif  // AUTO_AIM__TRACKER_HPP
