#ifndef IO__SIM__SIM_TIME_MAPPER_HPP
#define IO__SIM__SIM_TIME_MAPPER_HPP

#include <chrono>

namespace io
{
// 把仿真的 sim_time 映射到 steady_clock 时间点：
// Tracker / Aimer / Planner 内部用 time_point 表示绝对时间，而仿真时间不是墙钟时间，
// 需要一个单调、平滑、可复现的换算。
//
// 关键：映射必须严格线性 t = anchor_wall + (sim - anchor_sim)。
// 不做任何向墙钟靠拢的修正 —— 否则仿真落后于墙钟时会反复重锚，
// 造成 Tracker 看到 0.5s 的 dt 跳变并误判目标丢失。
class SimTimeMapper
{
public:
  void update(double latest_sim_time)
  {
    if (init_) return;
    init_ = true;
    anchor_wall_ = std::chrono::steady_clock::now();
    anchor_sim_ = latest_sim_time;
  }

  std::chrono::steady_clock::time_point to_point(double sim_time) const
  {
    const double offset = sim_time - anchor_sim_;
    return anchor_wall_ + std::chrono::microseconds(static_cast<int64_t>(offset * 1e6));
  }

private:
  bool init_ = false;
  std::chrono::steady_clock::time_point anchor_wall_;
  double anchor_sim_ = 0.0;
};

}  // namespace io

#endif  // IO__SIM__SIM_TIME_MAPPER_HPP
