#include <fmt/core.h>         // 格式化输出

#include <chrono>             // steady_clock / microseconds
#include <nlohmann/json.hpp>  // JSON
#include <opencv2/opencv.hpp> // cv::Mat、CommandLineParser、solvePnP

#include "io/camera.hpp"        // 相机读取
#include "io/cboard.hpp"        // 云台控制板通信
#include "tasks/auto_aim/aimer.hpp" // 云台控制
#include "tasks/auto_aim/multithread/commandgener.hpp"  // 云台控制
#include "tasks/auto_aim/shooter.hpp" // 云台控制
#include "tasks/auto_aim/solver.hpp"  // 解算器
#include "tasks/auto_aim/tracker.hpp" // 目标跟踪
#include "tasks/auto_aim/yolo.hpp"  // 目标检测
#include "tools/exiter.hpp"     // 程序退出检测
#include "tools/img_tools.hpp"  // 图像处理工具
#include "tools/logger.hpp"     // 日志输出
#include "tools/math_tools.hpp" // 数学工具
#include "tools/plotter.hpp"    // 绘图工具
#include "tools/recorder.hpp"   // 视频录制

using namespace std::chrono;

const std::string keys =
  "{help h usage ? |      | 输出命令行参数说明}"
  "{@config-path   | configs/standard3.yaml | 位置参数，yaml配置文件路径 }";

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);    // 定义一个栈对象cli
  auto config_path = cli.get<std::string>(0);     // 从 cli 里取出第 0 个位置参数的值
  if (cli.has("help") || config_path.empty())     // 询问解析器：help 这个参数是否被用户显式指定，判字符串是否为空
  {   
    cli.printMessage();
    return 0;
  }

  tools::Exiter exiter;     // 程序退出检测
  tools::Plotter plotter;   // 绘图工具
  tools::Recorder recorder; // 视频录制

  io::CBoard cboard(config_path); // 云台控制板通信
  io::Camera camera(config_path); // 相机读取

  // 构造一个检测器门面对象：把「读 yaml 配置 + 加载并编译 OpenVINO 模型 + 准备传统视觉检测器」这些一次性开销全部塞进构造函数。第二个参数 false 表示关闭可视化调试（不弹窗、不存图、不画框）。
  auto_aim::YOLO detector(config_path, false);    
  //构造一个几何解算器——自瞄链路的「坐标系中枢」：负责把像素坐标 ↔ 世界坐标的双向转换，并用单帧 PnP 解出每块装甲板的三维位姿
  auto_aim::Solver solver(config_path); 
  // 构造多帧跟踪器，内部持有EKF滤波器和状态机：负责把每帧检测到的装甲板，关联到历史轨迹上，并输出最优目标
  auto_aim::Tracker tracker(config_path, solver);
  // 构造瞄准决策器， 把Tracker输出的目标，转换为云台控制板的指令
  // 预测目标在子弹飞行时刻的位置 → 选打哪块装甲板 → 解抛物线弹道
  auto_aim::Aimer aimer(config_path);
  // 构造开火判定器，判定依据是三条同时成立：云台已跟上指令、指令本身没突变、瞄准点有效
  auto_aim::Shooter shooter(config_path);

  // 声明一个空的(只有头部、没有像素数据),接收相机图像的容器
  cv::Mat img;
  // 声明一个四元数容器，当前帧云台姿态
  Eigen::Quaterniond q;
  // 声明一个时间点变量，代表"当前帧图像的采集时刻"。它是整条自瞄链路唯一的时间基准
  std::chrono::steady_clock::time_point t;

  // 声明一个"工作模式"变量并初始化为空闲
  auto mode = io::Mode::idle;
  // 声明一个"上一次工作模式"变量并初始化为空闲
  auto last_mode = io::Mode::idle;

  while (!exiter.exit()) //还没收到 Ctrl+C
  {
    // 阻塞地取回"一帧图像 + 该帧的时间戳"
    camera.read(img, t);
    // 算出"图像被拍下的那一刻"云台姿态
    q = cboard.imu_at(t - 1ms);
    // 拷贝下位机发布的工作模式，方便后续判断是否切换模式
    mode = cboard.mode;

    // 与上一帧不同时才执行一次日志打印
    if (last_mode != mode) 
    {
      tools::logger()->info("Switch to {}", io::MODES[mode]);
      last_mode = mode;
    }

    // 把"当前帧图像 + 该帧姿态 + 时间戳"丢进录制队列，由后台线程按固定帧率写成
    // recorder.record(img, q, t);

    // 把本帧姿态四元数换算成"云台→世界"的 3×3 旋转矩阵
    solver.set_R_gimbal2world(q);

    // 台→世界"的旋转矩阵翻译成三个欧拉角
    Eigen::Vector3d ypr = tools::eulers(solver.R_gimbal2world(), 2, 1, 0);

    // 把一整帧 BGR 图像送进神经网络，返回画面里所有被检出的装甲板
    auto armors = detector.detect(img);

    // 把"本帧检测到的若干块散装装甲板"升级成"一个持续跟踪中的整车目标"
    // 内部做颜色过滤 → 排序 → 新建或更新 EKF → 状态机推进 → 健康检查
    auto targets = tracker.track(armors, t);

    // 把"整车目标状态"变成"云台该指向的绝对角度"
    // 先预测目标在"子弹飞到那一刻"的位置，再选出要打的装甲板，最后解抛物线弹道，输出 io::Command{control, shoot=false, yaw, pitch}
    auto command = aimer.aim(targets, t, cboard.bullet_speed);

    // 把命令发送给下位机，云台就会跟着转
    cboard.send(command);
  }

  return 0;
}