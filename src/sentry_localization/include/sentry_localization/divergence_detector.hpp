#ifndef SENTRY_LOCALIZATION__DIVERGENCE_DETECTOR_HPP_
#define SENTRY_LOCALIZATION__DIVERGENCE_DETECTOR_HPP_

#include <string>

namespace sentry_localization
{

/// 发散判据阈值。默认值按 2026-08-09 四轮碰撞实验的健康轨迹和地面机器人尺度选定，
/// 用于平移失控保护；它不是能穷尽全部 LIO 故障的全面标定：
///
///   run                            帧间速度中位   峰值
///   A 顶住 15 s，无旋转指令（未发散）    0.104      1.9 m/s
///   D 空旷处自旋（未发散）               0.026      1.2 m/s
///   B 顶住 + 旋转指令（发散）          180.4      778.8 m/s
///   C 同 B 场景（发散；当时 satu_acc 无独立留档） 8846.6     9405.2 m/s
///
/// 健康态峰值 1.9 m/s，发散态最低也有几百 m/s，中间有两个数量级的空隙。
/// 取 5.0 m/s：是 Nav2 `vx_max: 1.5` 的 3.3 倍，是实测健康峰值的 2.6 倍。
///
/// ⚠ 2026-08-12 复核补正，三条边界必须一起读：
///
/// 1. run 名不代表实际运动。 B 的"旋转"只是**指令**：真值 yaw 净变化 0.0000°、
///    陀螺中位 -0.008 rad/s，车被顶死后一度没转。真正转起来的是 D（真值 yaw
///    净变化 836.05°，约 56.5°/s）。所以 B/D 并未隔离出"旋转"这个变量，
///    此前"接触+旋转缺一不可"的结论已撤回。B 与 A 的实际差别是接触反力方向：
///    A 的 x 轴读数恒为 0（|ax| 中位 0.00、最大 0.03），B 的 scrape 段被旋转
///    指令的侧向摩擦反力污染到 61.64，于是三轴同时越过饱和门。
///
/// 2. 发散侧的输入是仿真执行器产物，不代表实车。 sentry_simulation 的底盘用
///    Ignition VelocityControl（运动学赋值速度），车被顶死时每个 1 ms 物理步
///    都重新赋值又被约束打回，IMU 因此读出持续 500 m/s²：
///        a = -(v_求解后 - v_运动学赋值) / Δt，实测三分量预测误差 < 1.1%
///    实车加速度计在同样场景下只读到重力 9.81（净力为零）。所以本表"发散"两行
///    的量级**不可外推到实车**；健康两行（A/D）仍然可用，它们的运动是真实的。
///
/// 3. 三道门的依据强度**不一样**，不能打包成一句「都只有一条仿真轨迹标定」
///    （2026-08-12 二次复核切开）：
///    - 速度门 5.0 的**下界**（不误触发这一侧）**与仿真无关，成立**：Nav2
///      `vx_max: 1.5` 的 3.3 倍，且 run A/D 的健康态峰值 1.9 / 1.2 m/s 是真实运动
///      （按第 2 条的划分，健康两行本来就可用）。
///    - 速度门 5.0 的**上界**（「发散一定被抓到」这一侧）**只在仿真成立**：778.8
///      来自被第 2 条判定为执行器产物的那一侧。
///    - `max_abs_z_m` 3.0 与 `max_range_m` 100 有**与仿真无关**的依据（地面机器人、
///      RM 场地尺度），它们的问题不是标定来源。
///    ⇒ 真正的实车盲区是**慢发散**：帧间速度落在 1.9–5.0、同时 |z−z0| < 3 m、
///      |p| < 100 m 的缓慢漂出，三道门**全都不触发**。这一档至今未标定，
///      本检测器不承担它。
///
/// 4. 2026-08-14 同输入回放进一步缩小了 `satu_acc` 的因果声明：固定同一段
///    IMU+点云 bag，仅从 30.0 切到 600.0。30.0 侧有 2943 个原始样本三轴同越
///    29.7，仍发散到 |p|max=8008.606 m；600.0 侧无一轴越 594，却更早发散到
///    |p|max=654812.542 m。因此逐轴接受/拒绝策略会影响该仿真轨迹，但三轴全拒
///    不是必要条件，任何一个 `satu_acc` 值也不是根因修复。本检测器仍只是输出
///    侧的失控缓解；具体估计器 state path 需要仪表化后才能归因。
struct DivergenceLimits
{
  /// 相邻两帧 LIO 位姿的位移速度上限（m/s）。<= 0 表示关闭该门。
  double max_speed_mps = 5.0;
  /// 连续多少帧超速才判定发散。1 帧可能是偶发野值，2 帧代价只有 0.1 s。
  int speed_hits_required = 2;
  /// 相对首帧的 |z| 上限（m）。地面机器人；发散时实测 z 冲到 100 m 以上。<= 0 关闭。
  double max_abs_z_m = 3.0;
  /// 相对 LIO 原点的距离上限（m）。作为慢漂出的兜底，不承担快速检出。<= 0 关闭。
  double max_range_m = 100.0;
  /// 是否锁存。默认锁存，理由见下方 `DivergenceDetector` 注释。
  bool latch = true;
};

enum class DivergenceDecision
{
  kAccept,
  kDrop,
  kDiverged,
};

struct DivergenceResult
{
  DivergenceDecision decision{DivergenceDecision::kAccept};
  std::string diagnostic;

  bool accepted() const { return decision == DivergenceDecision::kAccept; }
  bool dropped() const { return decision == DivergenceDecision::kDrop; }
  bool diverged() const { return decision == DivergenceDecision::kDiverged; }
};

/// LIO 发散检测器（纯逻辑，不依赖 ROS）。
///
/// **定位：平移失控保护器 + 位姿合法性检查，不是通用位姿可信度监控。**
/// 它能抓的是三类：位置/四元数出现非有限值、四元数退化、位置以非物理的速度或
/// 幅度跑飞。它**抓不到**的是：姿态缓慢漂移（需要重力方向或地图残差作外部参考）、
/// 以及帧间速度落在健康峰值与门限之间的慢发散（见下方第 3 条）。
/// 不要把它当成"位姿可信 ⇔ 检测器沉默"来用。
///
/// 为什么锁存 —— 依据已于 2026-08-12 更正：
///
/// 旧注释写"发散后 Point-LIO 进入周期约 61 s、幅度 ±400 m 的稳定极限环，每周期
/// 两次扫过原点，不锁存就会在那一刻报回 healthy"。**这条论证与实测数据不符**，
/// 已作废。对现场那 18118 个位姿逐帧复刻本检测器的三道门，结果是：
///   - 发散后 16389 个采样中，**没有一帧能三门同时通过**
///   - 估计确实扫回原点附近 49 次（|p| < 15 m），但那些时刻速度中位 40.3 m/s，
///     速度门根本不放行
///   - 速度低于 5 m/s 的 49 段全部落在振荡端点，此时 |p| ≈ 440 m，距离门拦住
/// 顺带更正轨迹参数：过零间隔跨度 4.4–103.7 s（中位 28–32 s，取决于取轴与时间窗），
/// 不是规整周期；roll 落在 [-120.5°, -45.5°]，中间 90% 区间宽 48.6°，不是 ±20°。
///
/// 那么为什么仍然锁存？理由改为不依赖单条轨迹的两点：
///   1. 地图已被污染。 错误位姿下配准的点云会写进 ivox（laserMapping.cpp:163），
///      此后位姿即便"看起来正常"也无法自证，恢复只能靠重启定位。
///   2. 上面那份统计只有一条真实发散轨迹。 用它来证明"不锁存也安全"是过拟合；
///      锁存的代价是一次误触发要重启，收益是不依赖轨迹形态，这个交换是划算的。
/// 需要非锁存行为时把 `DivergenceLimits::latch` 置 false（有单测覆盖）。
///
/// **解锁只有一条路：显式调用 `reset()`**（节点侧暴露为 `~/reset_divergence`）。
/// 时钟回拨**不**解锁 —— 那条路走 `resetHistory()`，只丢掉旧纪元的 prev 位姿。
/// 理由（2026-08-12 二次复核时定死的语义）：回拨（重启 Gazebo、bag 重放）并不重启
/// Point-LIO，ivox 地图仍然是脏的，顺手解锁等于在地图还脏的时候把幻觉位姿重新放行。
/// 代价是"上一轮锁过、只重启仿真不重启定位"时新一轮仍然降级 —— 这是**正确**行为，
/// 但节点侧必须为它打日志、并让健康诊断能区分"正在发散"与"锁存未解除"，
/// 否则会退化成无从排查的静默停车。
class DivergenceDetector
{
public:
  DivergenceDetector() = default;
  explicit DivergenceDetector(const DivergenceLimits & limits);

  /// 送入一帧 LIO 位姿。调用方必须区分三种结果：接受、瞬时丢帧、发散。
  /// 已锁存时不再重新计算，直接返回 kDiverged 和锁存原因。
  ///
  /// 四元数参数可省，省略时按单位四元数处理（纯位置用例与单测用）。节点侧**必须**
  /// 传真实四元数：`pose_adapter` 随后会把它交给 `tf2::fromMsg` 算 TF，
  /// 非有限或退化（模长≈0）的四元数会让整棵 TF 树变成 NaN，而三道位置门
  /// 完全看不见这种失效。
  ///
  /// ⚠ 这里只挡**四元数本身不合法**，不挡"姿态估计漂了"。姿态漂移需要外部参考
  /// （重力方向、地图匹配残差）才能判，本检测器不承担，见类注释的定位说明。
  DivergenceResult update(
    double stamp_s, double x, double y, double z, double qx = 0.0, double qy = 0.0,
    double qz = 0.0, double qw = 1.0);

  bool diverged() const { return diverged_; }
  const std::string & reason() const { return reason_; }

  /// 只清历史（prev 位姿 / prev 时间戳 / 连续超速计数 / z 基准），**保留锁存**。
  /// 时钟回拨走这条：旧纪元的 prev 与新纪元的 stamp 相减会算出假的巨大速度，
  /// 必须丢掉；但锁存的立论是"地图已脏"，回拨并不能让它变干净。
  void resetHistory();

  /// 清空全部状态，**含锁存**。只应由显式复位入口调用，语义见上方类注释。
  void reset();

private:
  DivergenceLimits limits_{};

  bool has_prev_{false};
  double prev_stamp_s_{0.0};
  double prev_x_{0.0};
  double prev_y_{0.0};
  double prev_z_{0.0};
  double first_z_{0.0};
  int speed_hits_{0};

  bool diverged_{false};
  std::string reason_;
};

}  // namespace sentry_localization

#endif  // SENTRY_LOCALIZATION__DIVERGENCE_DETECTOR_HPP_
