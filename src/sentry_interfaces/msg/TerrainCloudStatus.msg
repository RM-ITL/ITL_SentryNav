# A 批（task-2026-09-14-near-cloud-software.md）terrain 输出配套状态。
# 与 terrain_map / terrain_map_ext 数据云按同一处理帧配对：header.stamp 与对应
# 数据云的驱动输入戳相同；消费者必须校验配对与代次，不能拿旧状态为新数据背书。
std_msgs/Header header
# 发布本状态的数据源标识："terrain_analysis" / "terrain_analysis_ext"
string source
# 所需区域内地面基准是否有效（支持数、有限性、来源时间均通过）。
bool ground_valid
# Experimental partial output: unsupported observed cells are explicitly masked.
# This does NOT make ground_valid true. Only a consumer that validates and blocks
# every rectangle may use the remaining cloud. Navigation/map gates still reject.
bool partial_output
# Flat [min_x,min_y,max_x,max_y] rectangles in header.frame_id (odom), max 16384.
# Atomic with this frame/status; valid_until also bounds the masks. No free-space
# claim is made inside them. Empty/malformed masks cannot authorize partial output.
float32[] unknown_bounds
# 本帧是否发布了绑定该状态的输出。默认严格模式下地面失效时为 false；
# 实验 partial_output=true 时，仅表示有有效子集和显式未知矩形，不能替代
# ground_valid。未实现矩形屏蔽的消费者必须拒绝这种输出。
bool output_valid
# 状态与数据未配对、字段缺失或时间回退恢复中。
bool degraded
# 本帧裁剪后输入成员数
uint32 input_points
# 本帧从缓存删除的过期成员数
uint32 expired_members_removed
# 输出点数；完全暂停时为 0，partial_output 时不包含未知矩形的虚构点。
uint32 output_points
# 所需区域内无法给出有效地面基准的候选点数（本帧被省略或导致暂停）
uint32 unexplained_points
# 所需区域内含候选点的平面格数 / 其中地面基准有效的格数
uint32 ground_cells_with_points
uint32 ground_cells_valid
# 输出证据中最老成员的注册来源时间；无任何证据时等于 watermark
builtin_interfaces/Time oldest_source
# 消息戳水位（驱动输入注册帧戳）
builtin_interfaces/Time watermark
# 输出证据（几何成员与地面基准）的最早到期时刻；消费时必须另取当前时钟比较
builtin_interfaces/Time valid_until
# 时间回退/缓存重置代次；消费者发现代次变化应作废旧配对
uint32 reset_generation
# 结构化原因，分号分隔（ground_support_missing / ground_expired /
# local_members_expired / missing_time_fields / clock_rewind_recovery 等）
string diagnostic
