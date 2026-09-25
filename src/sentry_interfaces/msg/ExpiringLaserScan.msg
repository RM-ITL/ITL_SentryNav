# A 批（task-2026-09-14-near-cloud-software.md §2.1/§3 A2）：过期扫描封装。
# LaserScan 本身无 TTL，不能把截止时间塞进 intensity/scan_time；
# 用完整消息排队，出队/转发/入图时另取当前时钟重查 consume_now < valid_until。
std_msgs/Header header
# 实际二维扫描；header.stamp/frame_id 与单独发布时一致（驱动输入注册帧戳 + 投影目标系）
sensor_msgs/LaserScan scan
# 投影来源标识（如 "mapping_projection"）；消费者校验来源，不接受错误接线
string source
# 来源 terrain 处理链的代次（时间回退恢复）；代次变化后旧配对失效
uint32 reset_generation
# 参与该扫描的返回、地面与覆盖证据截止时间的最小值；
# 消费时必须另取当前时钟比较，不用消息水位代替
builtin_interfaces/Time valid_until
# 投影时地面/覆盖状态是否有效（来自 terrain_map_ext_status 同帧配对）
bool ground_valid
# 结构化原因（ok / status_unpaired / member_expired / missing_time_fields ...）
string diagnostic
