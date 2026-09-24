# 单个目标物体的检测结果（PDF §6）
#
# 约定：pose 的 frame_id 必须是 base_link ——
# 抓取节点只认基坐标系下的位姿，相机坐标系到基坐标系的变换由感知节点内部用 TF 完成，
# 这样下游节点不需要知道相机装在哪儿。

std_msgs/Header header          # stamp 为图像采集时刻；frame_id 固定为 base_link
string box_id                   # 稳定标识：同一物理箱在连续帧中保持同名（用于跟踪与重定位）
string label                    # 类别/颜色标签，如 "blue_tote"
float32 confidence              # 0.0 ~ 1.0
geometry_msgs/PoseStamped pose  # base_link 下的 3D 位姿（位置 + 抓取朝向）
geometry_msgs/Vector3 dimensions # 长(x) 宽(y) 高(z)，单位 m，用于夹爪开口与碰撞体
geometry_msgs/Polygon roi_pixels # 图像平面检测框（像素），用于可视化与复检
float32 distance_m              # 相机光心到目标中心的距离，单位 m
bool pose_valid                 # false = 该帧深度缺失/被遮挡，pose 不可用于抓取
