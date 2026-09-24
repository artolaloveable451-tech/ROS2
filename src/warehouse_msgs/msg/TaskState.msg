# 仓储任务的对外状态（PDF §9）：WMS 与 Task Manager 之间的状态契约
#
# 状态机语义（M8 实现，此处是唯一权威定义）：
#   IDLE -> ACCEPTED -> NAV_TO_SHELF -> SEARCHING -> ALIGNING -> GRASPING
#        -> NAV_TO_STATION -> PLACING -> DONE
#   任一步失败 -> FAILED（带 error_code）；收到取消 -> CANCELLED

std_msgs/Header header
string task_id                  # 任务唯一标识，由 Task Manager 生成
string command                  # 原始指令类型：FETCH / DELIVER / CANCEL / STATUS
string source_shelf             # 取货货架，如 "A3"
string dest_station             # 送达工位，如 "packing_station"
string box_label                # 目标箱标签，如 "blue_tote"
string state                    # 上述状态机状态名
string detail                   # 人可读细节：当前动作、失败原因、重试次数说明
float32 progress                # 0.0 ~ 1.0
uint8 error_code

uint8 ERROR_NONE=0
uint8 ERROR_NAV_FAILED=1
uint8 ERROR_DETECT_FAILED=2
uint8 ERROR_GRASP_FAILED=3
uint8 ERROR_PLACE_FAILED=4
uint8 ERROR_CANCELLED=5
uint8 ERROR_INVALID_COMMAND=6
uint8 ERROR_TIMEOUT=7
