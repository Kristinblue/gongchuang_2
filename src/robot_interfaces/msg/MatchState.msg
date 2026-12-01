string stage
string phase  # 当前阶段内正在执行的动作，用于预览
string note   # 节点正在等什么或为什么停下，客户端直接显示
uint64 frames
bool target_known
int32 target_id
string target_name
int16 dx        # 抓取对准时目标底边中心相对参考点的横向误差，正=目标在右
int16 dy        # 抓取对准时底边离目标行还有多少像素，正=还没走到
int16 dead_x    # 当前对准阶段的横向死区（像素），和 Grabber 判定用的一致
int16 goal_y    # 当前对准阶段的纵向目标行（像素）
bool aimed      # 当前帧是否已经进死区
