"""
自定义的二级评分机制

救援目标是black，green，orange
blue是危险，是物体但是这个阶段会忽略（抓取时要考虑）
安全区是要转运到的地方

这里是搜寻与追踪阶段。第一次评分相当于搜寻，第二次相当于追踪，真正抓取在grabber里面。追踪只选取一个物块。
这里我们先写一次只转运一个物块的，否则有点麻烦.

这里面小写的是变量名，大写的是待定参数，放yaml里这里写的等于都是初次暂定的值

搜寻时angle值为SEARCH_ANGLE_1,暂定70
（相机改用实际俯角后，原位置70/80对应24°/16°，以下旧数值只作原思路记录。）
第二次评分，我们要找出目标点，并且去追踪它，追踪成功的标准是德塔x和德塔y分别小于一个比较小的偏差值。
x0取分辨率宽的一半，y0取这个视角下一个比较合适的离车比较接近的

search的流程是，先转圈（之后再加根据安全区和角度等信息判断转向），暂定右转
1.发送180的move_angle_a,一旦发现S1大于S1_THRES(暂定为10),就发送stop指令，进入track
若期间S1未大于等于S1_THRES,发送360的move_angle_a，直到S1大于零，进入track

2.若依旧未能进入track，发送angle为SEARCH_ANGLE_2=80，再来一次
3.若仍然不能，SEARCH_ANGLE_1，并发送move_straight,值为LOST_MOVE=200。期间若发现S1大于零，可发送stop并且进入第二阶段
循环1、2、3直到进入二级评分

可能会有问题，就是识别的跳变，进入第二阶段后发现没有救援目标，就重复search阶段

track的流程是，为每个救援目标计算S2，
然后发送移动命令（不带angle）去追寻，追寻是一个单片机的PID，这里只管发送直行和转弯的speed，每一帧都更新的


两种track，控制first=True，来决定各项的值

首趟简单点：
S1
1.有效性：
    valid:bool
    绿色。没有S1=0
2.类别增益type_a：
    绿色GREEN_A= 5
3.数量（所有物块数n）num_a：
    num_a=K_NUM/n
    K_NUM=4
4.本方安全区增益safe_a
    SAFE_A=6

正常转运
1.有效性：
    绿色，黑色，橙色
    没有直接S1=0
2.类别增益（每类计算一次）
    绿色GREEN_A= 5
    黑色BLACK_A=5
    橙色ORANGE_A=2
3.4同上

S2，计算每个救援目标的
1.有效性：
    valid:bool
    绿色。没有直接回退track
首趟：

2.类别增益type_a：
    绿色GREEN_A= 5
3.距离增益dis_a:
    dis_a=K_DIS/dis
    dis是救援目标到x0，y0的int(欧式距离)
    K_DIS=0.002

二级只选一个目标

"""
import math
import time

from vision_pkg.detect.objs import bottom_center, pixel_distance
from vision_pkg.my_filter.bg_filter import CameraModel, focal_length, ground_points, project_row


def track_dead_zone(dx, dy, dx_thres, dy_thres):
    """返回横向和纵向误差是否分别落在死区内。"""
    return abs(dx) < dx_thres, abs(dy) < dy_thres


class GoTo:
    """S1评价画面，S2只选一个救援目标，逐帧保持关联。"""

    def __init__(self, x0=640., y0=630., width=1280, height=720, first=True, config=None, cmd=None, team=None):
        """外部传入MyCMD、参考点、首趟标志和配置；构造时不执行动作。"""
        self.x0, self.y0 = x0, y0
        self.width, self.height = width, height
        self.first, self.team, self.cmd = first, team, cmd
        self.config = config or {}
        self.camera = CameraModel.from_config(self.config.get('calibration', (.122, .149)))
        self.skip_point = None
        self.skip_name = None
        self.skip_until = float('-inf')
        self.reset()

    def _materials(self, objs):
        """只计当前可见、尚未存入两方安全区的物块。"""
        result = []
        for obj in objs:
            if obj['name'] not in ('green','black','orange','blue') or not obj.get('observed',True) or obj.get('in_safe_zone',False):
                continue
            result.append(obj)
        return result

    def _targets(self, material):
        kinds = ('green',) if self.first else ('green','black','orange')
        return [obj for obj in material if obj['name'] in kinds]

    def _unobstructed_candidates(self, visible, now=None):
        """用射线 + 进爪通道法筛选第一层不被遮挡的候选目标，不依赖距离截断。"""
        if not visible:
            return []
        pts = [bottom_center(obj) for obj in visible]
        ground, down = ground_points(pts, self.width, self.height, self.camera_value, self.camera)
        corridor_half = float(self.config.get('corridor_half_m', .025))
        radii = {'orange': .025, 'green': .02, 'black': .02, 'blue': .02}

        valid_idx = [i for i in range(len(visible)) if down[i] > .02 and ground[i][0] > .05]
        eligible = set(id(obj) for obj in self._targets(self._materials(visible)))
        out = []
        for i in valid_idx:
            obj = visible[i]
            if id(obj) not in eligible:
                continue
            x1, y1, x2, y2 = obj['box']
            if x2 <= x1 or y2 <= y1:
                continue
            # 转动时，物块刚从左右边缘露出一条就停车，还看不清旁边有什么。
            at_side = x1 <= 5 or x2 >= self.width - 6
            if at_side and x2 - x1 < (y2 - y1) / 2:
                continue
            # 顶边只露出一窄条说明目标还在更远处，留给 20° 远搜处理。
            if y1 <= 2 and y2 - y1 < 28:
                continue
            fx, ry = float(ground[i][0]), float(ground[i][1])
            dist = math.hypot(fx, ry)
            ux, uy = fx / dist, ry / dist
            blocked = False
            crowded = False
            for j in valid_idx:
                if i == j:
                    continue
                bfx, bry = float(ground[j][0]), float(ground[j][1])
                if math.hypot(bfx - fx, bry - ry) < .095:
                    crowded = True
                proj = bfx * ux + bry * uy
                if .05 < proj < dist - .025:
                    perp = abs(bfx * uy - bry * ux)
                    if perp < corridor_half + radii.get(visible[j]['name'], .02):
                        blocked = True
                        break
            if blocked:
                continue
            cx, _ = pts[i]
            skipped = (now is not None and now < self.skip_until and
                       ((self.skip_name is not None and obj['name'] == self.skip_name) or
                        (self.skip_point is not None and math.hypot(cx - self.skip_point[0], y2 - self.skip_point[1]) <= 180)))
            tier = 0 if skipped else 1
            angle = abs(math.atan2(ry, fx))
            out.append((tier, 0 if crowded else 1, -(dist + .12 * angle), dist, obj))
        return out

    def first_rank(self, objs, now=None):
        """在第一层不被遮挡的目标中选最顺手的一块，不设复杂评分门槛。"""
        visible = [obj for obj in objs if obj.get('observed', True)
                   and obj['name'] in ('green','black','orange','blue')]
        self.rank1_target, self.rank1_score = None, 0.
        candidates = self._unobstructed_candidates(visible, now=now)
        if not candidates:
            return None
        candidates.sort(key=lambda item: (item[0], item[1], item[2]), reverse=True)
        chosen = candidates[0]
        self.rank1_target = chosen[4]
        self.rank1_score = 1. / max(.1, chosen[3])
        return self.rank1_target

    def _confirm_search_target(self, candidate, now=None):
        """搜寻阶段停车后连续稳定约 200ms 看到同一无遮挡目标才确认锁定，防止单帧跳变。"""
        if candidate is None:
            self._cand_key, self._cand_point, self._cand_hits = None, None, 0
            self._cand_at = None
            return None
        now = time.monotonic() if now is None else now
        key = candidate['name'], candidate['id']
        pt = bottom_center(candidate)
        same = (self._cand_key == key or
                (self._cand_key is not None and self._cand_key[0] == key[0]
                 and self._cand_point is not None and math.hypot(pt[0] - self._cand_point[0], pt[1] - self._cand_point[1]) <= 70))
        if same and self._cand_at is not None:
            self._cand_hits += 1
        else:
            self._cand_hits = 1
            self._cand_at = now
        self._cand_key, self._cand_point = key, pt
        return candidate if (self._cand_hits >= 2 and (now - self._cand_at) * 1000 >= 200) else None

    def second_rank(self, objs):
        """追踪已锁定的类别和位置，同位换号自动继承，短暂丢失时原地等。"""
        locked = self.rank2_target
        gate = self.config.get('track_gate_px', 150)
        eligible = self._targets(self._materials(objs))
        target = next((obj for obj in eligible
                       if locked and obj['name']==locked['name'] and obj['id']==locked['id']
                       and pixel_distance(obj,locked)<=gate), None)
        if target is None and locked is not None:
            # 转向或短暂遮挡后 YOLO/Objs 可能给同一物理物块换新 ID，按位置唯一性继承。
            same_spot = sorted(
                ((pixel_distance(obj, locked), obj) for obj in eligible
                 if obj['name'] == locked['name'] and pixel_distance(obj, locked) <= gate),
                key=lambda pair: pair[0],
            )
            if len(same_spot) == 1 or (len(same_spot) > 1 and same_spot[1][0] - same_spot[0][0] >= 30):
                target = same_spot[0][1]
        confirm_frames = self.config.get('confirm_frames', 3)
        if target is None:
            self.rank2_misses += 1
            miss_limit = self.config.get('lost_frames', 8) if (self.rank2_hits >= confirm_frames or locked is not None) else confirm_frames
            if self.rank2_misses >= miss_limit:
                self.rank2_hits = 0
                self.rank2_target = self.target_point = None
            elif self.rank2_hits < confirm_frames:
                self.rank2_hits = 0
            # 本帧仍停车。已确认的同一目标短暂消失后，可以在新帧直接续上。
            return None
        self.rank2_misses = 0
        self.rank2_target = target
        self.rank2_hits += 1
        self.target_point = bottom_center(target)
        return target if self.rank2_hits>=confirm_frames else None

    def _target_turn_deg(self, target):
        """按目标水平像素偏差与等效焦距计算相对转角（度，右正左负），不依赖测距。"""
        x, _ = bottom_center(target)
        if self.camera.fx > 0:
            fx = self.camera.fx * (self.width / self.camera.calib_width)
        else:
            fx = focal_length(self.width, self.camera.horizontal_fov_deg)
        return round(math.degrees(math.atan2(x - self.x0, fx)))

    def start_track(self, now=None):
        """新一轮追踪不沿用上轮确认次数。"""
        self.state = 'track'
        self._track_at = time.monotonic() if now is None else now
        self._track_phase = 'turn'
        self._track_turn_at = 0.
        self._recentered = False
        self._sliver_stepping = False
        self.rank2_target, self.target_point = None, None
        self.rank2_hits = 0
        self.rank2_misses = 0
        self._confirm_search_target(None)
        self._stop_at = None

    def _reset_search_turn(self):
        """清空单圈搜寻旋转的角度累计、停车分析与候选确认状态。"""
        self._confirm_search_target(None)
        self.search_start_angle = None
        self._last_angle = None
        self._turned_deg = 0
        self._stop_at = None
        self._stop_settle_ms = 0
        self._resume_guard_deg = None
        self._sliver_stepping = False

    def reset(self):
        """下一次run从Search重新开始；不复位物理场景，不在每帧调用。"""
        self.rank1_score = 0.
        self.rank1_target = self.rank2_target = self.target_point = None
        self.rank2_hits = 0
        self.rank2_misses = 0
        self.state, self.note = 'search', '准备搜寻'
        self.search_step, self.search_turn_sent = -1, False
        self.camera_value = self.config.get('search_camera_1',30)
        self._step_at, self._camera_at = 0., None
        self._track_at = float('-inf')
        self._track_phase = 'turn'
        self._track_turn_at = 0.
        self._recentered = False
        self._sliver_stepping = False
        self._sliver_step_at = 0.
        self._sliver_cooldown_until = float('-inf')
        self.align_hits = 0
        self._reset_search_turn()

    def _send_track_turn(self, target, now, note):
        """横向偏角超过死区时发送一次角度转向命令，并更新锁定框横坐标以防续丢。"""
        deg = self._target_turn_deg(target)
        if abs(deg) <= 3:
            return False
        x1, y1, x2, y2 = target['box']
        half_w = (x2 - x1) / 2.0
        cx = max(half_w, min(self.width - half_w, self.x0))
        self.rank2_target = dict(target, box=(cx - half_w, y1, cx + half_w, y2))
        self.cmd.move_stop()
        self.cmd.move_turn_angle(deg)
        self._track_phase = 'turning'
        self._track_turn_at = now
        self.align_hits = 0
        self.note = f'{note} ({deg:+d}°)'
        return True

    def run(self, objs, now=None, turn_done=None, safety_ahead=False):
        """每张新图调用一次，执行Search→Track，到位返回True，否则返回False。

        Args:
            objs: 当前检测列表，旧记忆项须标observed=False。
            now: 单调秒数，通常不传；电脑测试可传入仿真时钟。
            turn_done: 本次旋转是否完成，不传则读取cmd.turn_done。
            safety_ahead: 正前方是否有安全区，避免搜寻挪位冲入安全区。

        Returns:
            True表示追踪成功且已停车；False表示本次任务仍在继续。
        """
        if self.cmd is None:
            raise ValueError('[GoTo] run需要传入MyCMD动作接口')
        now = time.monotonic() if now is None else now
        if turn_done is None:
            turn_done = self.cmd.turn_done
        if self.state=='done':
            return True
        if self.state=='search':
            if self.search_step<0:
                self._next_search(now)
                return False
            if not self.view_ready(now):
                return False
            if self.search_step==2:
                target = self._confirm_search_target(self.first_rank(objs, now=now), now=now)
                if target is not None:
                    self.cmd.move_stop()
                    self.start_track(now)
                    self.rank2_target = target
                    self.note = '发现可用画面，停车进入追踪'
                elif safety_ahead:
                    self._next_search(now)
                else:
                    # 正数为向前挪位；原负值会反向倒车。
                    self.cmd.move_straight(abs(int(self.config.get('lost_move',200))))
                    self.cmd.move_turn(0)
                    duration = self.config.get('camera_settle_ms',400)+self.config.get('lost_move_ms',1000)
                    if (now-self._step_at)*1000>=duration:
                        self._next_search(now)
                return False
            if self._sliver_stepping:
                if not self.cmd.straight_done and (now - self._sliver_step_at) < 3.0:
                    return False
                self.cmd.move_stop()
                self._sliver_stepping = False
                self._stop_at = now
                self._stop_settle_ms = 200
                self._confirm_search_target(None)
                self.note = '前移5cm完成，重新确认目标'
                return False
            # 1) 记录本轮搜寻旋转的初始角度，并逐帧累加顺时针已转度数（含急停滑行）。
            if self.cmd.angle is None:
                self._last_angle = None
            elif self.search_start_angle is None:
                self.search_start_angle = self.cmd.angle
                self._last_angle = self.cmd.angle
                self._turned_deg = 0
            elif self._last_angle is None:
                self._last_angle = self.cmd.angle
            else:
                # 命令正数表示顺时针，STM32 航向顺时针减小。
                delta = (self.cmd.angle - self._last_angle + 180) % 360 - 180
                self._turned_deg += -delta
                self._last_angle = self.cmd.angle
            # 2) 旋转时不做 first_rank，只要画面有救援物块就先停车分析（30° 时仅在顶边露出极窄条且冷却期外则先前进 5cm）。
            raw_targets = self._targets(self._materials(objs))
            if self.search_step == 0:
                sliver_targets = [obj for obj in raw_targets if obj['box'][1] <= 2 and obj['box'][3] - obj['box'][1] < 28]
                targets = [obj for obj in raw_targets if obj not in sliver_targets]
            else:
                sliver_targets = []
                targets = raw_targets
            if not targets and sliver_targets and not safety_ahead and self._stop_at is None and now >= self._sliver_cooldown_until:
                self.cmd.move_stop()
                self.search_turn_sent = False
                self.cmd.move_straight_dis(5)
                self._sliver_stepping = True
                self._sliver_step_at = now
                self._sliver_cooldown_until = now + 5.0
                self.note = '顶边发现窄条目标，前进5cm后重新确认'
                return False
            has_targets = bool(targets)
            if not has_targets:
                self._resume_guard_deg = None
            # 3) 停车后按时间窗口分析：前 300ms 刹稳，之后连续 200ms 稳定进 track，满 1s 未确认则续转剩余度数。
            if self._stop_at is not None:
                elapsed_ms = (now - self._stop_at) * 1000
                if elapsed_ms < self._stop_settle_ms:
                    return False
                target = self._confirm_search_target(self.first_rank(objs, now=now), now=now)
                if target is not None:
                    self.cmd.move_stop()
                    self.start_track(now)
                    self.rank2_target = target
                    self.note = '发现可用画面，停车进入追踪'
                    return False
                stop_ms = float(self.config.get('search_stop_ms', 1000))
                if elapsed_ms < stop_ms:
                    return False
                self._stop_at = None
                self._confirm_search_target(None)
                self._resume_guard_deg = (self._turned_deg + 8) if has_targets else None
            # 4) 见目标立停；未停车分析时发送或继续旋转剩余度数。
            if has_targets and (self._resume_guard_deg is None or self._turned_deg >= self._resume_guard_deg):
                was_turning = self.search_turn_sent
                self.cmd.move_stop()
                self.search_turn_sent = False
                self._stop_at = now
                self._stop_settle_ms = 300 if was_turning else 0
                self._confirm_search_target(None)
                self.note = '发现目标，停车分析画面'
                return False
            if not self.search_turn_sent:
                if self.search_start_angle is None:
                    self.note = '等待 STM32 上报导航角度'
                    return False
                remaining = 360 - round(max(0., self._turned_deg))
                if remaining <= 3:
                    self._next_search(now)
                    return False
                self.search_turn_sent = self.cmd.move_turn_angle(remaining)
                if self.search_turn_sent:
                    self._step_at = now
                    if remaining < 360:
                        self.note = f'未确认目标，继续旋转剩余 {remaining}°'
                else:
                    self.note = '等待 STM32 上报导航角度'
            elif turn_done or self._turned_deg >= 357:
                self._next_search(now)
            elif now - self._step_at >= 22:
                # 未收到角度到位时先停车，留在原地重新搜寻。
                self.reset()
                self._next_search(now)
                self.note = '搜寻转向未收到到位角度，停车重新搜寻'
            return False
        if self._track_phase == 'turn':
            if not self.view_ready(now):
                self.cmd.move_stop()
                return False
            if self.rank2_target is not None and self._send_track_turn(self.rank2_target, now, '先转向对准目标'):
                return False
            # 未执行转向时搜寻阶段已停车确认过，跳过额外的 0.25s 转向稳态等待。
            self._track_at = now - .25
            self._track_phase = 'drive'
        if self._track_phase == 'turning':
            if not turn_done and now - self._track_turn_at < 5.0:
                return False
            self.cmd.move_stop()
            self._track_phase = 'drive'
            self._track_at = now
            self.note = '转向完成，准备直行靠近'
            return False
        if not self.view_ready(now) or now - self._track_at < .25:
            self.cmd.move_stop()
            return False
        if now - self._track_at > 25.0:
            self.cmd.move_stop()
            self.skip_point = bottom_center(self.rank2_target) if self.rank2_target else None
            self.skip_until = now + 6.0
            self.reset()
            self._next_search(now)
            self.note = '追踪超时，重新搜寻'
            return False
        target = self.second_rank(objs)
        if target is None:
            self.cmd.move_stop()
            self.align_hits = 0
            self.note = '目标未确认，停车等新帧'
            if self.rank2_target is None:
                step = self.search_step
                self.reset()
                self.search_step = step
                self._next_search(now)
                self.note = '目标丢失，重新搜寻'
            return False
        cam1 = int(self.config.get('search_camera_1', 30))
        x,y = bottom_center(target)
        if self.camera_value != cam1 and y >= .62 * self.height:
            # 远搜 20° 追近后切回 30°，按俯角差更新锁定框纵坐标以续上同一目标。
            self.cmd.move_stop()
            x1, y1, x2, y2 = target['box']
            dy_proj = project_row(y2, self.height, self.width, cam1 - self.camera_value, camera=self.camera, x=x) - y2
            self.rank2_target = dict(target, box=(x1, max(0., y1 + dy_proj), x2, max(1., min(self.height - 1., y2 + dy_proj))))
            self.camera_value = cam1
            self._camera_at = now
            self._track_at = now
            self.cmd.camera(cam1)
            self.align_hits = 0
            self.note = '远距目标接近，切回标准搜寻视角继续追踪'
            return False
        dx,dy = x-self.x0,y-self.y0
        tolerance = self.config.get('align_px',20)
        dx_thres = self.config.get('dx_thres', tolerance)
        dy_thres = self.config.get('dy_thres', tolerance)
        x_aligned, y_aligned = track_dead_zone(dx, dy, dx_thres, dy_thres)
        # 已经进死区发过停车后，允许短暂滑行到 ±110px 内继续停车计数，避免急停过冲又倒车震荡。
        coasting_stop = self.align_hits > 0 and abs(dy) <= max(dy_thres, 110)
        if self.camera_value == cam1 and (y_aligned or coasting_stop):
            if not self._recentered and abs(dx) > max(dx_thres, 95):
                if self._send_track_turn(target, now, '横向偏移过大，补充转向对准'):
                    self._recentered = True
                    return False
            self.cmd.move_stop()
            self.align_hits += 1
            if self.align_hits>=self.config.get('confirm_frames',3):
                self.state, self.note = 'done', f'追踪到位，停车 (dx={dx:.1f}, dy={dy:.1f})'
                return True
            return False
        self.align_hits = 0
        turn = 0 if x_aligned else int(dx)
        forward = 0 if y_aligned else int(dy * 1.5 if dy < -120 else dy)
        self.cmd.move_turn(turn)
        # 图像纵向误差前负后正，发给 STM32 时取反。
        self.cmd.move_straight(-forward)
        self.note = '追踪目标：前正后负、右正左负'
        return False

    def view_ready(self, now):
        """相机位置改变后只等最短稳定时间，不伪造实际角度反馈。"""
        return self._camera_at is None or (now-self._camera_at)*1000>=self.config.get('camera_settle_ms',400)

    def _next_search(self, now):
        """一条转角命令只发一次，步骤变化留在本类。"""
        self.search_step = (self.search_step+1)%3
        self.cmd.move_stop()
        cam1 = int(self.config.get('search_camera_1', 30))
        camera = int(self.config.get('search_camera_2', cam1)) if self.search_step == 1 else cam1
        if self.camera_value!=camera or self._camera_at is None:
            self._camera_at = now
            self.camera_value = camera
            self.cmd.camera(camera)
        self.search_turn_sent = False
        self._reset_search_turn()
        self._step_at = now
        self.note = '搜寻救援目标'
