"""
Leader-Follower 编队控制仿真 — Python (Pygame)
"""

import math
import random
import sys

import pygame

WIDTH = 800           # 仿真区域宽度
HEIGHT = 600          # 仿真区域高度
PANEL_WIDTH = 260     # 右侧参数面板宽度
WINDOW_WIDTH = WIDTH + PANEL_WIDTH
WINDOW_HEIGHT = HEIGHT
FPS = 60              # 目标帧率

# 默认参数
DEFAULT_NUM_FOLLOWERS = 5
DEFAULT_MAX_SPEED = 6.0
DEFAULT_MAX_FORCE = 1.0
DEFAULT_MOUSE_STRENGTH = 0.5
DEFAULT_FORMATION_SPACING = 55.0
DEFAULT_ORBIT_ANGULAR_VEL = 4.0
DEFAULT_CONTROL_GAIN = 0.06

# 虚拟参考点（在 leader 局部坐标系中预先指定）
# 三距离模式使用的虚拟参考点
TD_VREF_LEFT_LOCAL = (60.0, 40.0)
TD_VREF_RIGHT_LOCAL = (60.0, -40.0)

# 角度+角度模式使用的虚拟参考点
AA_VREF_LEFT_LOCAL = (80.0, 80.0)
AA_VREF_RIGHT_LOCAL = (80.0, -80.0)

# 模式编号（3 种定位方法 × 2 种编队类型 = 6 种场景）
MODE_DA_FIXED = 0           # 距离+角度 × 三角队形
MODE_DA_ORBIT = 1           # 距离+角度 × 环绕
MODE_TD_FIXED = 2           # 三距离 × 三角队形
MODE_TD_ORBIT = 3           # 三距离 × 环绕
MODE_AA_FIXED = 4           # 角度+角度 × 三角队形
MODE_AA_ORBIT = 5           # 角度+角度 × 环绕
MODE_CUSTOM = 6             # 自定义编队
NUM_MODES = 7

MODE_NAMES = [
    "A: 距离+角度 | 三角队形",
    "B: 距离+角度 | 环绕轨道",
    "C: 三距离 | 三角队形",
    "D: 三距离 | 环绕轨道",
    "E: 角度+角度 | 三角队形",
    "F: 角度+角度 | 环绕轨道",
    "G: 自定义编队",
]

MODE_SHORT = [
    "DA+Fixed",
    "DA+Orbit",
    "3Dist+Fixed",
    "3Dist+Orbit",
    "AA+Fixed",
    "AA+Orbit",
    "Custom",
]

# ========================================
# 颜色
# ========================================
COLOR_BG = (15, 15, 25)
COLOR_PANEL_BG = (25, 25, 40)
COLOR_TEXT = (200, 220, 240)
COLOR_TITLE = (0, 220, 255)
COLOR_SEPARATOR = (60, 60, 90)
COLOR_SLIDER_BG = (50, 50, 70)
COLOR_SLIDER_FG = (0, 180, 220)
COLOR_SLIDER_HANDLE = (0, 240, 200)
COLOR_BUTTON = (40, 60, 90)
COLOR_BUTTON_HOVER = (50, 80, 120)
COLOR_BUTTON_TEXT = (200, 230, 255)

COLOR_LEADER = (255, 200, 0)            
COLOR_LEADER_OUTLINE = (255, 255, 100)  
COLOR_FOLLOWER = (0, 200, 255)         
COLOR_FOLLOWER_OUTLINE = (0, 255, 200)  
COLOR_TARGET = (255, 80, 80)         
COLOR_ERROR_VEC = (255, 150, 50)        
COLOR_FORMATION = (60, 80, 120)         
COLOR_ORBIT_RING = (50, 90, 140)        
COLOR_VREF = (200, 50, 255)             
COLOR_HEADING_LINE = (255, 220, 50)     

# Leader 漫游
LEADER_WANDER_STRENGTH = 0.08
LEADER_CRUISE_SPEED = 2.0
LEADER_DAMPING = 0.98

# Follower 控制阻尼系数
FOLLOWER_DAMPING = 0.12


# ========================================
# 二维向量辅助函数
# ========================================
def vec2_add(a, b):
    """向量加法"""
    return (a[0] + b[0], a[1] + b[1])


def vec2_sub(a, b):
    """向量减法"""
    return (a[0] - b[0], a[1] - b[1])


def vec2_scale(v, s):
    """向量缩放"""
    return (v[0] * s, v[1] * s)


def vec2_mag(v):
    """向量模长"""
    return math.sqrt(v[0] * v[0] + v[1] * v[1])


def vec2_normalize(v):
    """向量归一化，零向量返回 (0,0)"""
    m = vec2_mag(v)
    if m < 1e-10:
        return (0.0, 0.0)
    return (v[0] / m, v[1] / m)


def vec2_limit(v, max_val):
    """将向量模长限制在 max_val 以内"""
    m = vec2_mag(v)
    if m > max_val:
        return vec2_scale(vec2_normalize(v), max_val)
    return v


def vec2_dist(a, b):
    """两点欧氏距离"""
    dx = a[0] - b[0]
    dy = a[1] - b[1]
    return math.sqrt(dx * dx + dy * dy)


def vec2_diff_torus(a, b):
    """环绕边界下的最短距离向量 (a - b)"""
    dx = a[0] - b[0]
    dy = a[1] - b[1]
    if dx > WIDTH / 2:
        dx -= WIDTH
    elif dx < -WIDTH / 2:
        dx += WIDTH
    if dy > HEIGHT / 2:
        dy -= HEIGHT
    elif dy < -HEIGHT / 2:
        dy += HEIGHT
    return (dx, dy)


def vec2_dist_torus(a, b):
    """环绕边界下的最短距离"""
    d = vec2_diff_torus(a, b)
    return math.sqrt(d[0] * d[0] + d[1] * d[1])


def wrap_position(pos):
    """将坐标环绕到仿真区域内"""
    x, y = pos
    x = x % WIDTH
    y = y % HEIGHT
    return (x, y)


def local_to_global(leader_pos, heading, local_offset):
    """
    将 leader 局部坐标系中的偏移量变换到全局坐标系。
    """
    cos_h = math.cos(heading)
    sin_h = math.sin(heading)
    dx, dy = local_offset
    gx = leader_pos[0] + dx * cos_h - dy * sin_h
    gy = leader_pos[1] + dx * sin_h + dy * cos_h
    return (gx, gy)

def compute_leader_input_from_mouse(leader_pos, mouse_pos, mouse_left,
                                     mouse_right, strength):
    """
    根据鼠标位置和按键状态，计算施加给 leader 的力。
    """
    if not mouse_left and not mouse_right:
        return (0.0, 0.0)

    diff = vec2_diff_torus(mouse_pos, leader_pos)
    d = vec2_mag(diff)
    if d < 20.0:
        return (0.0, 0.0)

    direction = vec2_normalize(diff)

    if mouse_left:
        return vec2_scale(direction, strength)
    else:
        return vec2_scale(direction, -strength)


def generate_fixed_triangle_offsets(num_followers, spacing):
    """
    生成固定三角编队中每个 follower 的目标偏移量（在 leader 局部坐标系下）。
    """
    offsets = []
    row = 1
    remaining = num_followers
    row_gap = spacing * math.sqrt(3.0) / 2.0   # 等边三角形行间距

    while remaining > 0:
        count_in_row = row + 1                   # 第 row 排有 (row+1) 个
        actual = min(count_in_row, remaining)

        for j in range(actual):
            x_local = -row * row_gap             # 在 leader 后方
            # 横向居中排列
            if actual == 1:
                y_local = 0.0
            else:
                y_local = (j / (actual - 1) - 0.5) * (actual - 1) * spacing
            offsets.append((x_local, y_local))

        remaining -= actual
        row += 1

    return offsets

def generate_orbit_offsets(num_followers, desired_spacing, angular_velocity,
                           time):
    """
    生成环绕模式中每个 follower 的目标偏移量（在 leader 局部坐标系下）。    
    """
    min_radius = 40.0
    radius = max(min_radius, num_followers * desired_spacing / (2.0 * math.pi))

    offsets = []
    for i in range(num_followers):
        phase = 2.0 * math.pi * i / num_followers
        angle = angular_velocity * time + phase
        x_local = radius * math.cos(angle)
        y_local = radius * math.sin(angle)
        offsets.append((x_local, y_local))

    return offsets

def generate_custom_offsets(num_followers, spacing, time):
    """
    【任务 2】自定义编队形状
    请在此函数中计算并返回 num_followers 个 follower 的局部坐标系目标偏移量。
    可利用 spacing (期望间距) 或 time (当前仿真时间) 实现动态编队。
    
    返回格式要求: 包含 num_followers 个 (x, y) 元组的列表。
    """
    offsets = []
    # TODO: 返回对应的自定义坐标列表，例如可以是一个环绕、V字、一字长蛇阵等。
    # for i in range(num_followers):
    #     offsets.append((x_local, y_local))

    # 默认返回全 0，以免报错
    for i in range(num_followers):
        offsets.append((0.0, 0.0))
    return offsets

def compute_distance_angle_control(follower_pos, follower_vel, target_global_pos, gain, max_force):
    """
    【任务 1】实现距离+角度控制律
    目标：根据给定的目标全局坐标（target_global_pos），计算 follower 的控制力。
    要求：参考比例-微分（PD）控制原则。
         控制力 = gain × 位置误差 − FOLLOWER_DAMPING × 当前速度。
         误差需考虑环绕拓扑环境，最大力幅值不超过 max_force。
    提示：可使用 vec2_diff_torus, vec2_scale, vec2_sub, vec2_limit 等辅助函数。
    """
    force = (0.0, 0.0)
    # TODO: 在此补全距离+角度控制律
    return force

def compute_virtual_reference_points(leader_pos, leader_heading, left_local, right_local):
    """
    计算控制律使用的两个虚拟参考点。
    """
    left_global = local_to_global(
        leader_pos, leader_heading, left_local)
    right_global = local_to_global(
        leader_pos, leader_heading, right_local)
    return wrap_position(left_global), wrap_position(right_global)


def compute_three_distance_control(follower_pos, follower_vel, anchor_positions, desired_distances, gain, max_force):
    """
    三距离控制律的实现。
    三个非共线锚点共同确定唯一目标位置。控制力沿三个径向方向
    分别施加距离误差反馈，并叠加速度阻尼。
    """
    force = (0.0, 0.0)
    for anchor_pos, desired_dist in zip(anchor_positions, desired_distances):
        diff = vec2_diff_torus(anchor_pos, follower_pos)
        d_cur = vec2_mag(diff)
        direction = vec2_normalize(diff)
        radial_force = vec2_scale(direction, gain * (d_cur - desired_dist))
        force = vec2_add(force, radial_force)

    force = vec2_sub(force, vec2_scale(follower_vel, FOLLOWER_DAMPING))
    return vec2_limit(force, max_force)


def compute_angle_angle_control(follower_pos, follower_vel, ref_positions, desired_angles, leader_heading, gain, max_force):
    """
    角度+角度控制律的实现。
    从两个非共线虚拟参考点分别测量到 follower 的方位角（相对于
    leader 局部坐标系），两条方位线的交点唯一确定目标位置。
    控制力沿各参考点的切向方向施加角度误差反馈，并叠加速度阻尼。
    """
    force = (0.0, 0.0)
    for ref_pos, desired_angle in zip(ref_positions, desired_angles):
        diff = vec2_diff_torus(follower_pos, ref_pos)
        d = vec2_mag(diff)
        if d < 1e-6:
            continue

        # 当前方位角（全局坐标系下，从参考点指向 follower）
        current_angle_global = math.atan2(diff[1], diff[0])
        # 转换到 leader 局部坐标系
        current_angle_local = current_angle_global - leader_heading

        # 角度误差（归一化到 [-π, π]）
        angle_error = desired_angle - current_angle_local
        angle_error = math.atan2(math.sin(angle_error),
                                 math.cos(angle_error))

        # 切向方向（逆时针垂直于径向）
        tangent = (-diff[1] / d, diff[0] / d)
        # 切向力与角度误差和距离成正比
        tangential_force = vec2_scale(tangent, gain * angle_error * d)
        force = vec2_add(force, tangential_force)

    force = vec2_sub(force, vec2_scale(follower_vel, FOLLOWER_DAMPING))
    return vec2_limit(force, max_force)




# ========================================
# Leader
# ========================================
class Leader:
    """
    Leader 是一个独立的主动体，具有位置、速度、加速度。
    它持续运动（漫游行为），并可通过鼠标交互进行吸引/排斥操控。
    """

    def __init__(self, x, y):
        self.pos = (x, y)
        angle = random.uniform(0, 2 * math.pi)
        self.vel = (math.cos(angle) * LEADER_CRUISE_SPEED,
                    math.sin(angle) * LEADER_CRUISE_SPEED)
        self.acc = (0.0, 0.0)
        self.heading = angle               # 朝向角（弧度）
        self.wander_angle = angle           # 漫游方向角

    def apply_force(self, force):
        self.acc = vec2_add(self.acc, force)

    def update(self, max_speed):
        # 漫游行为：缓慢随机改变行进方向，使 leader 持续运动
        self.wander_angle += random.uniform(-0.3, 0.3)
        wander_force = (math.cos(self.wander_angle) * LEADER_WANDER_STRENGTH,
                        math.sin(self.wander_angle) * LEADER_WANDER_STRENGTH)
        self.acc = vec2_add(self.acc, wander_force)

        # 如果速度过低，施加一个沿朝向的推力维持巡航
        speed = vec2_mag(self.vel)
        if speed < LEADER_CRUISE_SPEED * 0.5 and speed > 1e-6:
            cruise_push = vec2_scale(vec2_normalize(self.vel), 0.05)
            self.acc = vec2_add(self.acc, cruise_push)

        # 更新速度（带阻尼）
        self.vel = vec2_add(self.vel, self.acc)
        self.vel = vec2_scale(self.vel, LEADER_DAMPING)
        self.vel = vec2_limit(self.vel, max_speed)

        # 更新位置
        self.pos = vec2_add(self.pos, self.vel)
        self.acc = (0.0, 0.0)

        # 更新朝向角（基于速度方向，忽略零速时刻）
        if vec2_mag(self.vel) > 0.1:
            self.heading = math.atan2(self.vel[1], self.vel[0])

    def wrap_edges(self):
        self.pos = wrap_position(self.pos)


# ========================================
# Follower
# ========================================
class Follower:
    """
    Follower 是跟踪 leader 的编队成员。
    它没有自主行为，完全由控制律驱动以维持编队关系。
    """

    def __init__(self, x, y):
        self.pos = (x, y)
        self.vel = (0.0, 0.0)
        self.acc = (0.0, 0.0)

    def apply_force(self, force):
        self.acc = vec2_add(self.acc, force)

    def update(self, max_speed):
        self.vel = vec2_add(self.vel, self.acc)
        self.vel = vec2_limit(self.vel, max_speed)
        self.pos = vec2_add(self.pos, self.vel)
        self.acc = (0.0, 0.0)

    def wrap_edges(self):
        self.pos = wrap_position(self.pos)


# ========================================
# 绘制
# ========================================
def draw_triangle(surface, pos, heading, size, fill_color, outline_color):
    """
    绘制朝向与速度方向一致的三角形。
    """
    p1 = (pos[0] + math.cos(heading) * size,
          pos[1] + math.sin(heading) * size)
    p2 = (pos[0] + math.cos(heading + 2.5) * size * 0.6,
          pos[1] + math.sin(heading + 2.5) * size * 0.6)
    p3 = (pos[0] + math.cos(heading - 2.5) * size * 0.6,
          pos[1] + math.sin(heading - 2.5) * size * 0.6)
    pygame.draw.polygon(surface, fill_color, [p1, p2, p3])
    pygame.draw.polygon(surface, outline_color, [p1, p2, p3], 1)


def draw_leader(surface, leader):
    """绘制 Leader"""
    draw_triangle(surface, leader.pos, leader.heading, 12,
                  COLOR_LEADER, COLOR_LEADER_OUTLINE)
    # 外圈光晕
    pygame.draw.circle(surface, (255, 200, 0, 60),
                       (int(leader.pos[0]), int(leader.pos[1])), 16, 1)


def draw_follower(surface, follower):
    """绘制 Follower"""
    speed = vec2_mag(follower.vel)
    if speed > 0.1:
        heading = math.atan2(follower.vel[1], follower.vel[0])
    else:
        heading = 0.0
    draw_triangle(surface, follower.pos, heading, 8,
                  COLOR_FOLLOWER, COLOR_FOLLOWER_OUTLINE)


def draw_debug_info(surface, leader, followers, target_positions,
                    mode, vref_positions, orbit_radius):
    """
    调试信息：
    - Leader 朝向线
    - 各 follower 的目标点与误差向量
    - 编队轮廓（固定三角形 / 轨道环）
    - 虚拟参考点
    """
    debug_surface = pygame.Surface((WIDTH, HEIGHT), pygame.SRCALPHA)

    # 1. Leader 朝向线
    head_end = (leader.pos[0] + math.cos(leader.heading) * 35,
                leader.pos[1] + math.sin(leader.heading) * 35)
    pygame.draw.line(debug_surface, COLOR_HEADING_LINE,
                     (int(leader.pos[0]), int(leader.pos[1])),
                     (int(head_end[0]), int(head_end[1])), 2)

    # 2. 目标点 + 误差向量
    for i, follower in enumerate(followers):
        if i >= len(target_positions):
            break
        tp = target_positions[i]
        tp_wrapped = wrap_position(tp)

        # 目标点（小十字）
        tx, ty = int(tp_wrapped[0]), int(tp_wrapped[1])
        cross_sz = 5
        pygame.draw.line(debug_surface, COLOR_TARGET,
                         (tx - cross_sz, ty), (tx + cross_sz, ty), 2)
        pygame.draw.line(debug_surface, COLOR_TARGET,
                         (tx, ty - cross_sz), (tx, ty + cross_sz), 2)

        # 误差向量（从 follower 指向目标）
        fx, fy = int(follower.pos[0]), int(follower.pos[1])
        if vec2_dist((fx, fy), (tx, ty)) < WIDTH / 2:
            pygame.draw.line(debug_surface, COLOR_ERROR_VEC,
                             (fx, fy), (tx, ty), 1)

    # 3. 编队轮廓辅助线
    is_orbit = (mode == MODE_DA_ORBIT or mode == MODE_TD_ORBIT
                or mode == MODE_AA_ORBIT)
    if is_orbit and orbit_radius > 0:
        # 轨道环
        pygame.draw.circle(debug_surface, COLOR_ORBIT_RING,
                           (int(leader.pos[0]), int(leader.pos[1])),
                           int(orbit_radius), 1)
    else:
        # 固定编队：连接所有目标点的轮廓
        if len(target_positions) >= 2:
            pts = [wrap_position(tp) for tp in target_positions]
            # 画连线（包括首尾）
            int_pts = [(int(p[0]), int(p[1])) for p in pts]
            for j in range(len(int_pts)):
                p_a = int_pts[j]
                p_b = int_pts[(j + 1) % len(int_pts)]
                # 仅绘制距离合理的连线（避免跨越 torus 的长线）
                if vec2_dist(p_a, p_b) < WIDTH / 2:
                    pygame.draw.line(debug_surface, COLOR_FORMATION,
                                     p_a, p_b, 1)

    # 4. 虚拟参考点（三距离模式显示两个；错误模式显示一个）
    if vref_positions:
        lx, ly = int(leader.pos[0]), int(leader.pos[1])
        for vref_pos in vref_positions:
            vx, vy = int(vref_pos[0]), int(vref_pos[1])
            pygame.draw.circle(debug_surface, COLOR_VREF, (vx, vy), 6, 2)
            if vec2_dist((lx, ly), (vx, vy)) < WIDTH / 2:
                pygame.draw.line(debug_surface, COLOR_VREF,
                                 (lx, ly), (vx, vy), 1)

    surface.blit(debug_surface, (0, 0))


# ========================================
# 滑块控件
# ========================================
class Slider:
    """参数滑块 UI 控件"""

    def __init__(self, x, y, width, min_val, max_val, init_val, label,
                 is_int=False):
        self.x = x
        self.y = y
        self.width = width
        self.height = 14
        self.min_val = min_val
        self.max_val = max_val
        self.value = init_val
        self.label = label
        self.is_int = is_int
        self.dragging = False
        self.handle_radius = 8

    def _val_to_x(self):
        ratio = (self.value - self.min_val) / (self.max_val - self.min_val)
        return self.x + ratio * self.width

    def _x_to_val(self, mx):
        ratio = max(0.0, min(1.0, (mx - self.x) / self.width))
        val = self.min_val + ratio * (self.max_val - self.min_val)
        if self.is_int:
            val = round(val)
        return val

    def handle_event(self, event):
        if event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
            mx, my = event.pos
            hx = self._val_to_x()
            hy = self.y + self.height // 2
            if (abs(mx - hx) < self.handle_radius + 4 and
                    abs(my - hy) < self.handle_radius + 4):
                self.dragging = True
            elif (self.x <= mx <= self.x + self.width and
                  self.y - 2 <= my <= self.y + self.height + 2):
                self.value = self._x_to_val(mx)
                self.dragging = True
        elif event.type == pygame.MOUSEBUTTONUP and event.button == 1:
            self.dragging = False
        elif event.type == pygame.MOUSEMOTION and self.dragging:
            self.value = self._x_to_val(event.pos[0])

    def draw(self, surface, font):
        if self.is_int:
            text = f"{self.label}: {int(self.value)}"
        else:
            text = f"{self.label}: {self.value:.2f}"
        label_surf = font.render(text, True, COLOR_TEXT)
        surface.blit(label_surf, (self.x, self.y - 18))
        track_rect = pygame.Rect(self.x, self.y + 3,
                                 self.width, self.height - 6)
        pygame.draw.rect(surface, COLOR_SLIDER_BG, track_rect,
                         border_radius=4)
        fill_w = self._val_to_x() - self.x
        fill_rect = pygame.Rect(self.x, self.y + 3, fill_w,
                                self.height - 6)
        pygame.draw.rect(surface, COLOR_SLIDER_FG, fill_rect,
                         border_radius=4)
        hx = int(self._val_to_x())
        hy = self.y + self.height // 2
        pygame.draw.circle(surface, COLOR_SLIDER_HANDLE, (hx, hy),
                           self.handle_radius)
        pygame.draw.circle(surface, (255, 255, 255), (hx, hy),
                           self.handle_radius - 3)

    def get_value(self):
        return int(self.value) if self.is_int else self.value


# ========================================
# 按钮控件
# ========================================
class Button:
    """按钮 UI 控件"""

    def __init__(self, x, y, width, height, text):
        self.rect = pygame.Rect(x, y, width, height)
        self.text = text
        self.hovered = False

    def handle_event(self, event):
        if event.type == pygame.MOUSEMOTION:
            self.hovered = self.rect.collidepoint(event.pos)
        if event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
            if self.rect.collidepoint(event.pos):
                return True
        return False

    def draw(self, surface, font, highlight=False):
        if highlight:
            color = COLOR_SLIDER_FG
        elif self.hovered:
            color = COLOR_BUTTON_HOVER
        else:
            color = COLOR_BUTTON
        pygame.draw.rect(surface, color, self.rect, border_radius=6)
        pygame.draw.rect(surface, COLOR_SEPARATOR, self.rect, 1,
                         border_radius=6)
        text_surf = font.render(self.text, True, COLOR_BUTTON_TEXT)
        tx = self.rect.x + (self.rect.width - text_surf.get_width()) // 2
        ty = self.rect.y + (self.rect.height - text_surf.get_height()) // 2
        surface.blit(text_surf, (tx, ty))


# ========================================
# 主程序
# ========================================
def main():
    pygame.init()
    screen = pygame.display.set_mode((WINDOW_WIDTH, WINDOW_HEIGHT))
    pygame.display.set_caption(
        "Leader-Follower 编队控制 — Python / Pygame")
    clock = pygame.time.Clock()

    # 字体初始化
    try:
        font_title = pygame.font.SysFont("Microsoft YaHei", 18, bold=True)
        font_label = pygame.font.SysFont("Microsoft YaHei", 13)
        font_info = pygame.font.SysFont("Microsoft YaHei", 12)
    except Exception:
        font_title = pygame.font.SysFont(None, 22, bold=True)
        font_label = pygame.font.SysFont(None, 16)
        font_info = pygame.font.SysFont(None, 14)

    # ---- 参数面板布局 ----
    panel_x = WIDTH + 15
    slider_w = PANEL_WIDTH - 30
    y_cursor = 50

    slider_spacing_px = 44       # 每个滑块占据的垂直像素

    slider_configs = [
        # (标签, 最小值, 最大值, 默认值, 是否整数)
        ("Follower 数量",    2.0,   20.0,  float(DEFAULT_NUM_FOLLOWERS), True),
        ("最大速度",         1.0,   10.0,  DEFAULT_MAX_SPEED,            False),
        ("最大加速度",       0.05,   1.5,  DEFAULT_MAX_FORCE,            False),
        ("鼠标作用力",       0.1,    3.0,  DEFAULT_MOUSE_STRENGTH,       False),
        ("编队间距",        25.0,  120.0,  DEFAULT_FORMATION_SPACING,    False),
        ("环绕角速度",       1.0,    8.0,  DEFAULT_ORBIT_ANGULAR_VEL,    False),
        ("控制增益",        0.01,   0.15,  DEFAULT_CONTROL_GAIN,         False),
    ]

    sliders = []
    for label, mn, mx, init, is_int in slider_configs:
        sliders.append(Slider(panel_x, y_cursor, slider_w, mn, mx, init,
                              label, is_int))
        y_cursor += slider_spacing_px

    param_keys = ['num_followers', 'max_speed', 'max_force',
                  'mouse_strength', 'formation_spacing',
                  'orbit_angular_vel', 'control_gain']

    # ---- 按钮 ----
    y_cursor += 8
    btn_height = 28
    btn_gap = 32

    btn_mode = Button(panel_x, y_cursor, slider_w, btn_height,
                      "切换模式 (1-7)")
    y_cursor += btn_gap
    btn_reset = Button(panel_x, y_cursor, slider_w, btn_height,
                       "重置 (R)")
    y_cursor += btn_gap
    btn_pause = Button(panel_x, y_cursor, slider_w, btn_height,
                       "暂停 / 继续 (Space)")
    y_cursor += btn_gap
    btn_debug = Button(panel_x, y_cursor, slider_w, btn_height,
                       "调试显示 开/关 (D)")
    buttons = [btn_mode, btn_reset, btn_pause, btn_debug]

    # ---- 仿真状态 ----
    current_mode = MODE_DA_FIXED
    paused = False
    show_debug = False
    sim_time = 0.0
    prev_num_followers = DEFAULT_NUM_FOLLOWERS

    # 用于调试绘制的缓存
    cached_targets = []
    cached_vrefs = []
    cached_orbit_radius = 0.0

    # ---- 初始化 Leader 和 Followers ----
    def create_leader():
        return Leader(WIDTH / 2, HEIGHT / 2)

    def create_followers(n, leader):
        """在 leader 附近的编队初始位置生成 followers"""
        offsets = generate_fixed_triangle_offsets(n,
                                                  DEFAULT_FORMATION_SPACING)
        result = []
        for dx, dy in offsets:
            gpos = local_to_global(leader.pos, leader.heading, (dx, dy))
            gpos = wrap_position(gpos)
            result.append(Follower(gpos[0], gpos[1]))
        return result

    leader = create_leader()
    followers = create_followers(DEFAULT_NUM_FOLLOWERS, leader)

    # ---- 主循环 ----
    running = True
    while running:
        dt = clock.tick(FPS) / 1000.0
        current_fps = clock.get_fps()

        # ======== 事件处理 ========
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
                break

            if event.type == pygame.KEYDOWN:
                if event.key == pygame.K_SPACE:
                    paused = not paused
                elif event.key == pygame.K_r:
                    leader = create_leader()
                    n = sliders[param_keys.index('num_followers')].get_value()
                    followers = create_followers(n, leader)
                    sim_time = 0.0
                elif event.key == pygame.K_d:
                    show_debug = not show_debug
                elif event.key == pygame.K_ESCAPE:
                    running = False
                    break
                elif event.key == pygame.K_1:
                    current_mode = MODE_DA_FIXED
                elif event.key == pygame.K_2:
                    current_mode = MODE_DA_ORBIT
                elif event.key == pygame.K_3:
                    current_mode = MODE_TD_FIXED
                elif event.key == pygame.K_4:
                    current_mode = MODE_TD_ORBIT
                elif event.key == pygame.K_5:
                    current_mode = MODE_AA_FIXED
                elif event.key == pygame.K_6:
                    current_mode = MODE_AA_ORBIT
                elif event.key == pygame.K_7:
                    current_mode = MODE_CUSTOM

            # 滑块事件
            for s in sliders:
                s.handle_event(event)

            # 按钮事件
            if btn_mode.handle_event(event):
                current_mode = (current_mode + 1) % NUM_MODES
            if btn_reset.handle_event(event):
                leader = create_leader()
                n = sliders[param_keys.index('num_followers')].get_value()
                followers = create_followers(n, leader)
                sim_time = 0.0
            if btn_pause.handle_event(event):
                paused = not paused
            if btn_debug.handle_event(event):
                show_debug = not show_debug

        if not running:
            break
        params = {}
        for i, key in enumerate(param_keys):
            params[key] = sliders[i].get_value()

        cur_num = int(params['num_followers'])
        if cur_num != prev_num_followers:
            followers = create_followers(cur_num, leader)
            prev_num_followers = cur_num

        # ======== 物理更新 ========
        if not paused:
            sim_time += dt

            max_speed = params['max_speed']
            max_force = params['max_force']
            mouse_strength = params['mouse_strength']
            formation_spacing = params['formation_spacing']
            orbit_angular_vel = params['orbit_angular_vel']
            control_gain = params['control_gain']

            # ---- 1. 更新 Leader ----
            mouse_btns = pygame.mouse.get_pressed()
            mouse_pos = pygame.mouse.get_pos()

            # 鼠标仅在仿真区内生效
            if mouse_pos[0] < WIDTH:
                mouse_force = compute_leader_input_from_mouse(
                    leader.pos, mouse_pos,
                    mouse_btns[0], mouse_btns[2],
                    mouse_strength)
                leader.apply_force(mouse_force)

            leader.update(max_speed * 1.2)  # leader 稍快于 follower
            leader.wrap_edges()

            # ---- 2. 计算编队目标偏移（scenario 层）----
            is_orbit = (current_mode == MODE_DA_ORBIT or
                        current_mode == MODE_TD_ORBIT or
                        current_mode == MODE_AA_ORBIT)

            if is_orbit:
                local_offsets = generate_orbit_offsets(
                    len(followers), formation_spacing,
                    orbit_angular_vel, sim_time)
            elif current_mode == MODE_CUSTOM:
                local_offsets = generate_custom_offsets(
                    len(followers), formation_spacing, sim_time)
            else:
                local_offsets = generate_fixed_triangle_offsets(
                    len(followers), formation_spacing)

            # 将局部偏移变换到全局坐标
            target_positions = []
            for offset in local_offsets:
                gp = local_to_global(leader.pos, leader.heading, offset)
                target_positions.append(gp)

            # 缓存用于调试绘制
            cached_targets = target_positions

            # 计算 orbit 半径（用于调试绘制）
            if is_orbit and len(local_offsets) > 0:
                cached_orbit_radius = vec2_mag(local_offsets[0])
            else:
                cached_orbit_radius = 0.0

            # ---- 3. 计算虚拟参考点 ----
            is_three_distance = (current_mode == MODE_TD_FIXED or
                                 current_mode == MODE_TD_ORBIT)
            is_angle_angle = (current_mode == MODE_AA_FIXED or
                              current_mode == MODE_AA_ORBIT)

            if is_three_distance:
                vref_left, vref_right = compute_virtual_reference_points(
                    leader.pos, leader.heading, TD_VREF_LEFT_LOCAL, TD_VREF_RIGHT_LOCAL)
                cached_vrefs = [vref_left, vref_right]
            elif is_angle_angle:
                vref_left, vref_right = compute_virtual_reference_points(
                    leader.pos, leader.heading, AA_VREF_LEFT_LOCAL, AA_VREF_RIGHT_LOCAL)
                cached_vrefs = [vref_left, vref_right]
            else:
                cached_vrefs = []

            # ---- 4. 更新每个 Follower（controller 层）----
            for i, follower in enumerate(followers):
                if i >= len(target_positions):
                    break

                target_global = target_positions[i]

                if is_three_distance:
                    anchor_positions = [leader.pos, vref_left, vref_right]
                    desired_distances = [
                        vec2_dist_torus(target_global, anchor_positions[0]),
                        vec2_dist_torus(target_global, anchor_positions[1]),
                        vec2_dist_torus(target_global, anchor_positions[2]),
                    ]
                    force = compute_three_distance_control(
                        follower.pos, follower.vel,
                        anchor_positions, desired_distances,
                        control_gain, max_force)
                elif is_angle_angle:
                    ref_positions = [vref_left, vref_right]
                    desired_angles = []
                    for ref_pos in ref_positions:
                        diff_to_target = vec2_diff_torus(
                            target_global, ref_pos)
                        angle_global = math.atan2(
                            diff_to_target[1], diff_to_target[0])
                        angle_local = angle_global - leader.heading
                        desired_angles.append(angle_local)
                    force = compute_angle_angle_control(
                        follower.pos, follower.vel,
                        ref_positions, desired_angles,
                        leader.heading,
                        control_gain, max_force)
                else:
                    # 距离+角度 控制律
                    force = compute_distance_angle_control(
                        follower.pos, follower.vel,
                        target_global,
                        control_gain, max_force)

                follower.apply_force(force)
                follower.update(max_speed)
                follower.wrap_edges()

        # ======== 绘制 ========
        screen.fill(COLOR_BG)

        # 调试显示
        if show_debug:
            draw_debug_info(screen, leader, followers,
                            cached_targets, current_mode,
                            cached_vrefs, cached_orbit_radius)

        # 绘制 Followers
        for follower in followers:
            draw_follower(screen, follower)

        # 绘制 Leader（最后绘制，保证在最上层）
        draw_leader(screen, leader)

        # ======== 右侧参数面板 ========
        panel_rect = pygame.Rect(WIDTH, 0, PANEL_WIDTH, WINDOW_HEIGHT)
        pygame.draw.rect(screen, COLOR_PANEL_BG, panel_rect)
        pygame.draw.line(screen, COLOR_SEPARATOR,
                         (WIDTH, 0), (WIDTH, WINDOW_HEIGHT), 2)

        # 面板标题
        title_surf = font_title.render("LF 编队参数面板", True,
                                       COLOR_TITLE)
        screen.blit(title_surf, (panel_x, 10))
        pygame.draw.line(screen, COLOR_SEPARATOR,
                         (panel_x, 36), (panel_x + slider_w, 36), 1)

        # 绘制滑块
        for s in sliders:
            s.draw(screen, font_label)

        # 绘制按钮
        for b in buttons:
            b.draw(screen, font_label)

        # ======== 仿真区左上角 状态信息 ========
        info_x = 10
        info_y = 10

        fps_text = font_info.render(f"FPS: {current_fps:.0f}",
                                    True, COLOR_TEXT)
        screen.blit(fps_text, (info_x, info_y))

        count_text = font_info.render(
            f"Followers: {len(followers)}", True, COLOR_TEXT)
        screen.blit(count_text, (info_x, info_y + 16))

        status = "暂停" if paused else "运行中"
        status_text = font_info.render(f"状态: {status}", True, COLOR_TEXT)
        screen.blit(status_text, (info_x, info_y + 32))

        mode_text = font_info.render(
            f"模式: {MODE_SHORT[current_mode]}", True, COLOR_TITLE)
        screen.blit(mode_text, (info_x, info_y + 48))

        debug_text = font_info.render(
            f"调试: {'开' if show_debug else '关'}", True, COLOR_TEXT)
        screen.blit(debug_text, (info_x, info_y + 64))

        hint_text = font_info.render(
            "Space:暂停 R:重置 D:调试 1-6:模式", True, (120, 130, 150))
        screen.blit(hint_text, (info_x, info_y + 84))

        # 仿真区底部：当前模式全称
        mode_full = font_info.render(MODE_NAMES[current_mode], True,
                                     (100, 160, 200))
        screen.blit(mode_full, (info_x, HEIGHT - 22))

        pygame.display.flip()

    pygame.quit()
    sys.exit()


if __name__ == "__main__":
    main()
