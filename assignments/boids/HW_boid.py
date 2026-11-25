import math
import random
import sys

import pygame

# ========================================
# 全局常量 / 默认参数
# ========================================
WIDTH = 800          # 模拟区域宽度
HEIGHT = 600         # 模拟区域高度
PANEL_WIDTH = 260    # 右侧参数面板宽度
WINDOW_WIDTH = WIDTH + PANEL_WIDTH
WINDOW_HEIGHT = HEIGHT
FPS = 60             # 目标帧率

# 默认参数
DEFAULT_NUM_BOIDS = 80
DEFAULT_PERCEPTION_RADIUS = 50.0
DEFAULT_SEPARATION_DIST = 25.0
DEFAULT_W_SEP = 1.5
DEFAULT_W_ALI = 1.0
DEFAULT_W_COH = 1.0
DEFAULT_MAX_SPEED = 4.0
DEFAULT_MAX_FORCE = 0.3

# 颜色定义
COLOR_BG = (15, 15, 25)
COLOR_BOID = (0, 200, 255)
COLOR_BOID_OUTLINE = (0, 255, 200)
COLOR_PERCEPTION = (0, 200, 255, 30)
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


# ========================================
# 二维向量辅助函数
# ========================================
def vec2_add(a, b):
    """向量加法：返回 a + b"""
    return (a[0] + b[0], a[1] + b[1])


def vec2_sub(a, b):
    """向量减法：返回 a - b"""
    return (a[0] - b[0], a[1] - b[1])


def vec2_scale(v, s):
    """向量缩放：返回 v * s"""
    return (v[0] * s, v[1] * s)


def vec2_mag(v):
    """向量模长"""
    return math.sqrt(v[0] * v[0] + v[1] * v[1])


def vec2_normalize(v):
    """向量归一化，零向量返回 (0, 0)"""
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
    """两点间欧氏距离"""
    dx = a[0] - b[0]
    dy = a[1] - b[1]
    return math.sqrt(dx * dx + dy * dy)


def vec2_diff_torus(a, b):
    """
    环面拓扑下的最短位移向量：返回从 b 指向 a 的向量 (a - b)，
    自动选择跨越边界与不跨越边界中较短的路径。
    """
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
    """环面拓扑下两点间的最短距离"""
    dx, dy = vec2_diff_torus(a, b)
    return math.sqrt(dx * dx + dy * dy)


# ========================================
# Boid 类
# ========================================
class Boid:
    """单个 Boid 个体"""

    def __init__(self, x, y):
        self.pos = (x, y)
        # 随机速度方向，模长在 [2, 4] 之间
        angle = random.uniform(0, 2 * math.pi)
        speed = random.uniform(2.0, 4.0)
        self.vel = (math.cos(angle) * speed, math.sin(angle) * speed)
        self.acc = (0.0, 0.0)

    def apply_force(self, force):
        """累加力（加速度）"""
        self.acc = vec2_add(self.acc, force)

    def update(self, max_speed):
        """更新速度和位置"""
        self.vel = vec2_add(self.vel, self.acc)
        self.vel = vec2_limit(self.vel, max_speed)
        self.pos = vec2_add(self.pos, self.vel)
        self.acc = (0.0, 0.0)  # 每帧清零

    def wrap_edges(self, w, h):
        """环绕边界处理：从一侧飞出后从对侧出现"""
        x, y = self.pos
        if x < 0:
            x += w
        elif x > w:
            x -= w
        if y < 0:
            y += h
        elif y > h:
            y -= h
        self.pos = (x, y)


# ========================================
# ★★★  你的任务：实现以下三个函数  ★★★
# ========================================

def compute_separation(boid, neighbors, sep_dist):
    """
    分离规则 (Separation)
    ---------------------
    使 boid 远离距离过近的邻居，避免碰撞。

    参数：
        boid       — 当前 Boid 对象（有 .pos 和 .vel 属性）
        neighbors  — 感知范围内的邻居列表（非空），每个元素也是 Boid 对象
        sep_dist   — 分离距离阈值：只有距离 < sep_dist 的邻居才需要躲避

    返回：
        (fx, fy) — 分离转向力向量

    提示：
        - 遍历 neighbors，对每个距离 < sep_dist 且 > 0 的邻居：
          计算「从邻居指向自身」的单位向量，将它们累加。
        - 使用 vec2_dist_torus 计算距离，vec2_diff_torus 计算方向。
        - 可以考虑按距离加权（距离越近，排斥力越大），但最简单的
          版本只需累加单位向量即可。
    """
    force = (0.0, 0.0)
    count = 0
    for other in neighbors:
        d = vec2_dist_torus(boid.pos, other.pos)
        if 0 < d < sep_dist:
            # 从邻居指向自身的位移
            diff = vec2_diff_torus(boid.pos, other.pos)
            diff_norm = vec2_normalize(diff)
            # 距离越近，分离力越大（可选加权）
            if d > 0:
                diff_norm = vec2_scale(diff_norm, 1.0 / d)
            force = vec2_add(force, diff_norm)
            count += 1
    if count > 0:
        force = vec2_scale(force, 1.0 / count)
    return force


def compute_alignment(boid, neighbors):
    """
    对齐规则 (Alignment)
    --------------------
    使 boid 的速度方向趋向邻居的平均速度方向。

    参数：
        boid       — 当前 Boid 对象
        neighbors  — 感知范围内的邻居列表（非空）

    返回：
        (fx, fy) — 对齐转向力向量

    提示：
        - 计算所有邻居的平均速度向量 avg_vel。
        - 转向力 = avg_vel - boid.vel（即「期望速度 - 当前速度」）。
        - 可以使用 vec2_add、vec2_scale、vec2_sub 等辅助函数。
    """
    avg_vel = (0.0, 0.0)
    for other in neighbors:
        avg_vel = vec2_add(avg_vel, other.vel)
    avg_vel = vec2_scale(avg_vel, 1.0 / len(neighbors))
    # 期望速度减去当前速度
    return vec2_sub(avg_vel, boid.vel)


def compute_cohesion(boid, neighbors):
    """
    凝聚规则 (Cohesion)
    -------------------
    使 boid 趋向邻居的平均位置（质心），保持群体聚合。

    参数：
        boid       — 当前 Boid 对象
        neighbors  — 感知范围内的邻居列表（非空）

    返回：
        (fx, fy) — 凝聚转向力向量

    提示：
        - 计算所有邻居相对于 boid 的平均偏移量（注意使用 vec2_diff_torus
          来处理环面边界）。
        - 这个平均偏移量本身就可以作为指向质心的转向力。
        - 可以使用 vec2_add、vec2_scale、vec2_diff_torus 等辅助函数。
    """
    avg_offset = (0.0, 0.0)
    for other in neighbors:
        # 邻居位置相对于自己
        offset = vec2_diff_torus(other.pos, boid.pos)
        avg_offset = vec2_add(avg_offset, offset)
    avg_offset = vec2_scale(avg_offset, 1.0 / len(neighbors))
    return avg_offset


# ========================================
# 绘制 Boid
# ========================================
def draw_boid(surface, boid, size=8):
    """
    绘制朝向与速度方向一致的三角形 Boid
    """
    angle = math.atan2(boid.vel[1], boid.vel[0])

    p1 = (boid.pos[0] + math.cos(angle) * size,
          boid.pos[1] + math.sin(angle) * size)
    p2 = (boid.pos[0] + math.cos(angle + 2.5) * size * 0.6,
          boid.pos[1] + math.sin(angle + 2.5) * size * 0.6)
    p3 = (boid.pos[0] + math.cos(angle - 2.5) * size * 0.6,
          boid.pos[1] + math.sin(angle - 2.5) * size * 0.6)

    pygame.draw.polygon(surface, COLOR_BOID, [p1, p2, p3])
    pygame.draw.polygon(surface, COLOR_BOID_OUTLINE, [p1, p2, p3], 1)


# ========================================
# 滑块控件
# ========================================
class Slider:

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
            if abs(mx - hx) < self.handle_radius + 4 and \
               abs(my - hy) < self.handle_radius + 4:
                self.dragging = True
            elif self.x <= mx <= self.x + self.width and \
                 self.y - 2 <= my <= self.y + self.height + 2:
                self.value = self._x_to_val(mx)
                self.dragging = True
        elif event.type == pygame.MOUSEBUTTONUP and event.button == 1:
            self.dragging = False
        elif event.type == pygame.MOUSEMOTION and self.dragging:
            mx = event.pos[0]
            self.value = self._x_to_val(mx)

    def draw(self, surface, font):
        if self.is_int:
            text = f"{self.label}: {int(self.value)}"
        else:
            text = f"{self.label}: {self.value:.2f}"
        label_surf = font.render(text, True, COLOR_TEXT)
        surface.blit(label_surf, (self.x, self.y - 18))
        track_rect = pygame.Rect(self.x, self.y + 3, self.width,
                                 self.height - 6)
        pygame.draw.rect(surface, COLOR_SLIDER_BG, track_rect, border_radius=4)
        fill_w = self._val_to_x() - self.x
        fill_rect = pygame.Rect(self.x, self.y + 3, fill_w, self.height - 6)
        pygame.draw.rect(surface, COLOR_SLIDER_FG, fill_rect, border_radius=4)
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

    def draw(self, surface, font):
        color = COLOR_BUTTON_HOVER if self.hovered else COLOR_BUTTON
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
    pygame.display.set_caption("Boids 作业 — python")
    clock = pygame.time.Clock()

    perception_surface = pygame.Surface((WIDTH, HEIGHT), pygame.SRCALPHA)

    try:
        font_title = pygame.font.SysFont("Microsoft YaHei", 18, bold=True)
        font_label = pygame.font.SysFont("Microsoft YaHei", 13)
        font_info = pygame.font.SysFont("Microsoft YaHei", 12)
    except Exception:
        font_title = pygame.font.SysFont(None, 22, bold=True)
        font_label = pygame.font.SysFont(None, 16)
        font_info = pygame.font.SysFont(None, 14)

    # 滑块
    panel_x = WIDTH + 15
    slider_w = PANEL_WIDTH - 30
    y = 50

    sliders = []
    slider_configs = [
        ("分离权重 W_sep", 0.0, 5.0, DEFAULT_W_SEP, False),
        ("对齐权重 W_ali", 0.0, 5.0, DEFAULT_W_ALI, False),
        ("凝聚权重 W_coh", 0.0, 5.0, DEFAULT_W_COH, False),
        ("感知半径", 10.0, 200.0, DEFAULT_PERCEPTION_RADIUS, False),
        ("分离距离", 5.0, 100.0, DEFAULT_SEPARATION_DIST, False),
        ("最大速度", 1.0, 10.0, DEFAULT_MAX_SPEED, False),
        ("最大加速度", 0.05, 1.0, DEFAULT_MAX_FORCE, False),
        ("Boid 数量", 10.0, 300.0, float(DEFAULT_NUM_BOIDS), True),
    ]

    for label, mn, mx, init, is_int in slider_configs:
        sliders.append(Slider(panel_x, y, slider_w, mn, mx, init, label,
                              is_int))
        y += 52

    param_keys = ['w_sep', 'w_ali', 'w_coh', 'perception_radius',
                  'separation_dist', 'max_speed', 'max_force', 'num_boids']

    # 按钮
    y += 5
    btn_reset = Button(panel_x, y, slider_w, 30, "重置 (R)")
    y += 38
    btn_pause = Button(panel_x, y, slider_w, 30, "暂停 / 继续 (Space)")
    y += 38
    btn_debug = Button(panel_x, y, slider_w, 30, "感知圈 开/关 (D)")
    buttons = [btn_reset, btn_pause, btn_debug]

    # ---- 初始化群体 ----
    def create_boids(n):
        return [Boid(random.uniform(0, WIDTH), random.uniform(0, HEIGHT))
                for _ in range(n)]

    boids = create_boids(DEFAULT_NUM_BOIDS)
    paused = False
    show_perception = False
    prev_num_boids = DEFAULT_NUM_BOIDS

    # ---- 主循环 ----
    running = True
    while running:
        dt = clock.tick(FPS) / 1000.0
        current_fps = clock.get_fps()

        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
                break

            if event.type == pygame.KEYDOWN:
                if event.key == pygame.K_SPACE:
                    paused = not paused
                elif event.key == pygame.K_r:
                    num = sliders[param_keys.index('num_boids')].get_value()
                    boids = create_boids(num)
                elif event.key == pygame.K_d:
                    show_perception = not show_perception
                elif event.key == pygame.K_ESCAPE:
                    running = False
                    break

            for s in sliders:
                s.handle_event(event)

            if btn_reset.handle_event(event):
                num = sliders[param_keys.index('num_boids')].get_value()
                boids = create_boids(num)
            if btn_pause.handle_event(event):
                paused = not paused
            if btn_debug.handle_event(event):
                show_perception = not show_perception

        if not running:
            break

        # 读取滑块参数
        params = {}
        for i, key in enumerate(param_keys):
            params[key] = sliders[i].get_value()

        # 当 Boid 数量改变时自动重置
        cur_num = int(params['num_boids'])
        if cur_num != prev_num_boids:
            boids = create_boids(cur_num)
            prev_num_boids = cur_num

        # ---- 物理更新 ----
        if not paused:
            perception_r = params['perception_radius']
            sep_dist = params['separation_dist']
            w_sep = params['w_sep']
            w_ali = params['w_ali']
            w_coh = params['w_coh']
            max_force = params['max_force']
            max_speed = params['max_speed']

            # 计算所有 boid 的加速度
            accelerations = []
            for i, boid in enumerate(boids):
                # 找出感知范围内的邻居
                neighbors = []
                for j, other in enumerate(boids):
                    if i == j:
                        continue
                    if vec2_dist_torus(boid.pos, other.pos) < perception_r:
                        neighbors.append(other)

                if not neighbors:
                    accelerations.append((0.0, 0.0))
                    continue

                # 调用三条规则 —— 你需要实现这三个函数
                f_sep = compute_separation(boid, neighbors, sep_dist)
                f_ali = compute_alignment(boid, neighbors)
                f_coh = compute_cohesion(boid, neighbors)

                # 加权求和并限制最大加速度
                total = (0.0, 0.0)
                total = vec2_add(total, vec2_scale(f_sep, w_sep))
                total = vec2_add(total, vec2_scale(f_ali, w_ali))
                total = vec2_add(total, vec2_scale(f_coh, w_coh))
                total = vec2_limit(total, max_force)
                accelerations.append(total)

            # 鼠标交互（左键吸引 / 右键驱散）
            mouse_buttons = pygame.mouse.get_pressed()
            mouse_pos = pygame.mouse.get_pos()
            if (mouse_buttons[0] or mouse_buttons[2]) and mouse_pos[0] < WIDTH:
                for i, boid in enumerate(boids):
                    d = vec2_dist_torus(boid.pos, mouse_pos)
                    if d < 150 and d > 0:
                        direction = vec2_diff_torus(mouse_pos, boid.pos)
                        direction = vec2_normalize(direction)
                        if mouse_buttons[2]:  # 右键驱散
                            direction = vec2_scale(direction, -1)
                        force = vec2_scale(direction, 0.5)
                        accelerations[i] = vec2_add(accelerations[i], force)

            # 统一更新位置和速度
            for i, boid in enumerate(boids):
                boid.apply_force(accelerations[i])
                boid.update(max_speed)
                boid.wrap_edges(WIDTH, HEIGHT)

        # ---- 绘制 ----
        screen.fill(COLOR_BG)

        # 感知圈
        if show_perception:
            perception_surface.fill((0, 0, 0, 0))
            for boid in boids:
                pygame.draw.circle(
                    perception_surface,
                    COLOR_PERCEPTION,
                    (int(boid.pos[0]), int(boid.pos[1])),
                    int(params['perception_radius']),
                )
            screen.blit(perception_surface, (0, 0))

        # 绘制所有 Boid
        for boid in boids:
            draw_boid(screen, boid)

        # 面板
        panel_rect = pygame.Rect(WIDTH, 0, PANEL_WIDTH, WINDOW_HEIGHT)
        pygame.draw.rect(screen, COLOR_PANEL_BG, panel_rect)
        pygame.draw.line(screen, COLOR_SEPARATOR,
                         (WIDTH, 0), (WIDTH, WINDOW_HEIGHT), 2)

        title_surf = font_title.render("Boids 参数面板", True, COLOR_TITLE)
        screen.blit(title_surf, (panel_x, 10))
        pygame.draw.line(screen, COLOR_SEPARATOR,
                         (panel_x, 38), (panel_x + slider_w, 38), 1)

        for s in sliders:
            s.draw(screen, font_label)
        for b in buttons:
            b.draw(screen, font_label)

        # 状态信息
        info_x = 10
        info_y = 10
        fps_text = font_info.render(f"FPS: {current_fps:.0f}", True,
                                    COLOR_TEXT)
        screen.blit(fps_text, (info_x, info_y))

        count_text = font_info.render(f"Boid 数量: {len(boids)}", True,
                                      COLOR_TEXT)
        screen.blit(count_text, (info_x, info_y + 16))

        status = "暂停" if paused else "运行中"
        status_text = font_info.render(f"状态: {status}", True, COLOR_TEXT)
        screen.blit(status_text, (info_x, info_y + 32))

        hint_text = font_info.render(
            "Space:暂停  R:重置  D:感知圈", True, (120, 130, 150))
        screen.blit(hint_text, (info_x, info_y + 48))

        pygame.display.flip()

    pygame.quit()
    sys.exit()


if __name__ == "__main__":
    main()
