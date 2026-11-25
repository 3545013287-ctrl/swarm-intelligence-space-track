import numpy as np
from apf_utils import calc_apf_force
from yizhixing import ConsensusController
import json

# 配置参数
n_aircraft = 10
dt = 0.1  # 时间步长
max_frames = 600  # 60秒 @ 10 FPS

# 初始化飞行器位置和速度
aircraft_positions = np.random.uniform([0, 0, 100], [50, 500, 400], (n_aircraft, 3))
aircraft_velocities = np.random.randn(n_aircraft, 3)
aircraft_velocities = aircraft_velocities / np.linalg.norm(aircraft_velocities, axis=1, keepdims=True) * 5.0

# 目标位置
target_pos = np.array([3900, 250, 250])
target_radius = 20

# 禁飞区
def generate_no_fly_zones(n, x_range, y_range):
    zones = []
    for _ in range(n):
        radius = np.random.uniform(50, 100)
        pos = np.array([np.random.uniform(*x_range), np.random.uniform(*y_range), 250])
        zones.append((pos, radius))
    return zones

no_fly_zones = generate_no_fly_zones(5, (1500, 3000), (0, 500))

# 空域边界
bounds = np.array([0, 4000, 0, 500, 0, 500])

# 初始化一致性控制器
controller = ConsensusController(n_aircraft)
current_times = None

# 存储仿真数据
simulation_data = {
    'positions': [],
    'velocities': [],
    'times': [],
    'target_position': target_pos.tolist(),
    'target_radius': target_radius,
    'no_fly_zones': [(zone[0].tolist(), zone[1]) for zone in no_fly_zones],
    'bounds': bounds.tolist()
}

print("开始仿真...")
print(f"飞行器数量: {n_aircraft}")
print(f"目标位置: {target_pos}")
print(f"禁飞区数量: {len(no_fly_zones)}")
print("=" * 50)

# 仿真循环
for frame in range(max_frames):
    # 使用一致性控制器计算控制力
    control_force, current_times = controller.compute_total_control(
        aircraft_positions, 
        aircraft_velocities, 
        target_pos, 
        target_radius, 
        no_fly_zones, 
        bounds, 
        current_times
    )
    
    # 更新飞行器速度
    aircraft_velocities += control_force * dt
    
    # 限制速度大小
    max_speed = 10.0
    speeds = np.linalg.norm(aircraft_velocities, axis=1, keepdims=True)
    aircraft_velocities = np.where(speeds > max_speed, aircraft_velocities / speeds * max_speed, aircraft_velocities)

    # 更新飞行器位置
    aircraft_positions += aircraft_velocities * dt

    # 边界处理
    aircraft_positions = np.clip(aircraft_positions, [0, 0, 0], [4000, 500, 500])

    # 存储数据
    simulation_data['positions'].append(aircraft_positions.tolist())
    simulation_data['velocities'].append(aircraft_velocities.tolist())
    simulation_data['times'].append(current_times.tolist())

    # 每10帧打印一次状态
    if frame % 10 == 0:
        # 计算到目标的平均距离
        dists_to_target = np.linalg.norm(aircraft_positions - target_pos, axis=1)
        avg_dist = np.mean(dists_to_target)
        
        # 计算平均速度
        avg_speed = np.mean(np.linalg.norm(aircraft_velocities, axis=1))
        
        # 计算时间一致性
        time_std = np.std(current_times)
        
        print(f"时间: {frame*dt:.1f}s | 平均距离: {avg_dist:.1f}m | 平均速度: {avg_speed:.1f}m/s | 时间差: {time_std:.1f}s")

print("=" * 50)
print("仿真完成！")

# 保存仿真数据
with open('simulation_data.json', 'w', encoding='utf-8') as f:
    json.dump(simulation_data, f, indent=2, ensure_ascii=False)

print("仿真数据已保存到 simulation_data.json")

# 计算最终性能指标
final_positions = np.array(simulation_data['positions'][-1])
final_velocities = np.array(simulation_data['velocities'][-1])
final_times = np.array(simulation_data['times'][-