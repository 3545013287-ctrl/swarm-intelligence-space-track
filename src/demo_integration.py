#!/usr/bin/env python
"""
演示 Informed RRT* 与多智能体一致性算法的集成
"""

import numpy as np
import matplotlib.pyplot as plt
from integrated_rrt_consensus import RRT, ConsensusController, plan_paths_for_agents, Obstacle

def main():
    print("=" * 60)
    print("演示: RRT* 路径规划与一致性控制集成")
    print("=" * 60)

    # 设置参数
    bounds = np.array([-2, 110, -2, 110, -2, 50])
    target_position = np.array([100, 100, 0])

    # 两个智能体
    start_positions = np.array([
        [10, 10, 20],
        [30, 30, 25]
    ])
    n_agents = len(start_positions)

    # 生成障碍物
    num_obstacles = 5
    obstacle_list = np.zeros((num_obstacles, 5))
    Obstacle(start_positions[0], target_position, num_obstacles, obstacle_list)
    obstacle_list = obstacle_list.tolist()

    print(f"智能体数量: {n_agents}")
    print(f"障碍物数量: {num_obstacles}")

    # 步骤1: RRT* 路径规划
    print("\n1. 使用 Informed RRT* 为每个智能体规划路径")
    paths = plan_paths_for_agents(
        start_positions=start_positions,
        goal_position=target_position,
        obstacle_list=obstacle_list,
        bounds=bounds,
        expand_dis=5.0,
        goal_sample_rate=20,
        max_iter=200
    )

    for i, path in enumerate(paths):
        print(f"   智能体 {i}: 规划路径包含 {len(path)} 个路径点")

    # 步骤2: 创建一致性控制器并集成路径
    print("\n2. 创建一致性控制器并集成 RRT* 路径")
    controller = ConsensusController(
        n_agents=n_agents,
        position_gain=0.1,
        velocity_gain=0.05,
        time_gain=0.01,
        target_gain=0.2,
        obstacle_gain=0.5,
        communication_range=500.0,
        desired_spacing=50.0,
        boundary_buffer=50.0
    )

    controller.integrate_with_rrt_path(paths)

    # 步骤3: 模拟路径跟随（5步）
    print("\n3. 模拟路径跟随（5个时间步）")
    positions = np.copy(start_positions).astype(np.float64)
    velocities = np.zeros((n_agents, 3), dtype=np.float64)

    # 转换障碍物格式
    consensus_obstacles = []
    for obs in obstacle_list:
        ox, oy, oz, size, height = obs
        consensus_obstacles.append((np.array([ox, oy, oz]), size))

    for step in range(5):
        print(f"\n   时间步 {step}:")

        # 更新路径点索引
        controller.update_waypoint_index(positions, waypoint_threshold=10.0)

        # 计算路径跟踪力
        path_force = controller.compute_path_following_force(positions)

        # 计算一致性控制力
        consensus_force, updated_times = controller.compute_total_control(
            positions=positions,
            velocities=velocities,
            target_position=target_position,
            target_radius=10.0,
            obstacles=consensus_obstacles,
            bounds=bounds
        )

        # 综合控制力
        total_force = consensus_force + path_force

        # 更新状态
        velocities += total_force * 0.1
        positions += velocities * 0.1

        # 显示信息
        for i in range(n_agents):
            waypoint_idx = controller.current_waypoint_indices[i]
            waypoint = controller.get_current_waypoint(i)
            dist = np.linalg.norm(positions[i] - waypoint)
            print(f"     智能体 {i}: 位置 {positions[i].round(2)}, 目标路径点 {waypoint_idx}, 距离 {dist:.2f}")

    # 步骤4: 性能评估
    print("\n4. 性能评估")
    metrics = controller.compute_performance_metrics(
        positions=positions,
        velocities=velocities,
        target_position=target_position,
        target_radius=10.0,
        times=updated_times
    )

    for key, value in metrics.items():
        print(f"   {key}: {value:.4f}")

    print("\n" + "=" * 60)
    print("演示完成!")
    print("=" * 60)

    # 可视化
    print("\n生成可视化图表...")
    fig = plt.figure(figsize=(10, 8))
    ax = fig.add_subplot(111, projection='3d')

    # 绘制障碍物
    for (ox, oy, oz, size, height) in obstacle_list:
        theta = np.linspace(0, 2 * np.pi, 20)
        z_vals = np.linspace(oz, oz + height, 20)
        theta, z_vals = np.meshgrid(theta, z_vals)
        x = ox + size * np.cos(theta)
        y = oy + size * np.sin(theta)
        z = z_vals
        ax.plot_surface(x, y, z, color='gray', alpha=0.3)

    # 绘制规划路径
    colors = ['r', 'b']
    for i, path in enumerate(paths):
        color = colors[i % len(colors)]
        ax.plot(path[:, 0], path[:, 1], path[:, 2],
                color=color, linewidth=2, linestyle='--', alpha=0.5,
                label=f'Agent {i} 规划路径')
        ax.scatter(start_positions[i, 0], start_positions[i, 1], start_positions[i, 2],
                  color=color, marker='o', s=50)
        ax.scatter(positions[i, 0], positions[i, 1], positions[i, 2],
                  color=color, marker='*', s=100)

    # 绘制目标位置
    ax.scatter(target_position[0], target_position[1], target_position[2],
              color='gold', marker='X', s=200, label='目标')

    ax.set_xlim(bounds[0], bounds[1])
    ax.set_ylim(bounds[2], bounds[3])
    ax.set_zlim(bounds[4], bounds[5])
    ax.set_xlabel('X')
    ax.set_ylabel('Y')
    ax.set_zlabel('Z')
    ax.set_title('RRT* 与一致性算法集成演示')
    ax.legend()
    ax.grid(True)

    plt.tight_layout()
    plt.show()

if __name__ == "__main__":
    main()