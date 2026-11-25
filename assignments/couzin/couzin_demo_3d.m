function couzin_demo_3d()
%COUZIN_DEMO_3D  Couzin 群体运动模型

    % ==============================================================
    %  全局常量与默认参数
    % ==============================================================
    DEFAULT_N        = 100;
    DEFAULT_RR       = 1.0;
    DEFAULT_DELTA_RO = 5.0;
    DEFAULT_DELTA_RA = 7.0;
    DEFAULT_ALPHA    = 270.0;   % 度
    DEFAULT_THETA    = 40.0;    % 度/秒
    DEFAULT_SPEED    = 3.0;
    DEFAULT_SIGMA    = 0.05;
    DEFAULT_TAU      = 0.1;

    % ---------- 论文预设 (dro, dra, alpha) ----------
    preset_names = {'群聚 Swarm', '环形 Torus', '动态平行 DynPar', '高度平行 HiPar'};
    preset_dro   = [0.0,   2.5,  6.0,  12.0];
    preset_dra   = [14.0, 12.0, 11.0,  12.0];
    preset_alpha = [270,   270,  270,   270 ];

    % ---------- 三角形个体尺寸 ----------
    TRI_SIZE = 0.8;   % 三角形从中心到尖端的长度

    % ---------- 颜色 (归一化 RGB) ----------
    COL_BG       = [15  15  25 ] / 255;
    COL_AGENT    = [0   200 255] / 255;
    COL_AGENT_EDGE = [0 255 200] / 255;
    COL_SHADOW   = [0.25 0.25 0.35];
    COL_DROP     = [60  80  120] / 255;
    COL_GRID     = [35  40  55 ] / 255;
    COL_GRID_AX  = [55  60  80 ] / 255;
    COL_SELECTED = [1   0.78 0 ];
    COL_ZOR      = [1   0.31 0.31];
    COL_ZOO      = [1   0.86 0.20];
    COL_ZOA      = [0.31 1   0.31];
    COL_NB_ZOR   = [1   0.24 0.24];
    COL_NB_ZOO   = [1   0.86 0   ];
    COL_NB_ZOA   = [0.24 1   0.24];
    COL_NEUTRAL  = [0.31 0.31 0.39];
    COL_DESIRED  = [1   0.39 0.39];

    % ==============================================================
    %  状态变量
    % ==============================================================
    pos = zeros(DEFAULT_N, 3);   % N×3 位置矩阵
    dir = zeros(DEFAULT_N, 3);   % N×3 方向矩阵 (单位向量)
    N   = DEFAULT_N;

    paused       = false;
    show_debug   = false;
    show_grid    = true;
    selected_idx = 0;            % 0 表示未选中
    debug_source = '';

    p_group = 0;  % 极化度
    m_group = 0;  % 角动量

    % 鼠标拖拽状态
    mouse_down     = false;
    mouse_down_pos = [0 0];
    mouse_dragged  = false;
    CLICK_TOL      = 5;

    % ==============================================================
    %  初始化群体
    % ==============================================================
    init_agents(DEFAULT_N);

    % ==============================================================
    %  创建图形窗口与 UI
    % ==============================================================
    fig = figure('Name', 'Couzin 群体运动模型', ...
        'NumberTitle', 'off', ...
        'Color', COL_BG, ...
        'Position', [100 100 1100 700], ...
        'MenuBar', 'none', 'ToolBar', 'none', ...
        'Resize', 'off', ...
        'KeyPressFcn', @on_key_press, ...
        'WindowScrollWheelFcn', @on_scroll, ...
        'WindowButtonDownFcn', @on_mouse_down, ...
        'WindowButtonUpFcn', @on_mouse_up, ...
        'WindowButtonMotionFcn', @on_mouse_move, ...
        'CloseRequestFcn', @on_close);

    % ---- 3D 仿真区域 ----
    ax3d = axes('Parent', fig, ...
        'Units', 'pixels', ...
        'Position', [10 10 730 680], ...
        'Color', COL_BG, ...
        'XColor', 'none', 'YColor', 'none', 'ZColor', 'none', ...
        'Projection', 'perspective');
    hold(ax3d, 'on');
    axis(ax3d, 'equal');
    set(ax3d, 'XLim', [-30 30], 'YLim', [-30 30], 'ZLim', [-30 30]);
    set(ax3d, 'Clipping', 'off');
    view(ax3d, 45, 35);
    % 关闭内置交互旋转以使用自定义鼠标控制
    try
        disableDefaultInteractivity(ax3d);
    catch
        % R2019a 之前的版本无此函数，忽略
    end

    % ---- 创建图形对象 ----
    % 地面网格线 (预分配)
    grid_lines = gobjects(33, 1);
    for k = 1:33
        grid_lines(k) = plot3(ax3d, nan, nan, nan, '-', ...
            'Color', COL_GRID, 'LineWidth', 0.5);
    end

    % 阴影散点
    h_shadow = scatter3(ax3d, nan, nan, nan, 8, COL_SHADOW, 'filled', ...
        'MarkerFaceAlpha', 0.3);

    % 垂线 (使用单个 line 对象, NaN 分隔)
    h_drop = plot3(ax3d, nan, nan, nan, '-', 'Color', [COL_DROP 0.25], ...
        'LineWidth', 0.5);

    % 调试: 行为区球面
    npts_circle = 40;
    theta_c = linspace(0, 2*pi, npts_circle+1);
    h_zoa_circle = plot3(ax3d, nan, nan, nan, '-', 'Color', [COL_ZOA 0.4], 'LineWidth', 1);
    h_zoo_circle = plot3(ax3d, nan, nan, nan, '-', 'Color', [COL_ZOO 0.5], 'LineWidth', 1);
    h_zor_circle = plot3(ax3d, nan, nan, nan, '-', 'Color', [COL_ZOR 0.6], 'LineWidth', 1);
    h_desired_arrow = quiver3(ax3d, 0,0,0, 0,0,0, 'Color', COL_DESIRED, ...
        'LineWidth', 2, 'MaxHeadSize', 0.8, 'AutoScale', 'off', 'Visible', 'off');

    % 个体: 使用 patch 绘制三角形 
    % patch 支持 FaceVertexCData 逐面片着色，兼顾正常模式和调试模式
    h_agents_patch = patch(ax3d, ...
        'Faces', [], 'Vertices', [], ...
        'FaceColor', 'flat', ...
        'FaceVertexCData', [], ...
        'EdgeColor', 'flat', ...
        'FaceAlpha', 0.9, ...
        'LineWidth', 0.5);

    % 选中高亮 (五角星标记)
    h_sel = plot3(ax3d, nan, nan, nan, 'p', ...
        'MarkerSize', 14, 'MarkerFaceColor', COL_SELECTED, ...
        'MarkerEdgeColor', 'w', 'LineWidth', 1.5);

    % 信息文本 (左上角)
    h_info = text(ax3d, 0, 0, 0, '', ...
        'Units', 'normalized', 'Position', [0.01 0.98], ...
        'VerticalAlignment', 'top', ...
        'FontSize', 9, 'FontName', 'FixedWidth', ...
        'Color', [0.78 0.86 0.94], ...
        'Interpreter', 'none');

    % 底部提示
    h_hint = text(ax3d, 0, 0, 0, ...
        '拖拽:旋转  点击:选中  滚轮:缩放  Space:暂停  R:重置  D:调试  G:网格  1-4:预设', ...
        'Units', 'normalized', 'Position', [0.01 0.01], ...
        'VerticalAlignment', 'bottom', ...
        'FontSize', 8, 'Color', [0.39 0.43 0.51], ...
        'Interpreter', 'none');

    lighting(ax3d, 'none');

    % ==============================================================
    %  右侧参数面板
    % ==============================================================
    panel = uipanel(fig, 'Units', 'pixels', ...
        'Position', [760 0 340 700], ...
        'BackgroundColor', [25 25 40]/255, ...
        'ForegroundColor', [0 0.86 1], ...
        'Title', 'Couzin 模型参数', ...
        'FontSize', 13, 'FontWeight', 'bold', ...
        'BorderType', 'line', ...
        'HighlightColor', [60 60 90]/255);

    % 滑块配置: {label, key, min, max, default, isInt, fmt}
    slider_cfg = {
        'N 个体数',       'N',     10,   200,  DEFAULT_N,        true,  '%d'
        'r_r 排斥区',     'rr',    0.2,  3.0,  DEFAULT_RR,       false, '%.1f'
        'Dr_o 方向区',    'dro',   0.0,  15.0, DEFAULT_DELTA_RO, false, '%.1f'
        'Dr_a 吸引区',    'dra',   0.0,  15.0, DEFAULT_DELTA_RA, false, '%.1f'
        'alpha 视野角',   'alpha', 90,   360,  DEFAULT_ALPHA,    false, '%.0f'
        'theta 转向率/s', 'theta', 5,    100,  DEFAULT_THETA,    false, '%.0f'
        's 速度',         'speed', 0.5,  8.0,  DEFAULT_SPEED,    false, '%.1f'
        'sigma 噪声',     'sigma', 0.0,  0.30, DEFAULT_SIGMA,    false, '%.3f'
        'tau 时间步',     'tau',   0.02, 0.20, DEFAULT_TAU,      false, '%.2f'
    };
    nSliders = size(slider_cfg, 1);
    h_sliders = gobjects(nSliders, 1);
    h_slider_labels = gobjects(nSliders, 1);
    slider_keys = cell(nSliders, 1);
    y_pos = 660;

    for k = 1:nSliders
        lbl  = slider_cfg{k,1};
        key  = slider_cfg{k,2};
        mn   = slider_cfg{k,3};
        mx   = slider_cfg{k,4};
        init = slider_cfg{k,5};
        fmt  = slider_cfg{k,7};

        slider_keys{k} = key;

        val_str = sprintf([lbl ': ' fmt], init);
        h_slider_labels(k) = uicontrol(panel, 'Style', 'text', ...
            'Units', 'pixels', 'Position', [10 y_pos 310 16], ...
            'String', val_str, ...
            'HorizontalAlignment', 'left', ...
            'BackgroundColor', [25 25 40]/255, ...
            'ForegroundColor', [0.78 0.86 0.94], ...
            'FontSize', 9);
        y_pos = y_pos - 18;

        range_val = mx - mn;
        small_step = min(1, max(0.001, 0.5 / range_val));
        big_step   = min(1, max(0.01,  2.0 / range_val));
        h_sliders(k) = uicontrol(panel, 'Style', 'slider', ...
            'Units', 'pixels', 'Position', [10 y_pos 310 18], ...
            'Min', mn, 'Max', mx, 'Value', init, ...
            'SliderStep', [small_step, big_step], ...
            'BackgroundColor', [50 50 70]/255, ...
            'UserData', k, ...
            'Callback', @slider_cb_dispatch);
        y_pos = y_pos - 26;
    end

    % ---- 功能按钮 ----
    y_pos = y_pos - 6;
    btn_w = 150;
    btn_h = 28;
    uicontrol(panel, 'Style', 'pushbutton', ...
        'Units', 'pixels', 'Position', [10 y_pos btn_w btn_h], ...
        'String', '重置 (R)', 'FontSize', 9, ...
        'BackgroundColor', [40 60 90]/255, 'ForegroundColor', [0.78 0.90 1], ...
        'Callback', @(~,~) do_reset());
    uicontrol(panel, 'Style', 'pushbutton', ...
        'Units', 'pixels', 'Position', [165 y_pos btn_w btn_h], ...
        'String', '暂停 (Space)', 'FontSize', 9, ...
        'BackgroundColor', [40 60 90]/255, 'ForegroundColor', [0.78 0.90 1], ...
        'Callback', @(~,~) do_toggle_pause());
    y_pos = y_pos - btn_h - 4;
    uicontrol(panel, 'Style', 'pushbutton', ...
        'Units', 'pixels', 'Position', [10 y_pos btn_w btn_h], ...
        'String', '调试 (D)', 'FontSize', 9, ...
        'BackgroundColor', [40 60 90]/255, 'ForegroundColor', [0.78 0.90 1], ...
        'Callback', @(~,~) do_toggle_debug());
    uicontrol(panel, 'Style', 'pushbutton', ...
        'Units', 'pixels', 'Position', [165 y_pos btn_w btn_h], ...
        'String', '网格 (G)', 'FontSize', 9, ...
        'BackgroundColor', [40 60 90]/255, 'ForegroundColor', [0.78 0.90 1], ...
        'Callback', @(~,~) do_toggle_grid());

    % ---- 预设按钮 ----
    y_pos = y_pos - btn_h - 8;
    uicontrol(panel, 'Style', 'text', ...
        'Units', 'pixels', 'Position', [10 y_pos 200 16], ...
        'String', '论文预设 (1-4):', ...
        'HorizontalAlignment', 'left', ...
        'BackgroundColor', [25 25 40]/255, ...
        'ForegroundColor', [0 0.86 1], ...
        'FontSize', 10, 'FontWeight', 'bold');
    y_pos = y_pos - btn_h - 2;
    for k = 1:4
        col = mod(k-1, 2);
        row = floor((k-1) / 2);
        bx = 10 + col * 155;
        by = y_pos - row * (btn_h + 4);
        uicontrol(panel, 'Style', 'pushbutton', ...
            'Units', 'pixels', 'Position', [bx by btn_w btn_h], ...
            'String', preset_names{k}, 'FontSize', 9, ...
            'BackgroundColor', [50 40 70]/255, ...
            'ForegroundColor', [0.78 0.90 1], ...
            'UserData', k, ...
            'Callback', @preset_cb_dispatch);
    end
    y_pos = y_pos - 1*(btn_h + 4) - 6;

    % ---- 底部信息区 ----
    h_zone_info = uicontrol(panel, 'Style', 'text', ...
        'Units', 'pixels', 'Position', [10 y_pos-50 310 48], ...
        'String', '', ...
        'HorizontalAlignment', 'left', ...
        'BackgroundColor', [25 25 40]/255, ...
        'ForegroundColor', [0.55 0.59 0.67], ...
        'FontSize', 9);

    h_metric_info = uicontrol(panel, 'Style', 'text', ...
        'Units', 'pixels', 'Position', [10 y_pos-95 310 40], ...
        'String', '', ...
        'HorizontalAlignment', 'left', ...
        'BackgroundColor', [25 25 40]/255, ...
        'ForegroundColor', [0.78 0.86 0.94], ...
        'FontSize', 9);

    % ==============================================================
    %  动画定时器
    % ==============================================================
    anim_timer = timer('ExecutionMode', 'fixedSpacing', ...
        'Period', round(1/30*1000)/1000, ... % ~30 FPS
        'TimerFcn', @on_timer, ...
        'ErrorFcn', @(~,evt) disp(evt.Data.message));

    sim_accum = 0;
    tic_ref = tic;
    start(anim_timer);

    % ==============================================================
    %  嵌套函数 — 初始化
    % ==============================================================
    function init_agents(n)
        N = n;
        pos = zeros(N, 3);
        dir = zeros(N, 3);
        spawn_r = max(5, n^(1/3) * 2);
        for i = 1:N
            r = spawn_r * rand()^(1/3);
            d = randn(1,3);
            d = d / norm(d);
            pos(i,:) = d * r;
            d2 = randn(1,3);
            dir(i,:) = d2 / norm(d2);
        end
        selected_idx = 0;
    end

    % ==============================================================
    %  嵌套函数 — 读取参数
    % ==============================================================
    function p = get_params()
        p = struct();
        for ki = 1:nSliders
            val = get(h_sliders(ki), 'Value');
            if slider_cfg{ki, 6}  % isInt
                val = round(val);
            end
            p.(slider_keys{ki}) = val;
        end
    end

    % ==============================================================
    %  嵌套函数 — 仿真步进
    % ==============================================================
    function step_simulation(tau_val)
        params = get_params();
        rr = params.rr;
        ro = rr + params.dro;
        ra = ro + params.dra;
        alpha_rad = deg2rad(params.alpha);
        theta_rad = deg2rad(params.theta);
        spd = params.speed;
        sigma = params.sigma;

        new_dir = dir;  % 复制
        sources = cell(N, 1);

        % 预计算距离矩阵
        dist_mat = squareform(pdist_manual(pos));

        for i = 1:N
            % --- 分类邻居 ---
            zor_idx = [];
            zoo_idx = [];
            zoa_idx = [];
            for j = 1:N
                if j == i, continue; end
                d_ij = dist_mat(i,j);
                if d_ij < 1e-12
                    zor_idx(end+1) = j; %#ok<AGROW>
                    continue;
                end
                if d_ij < rr
                    zor_idx(end+1) = j; %#ok<AGROW>
                elseif d_ij < ro
                    vec_to = (pos(j,:) - pos(i,:)) / d_ij;
                    if in_fov(dir(i,:), vec_to, alpha_rad)
                        zoo_idx(end+1) = j; %#ok<AGROW>
                    end
                elseif d_ij < ra
                    vec_to = (pos(j,:) - pos(i,:)) / d_ij;
                    if in_fov(dir(i,:), vec_to, alpha_rad)
                        zoa_idx(end+1) = j; %#ok<AGROW>
                    end
                end
            end

            % --- 计算期望方向 ---
            [desired, src] = compute_desired(i, zor_idx, zoo_idx, zoa_idx);
            sources{i} = src;

            % --- 噪声 ---
            desired = apply_noise_vec(desired, sigma);

            % --- 转向限制 ---
            new_dir(i,:) = rotate_towards(dir(i,:), desired, theta_rad, tau_val);
        end

        % 同步更新
        dir = new_dir;
        pos = pos + dir * spd * tau_val;

        % 记录选中个体的决策来源
        if selected_idx >= 1 && selected_idx <= N
            debug_source = sources{selected_idx};
        else
            debug_source = '';
        end
    end

    % ==============================================================
    %  Couzin 核心 — 视野判断
    % ==============================================================
    function flag = in_fov(agent_dir, vec_to, alpha_rad)
        if alpha_rad >= 2*pi - 1e-6
            flag = true;
            return;
        end
        cos_a = max(-1, min(1, dot(agent_dir, vec_to)));
        flag = acos(cos_a) <= alpha_rad / 2;
    end

    % ==============================================================
    %  Couzin 核心 — 计算期望方向
    % ==============================================================
    function [desired, src] = compute_desired(idx, zor, zoo, zoa)
        nr = length(zor);
        no = length(zoo);
        na = length(zoa);

        if nr > 0
            d_r = [0 0 0];
            for j = zor
                diff_v = pos(j,:) - pos(idx,:);
                d_ij = norm(diff_v);
                if d_ij > 1e-12
                    d_r = d_r - diff_v / d_ij;
                else
                    d_r = d_r + randn(1,3);
                end
            end
            nm = norm(d_r);
            if nm < 1e-12
                desired = dir(idx,:);
                src = '排斥(抵消)';
            else
                desired = d_r / nm;
                src = '排斥';
            end
            return;
        end

        d_o = [0 0 0];
        if no > 0
            for j = zoo
                d_o = d_o + dir(j,:);
            end
        end

        d_a = [0 0 0];
        if na > 0
            for j = zoa
                diff_v = pos(j,:) - pos(idx,:);
                d_ij = norm(diff_v);
                if d_ij > 1e-12
                    d_a = d_a + diff_v / d_ij;
                end
            end
        end

        if no > 0 && na > 0
            combined = (d_o + d_a) * 0.5;
            nm = norm(combined);
            if nm < 1e-12
                desired = dir(idx,:);
                src = '保持(抵消)';
            else
                desired = combined / nm;
                src = '对齐+吸引';
            end
        elseif no > 0
            nm = norm(d_o);
            if nm < 1e-12
                desired = dir(idx,:);
                src = '保持(抵消)';
            else
                desired = d_o / nm;
                src = '对齐';
            end
        elseif na > 0
            nm = norm(d_a);
            if nm < 1e-12
                desired = dir(idx,:);
                src = '保持(抵消)';
            else
                desired = d_a / nm;
                src = '吸引';
            end
        else
            desired = dir(idx,:);
            src = '保持';
        end
    end

    % ==============================================================
    %  噪声
    % ==============================================================
    function d_out = apply_noise_vec(d_in, sigma)
        if sigma < 1e-10
            d_out = d_in;
            return;
        end
        angle = randn() * sigma;
        if abs(d_in(1)) < 0.9
            ref = [1 0 0];
        else
            ref = [0 1 0];
        end
        e1 = cross(d_in, ref);
        e1 = e1 / norm(e1);
        e2 = cross(d_in, e1);
        phi = rand() * 2 * pi;
        ax_vec = e1 * cos(phi) + e2 * sin(phi);
        d_out = rodrigues(d_in, ax_vec, angle);
        nm = norm(d_out);
        if nm > 1e-12
            d_out = d_out / nm;
        end
    end

    % ==============================================================
    %  转向限制
    % ==============================================================
    function new_d = rotate_towards(cur, des, theta_rad, dt)
        max_angle = theta_rad * dt;
        cos_b = max(-1, min(1, dot(cur, des)));
        beta = acos(cos_b);
        if beta < 1e-8 || beta <= max_angle
            new_d = des;
            return;
        end
        ax_vec = cross(cur, des);
        ax_mag = norm(ax_vec);
        if ax_mag < 1e-12
            if abs(cur(1)) < 0.9
                ref = [1 0 0];
            else
                ref = [0 1 0];
            end
            ax_vec = cross(cur, ref);
            ax_vec = ax_vec / norm(ax_vec);
        else
            ax_vec = ax_vec / ax_mag;
        end
        new_d = rodrigues(cur, ax_vec, max_angle);
        nm = norm(new_d);
        if nm > 1e-12
            new_d = new_d / nm;
        end
    end

    % ==============================================================
    %  Rodrigues 旋转公式
    % ==============================================================
    function v_rot = rodrigues(v, k, theta)
        ct = cos(theta);
        st = sin(theta);
        v_rot = v * ct + cross(k, v) * st + k * dot(k, v) * (1 - ct);
    end

    % ==============================================================
    %  简易距离矩阵
    % ==============================================================
    function D = pdist_manual(X)
        n = size(X, 1);
        D = zeros(n*(n-1)/2, 1);
        idx = 1;
        for i = 1:n-1
            diffs = X(i+1:n,:) - X(i,:);
            D(idx:idx+n-i-1) = sqrt(sum(diffs.^2, 2));
            idx = idx + n - i;
        end
    end

    function M = squareform(D)
        n_agents = (1 + sqrt(1 + 8*length(D))) / 2;
        n_agents = round(n_agents);
        M = zeros(n_agents);
        idx = 1;
        for i = 1:n_agents-1
            M(i, i+1:n_agents) = D(idx:idx+n_agents-i-1);
            idx = idx + n_agents - i;
        end
        M = M + M';
    end

    % ==============================================================
    %  三角形顶点构建
    % ==============================================================
    function [vertices, faces] = build_triangles(positions, directions, tri_size)
        % 为每个个体生成三维三角形的三个顶点。
        % 三角形形状对应 Python 版：
        %   p1 = 尖端 (前方, 距中心 tri_size)
        %   p2 = 后方左 (偏转 +2.5 rad, 距中心 tri_size*0.6)
        %   p3 = 后方右 (偏转 -2.5 rad, 距中心 tri_size*0.6)
        % 在三维中，我们沿方向向量和垂直方向构建等价形状。
        n = size(positions, 1);
        vertices = zeros(3*n, 3);
        faces = zeros(n, 3);

        % Python 中的形状参数:
        %   tip:  center + dir * size
        %   base: center + dir*cos(2.5)*size*0.6 ± perp*sin(2.5)*size*0.6
        % cos(2.5) ≈ -0.8011, sin(2.5) ≈ 0.5985
        cos_back = cos(2.5);   % ≈ -0.8011
        sin_back = sin(2.5);   % ≈  0.5985
        back_scale = 0.6;

        for i = 1:n
            d = directions(i,:);

            % 找一个垂直于方向向量的参考方向
            if abs(d(1)) < 0.9
                ref = [1 0 0];
            else
                ref = [0 1 0];
            end
            perp = cross(d, ref);
            nm = norm(perp);
            if nm > 1e-12
                perp = perp / nm;
            else
                perp = [0 0 1];
            end

            % 尖端：沿方向前进 tri_size
            tip = positions(i,:) + d * tri_size;
            % 后方两翼：对应 Python 中 angle ± 2.5 rad
            base_center = positions(i,:) + d * (cos_back * tri_size * back_scale);
            wing_offset = perp * (sin_back * tri_size * back_scale);
            base1 = base_center + wing_offset;
            base2 = base_center - wing_offset;

            b = (i-1)*3;
            vertices(b+1,:) = tip;
            vertices(b+2,:) = base1;
            vertices(b+3,:) = base2;
            faces(i,:) = [b+1, b+2, b+3];
        end
    end

    % ==============================================================
    %  群体指标
    % ==============================================================
    function [p_val, m_val, centroid] = compute_metrics()
        centroid = mean(pos, 1);
        % 极化度
        sum_dir = sum(dir, 1);
        p_val = norm(sum_dir) / N;
        % 角动量
        r_ic = pos - centroid;
        r_mag = sqrt(sum(r_ic.^2, 2));
        valid = r_mag > 1e-12;
        if any(valid)
            r_hat = r_ic(valid,:) ./ r_mag(valid);
            c = cross(r_hat, dir(valid,:), 2);
            m_val = norm(sum(c, 1)) / N;
        else
            m_val = 0;
        end
    end

    % ==============================================================
    %  定时器回调 — 仿真 + 渲染
    % ==============================================================
    function on_timer(~, ~)
        if ~isvalid(fig), return; end

        real_dt = toc(tic_ref);
        tic_ref = tic;
        real_dt = min(real_dt, 0.1);  % 防止帧间隔过长

        params = get_params();
        tau_val = params.tau;

        % 检查个体数变化
        cur_N = round(params.N);
        if cur_N ~= N
            init_agents(cur_N);
        end

        % 仿真步进
        if ~paused
            sim_accum = sim_accum + real_dt;
            steps = 0;
            while sim_accum >= tau_val && steps < 3
                sim_accum = sim_accum - tau_val;
                steps = steps + 1;
                step_simulation(tau_val);
            end
        end

        % 计算指标
        [p_group, m_group, centroid] = compute_metrics();

        % 边界检查 selected_idx
        if selected_idx > N
            selected_idx = 0;
        end

        % ------ 更新渲染 ------
        update_graphics(params, centroid);

        drawnow limitrate;
    end

    % ==============================================================
    %  渲染更新
    % ==============================================================
    function update_graphics(params, centroid)
        rr = params.rr;
        ro = rr + params.dro;
        ra = ro + params.dra;
        alpha_rad_val = deg2rad(params.alpha);

        % ---- 地面网格 ----
        if show_grid
            grid_step = 5;
            grid_half = 8;
            cx = round(centroid(1)/grid_step) * grid_step;
            cy = round(centroid(2)/grid_step) * grid_step;
            extent = grid_half * grid_step;
            line_idx = 1;
            for i = -grid_half:grid_half
                if line_idx > length(grid_lines), break; end
                y_val = cy + i * grid_step;
                set(grid_lines(line_idx), ...
                    'XData', [cx-extent, cx+extent], ...
                    'YData', [y_val, y_val], ...
                    'ZData', [0 0], ...
                    'Color', COL_GRID + (i==0) * (COL_GRID_AX - COL_GRID), ...
                    'Visible', 'on');
                line_idx = line_idx + 1;
            end
            for i = -grid_half:grid_half
                if line_idx > length(grid_lines), break; end
                x_val = cx + i * grid_step;
                set(grid_lines(line_idx), ...
                    'XData', [x_val, x_val], ...
                    'YData', [cy-extent, cy+extent], ...
                    'ZData', [0 0], ...
                    'Color', COL_GRID + (i==0) * (COL_GRID_AX - COL_GRID), ...
                    'Visible', 'on');
                line_idx = line_idx + 1;
            end
            for k = line_idx:length(grid_lines)
                set(grid_lines(k), 'Visible', 'off');
            end
        else
            for k = 1:length(grid_lines)
                set(grid_lines(k), 'Visible', 'off');
            end
        end

        % ---- 阴影散点 (z=0 投影) ----
        set(h_shadow, 'XData', pos(:,1), 'YData', pos(:,2), ...
            'ZData', zeros(N,1));

        % ---- 垂线 (从个体到阴影) ----
        drop_x = nan(3*N, 1);
        drop_y = nan(3*N, 1);
        drop_z = nan(3*N, 1);
        for i = 1:N
            base = (i-1)*3;
            drop_x(base+1) = pos(i,1); drop_y(base+1) = pos(i,2); drop_z(base+1) = pos(i,3);
            drop_x(base+2) = pos(i,1); drop_y(base+2) = pos(i,2); drop_z(base+2) = 0;
            % drop_x(base+3) = nan (已默认)
        end
        set(h_drop, 'XData', drop_x, 'YData', drop_y, 'ZData', drop_z);

        % ---- 个体三角形 (patch) ----
        [verts, fcs] = build_triangles(pos, dir, TRI_SIZE);

        if ~show_debug || selected_idx == 0
            % 正常模式：统一颜色，边缘用 COL_AGENT_EDGE 描边
            face_colors = repmat(COL_AGENT, N, 1);
            set(h_sel, 'XData', nan, 'YData', nan, 'ZData', nan);
        else
            % 调试模式：按区域着色 (与 Python 版对齐)
            si = selected_idx;
            dists = sqrt(sum((pos - pos(si,:)).^2, 2));

            face_colors = repmat(COL_NEUTRAL, N, 1);
            for j = 1:N
                if j == si
                    face_colors(j,:) = COL_SELECTED;
                    continue;
                end
                d_ij = dists(j);
                if d_ij < rr
                    face_colors(j,:) = COL_NB_ZOR;
                elseif d_ij < ro
                    vec_to = (pos(j,:) - pos(si,:));
                    if d_ij > 1e-12
                        vec_to = vec_to / d_ij;
                    end
                    if in_fov(dir(si,:), vec_to, alpha_rad_val)
                        face_colors(j,:) = COL_NB_ZOO;
                    end
                elseif d_ij < ra
                    vec_to = (pos(j,:) - pos(si,:));
                    if d_ij > 1e-12
                        vec_to = vec_to / d_ij;
                    end
                    if in_fov(dir(si,:), vec_to, alpha_rad_val)
                        face_colors(j,:) = COL_NB_ZOA;
                    end
                end
            end

            % 选中高亮标记
            set(h_sel, 'XData', pos(si,1), 'YData', pos(si,2), 'ZData', pos(si,3));
        end

        % 更新 patch 数据
        % 正常模式：面色 COL_AGENT，边缘色 COL_AGENT_EDGE (对应 Python 版 fill/outline)
        % 调试模式：边缘色与面色一致 (对应 Python 版各区域用同色描边)
        if ~show_debug || selected_idx == 0
            set(h_agents_patch, ...
                'Vertices', verts, ...
                'Faces', fcs, ...
                'FaceVertexCData', face_colors, ...
                'FaceColor', 'flat', ...
                'EdgeColor', COL_AGENT_EDGE, ...
                'LineWidth', 0.5);
        else
            set(h_agents_patch, ...
                'Vertices', verts, ...
                'Faces', fcs, ...
                'FaceVertexCData', face_colors, ...
                'FaceColor', 'flat', ...
                'EdgeColor', 'flat', ...
                'LineWidth', 0.5);
        end

        % ---- 调试: 行为区圆圈 ----
        if show_debug && selected_idx >= 1 && selected_idx <= N
            si = selected_idx;
            sp = pos(si,:);

            cx_c = cos(theta_c);
            sx_c = sin(theta_c);
            zz = zeros(size(theta_c));

            % ZOA 圆圈 (XY平面 + XZ平面 + YZ平面)
            set(h_zoa_circle, ...
                'XData', [sp(1)+ra*cx_c, nan, sp(1)+ra*cx_c, nan, sp(1)+zz], ...
                'YData', [sp(2)+ra*sx_c, nan, sp(2)+zz,      nan, sp(2)+ra*cx_c], ...
                'ZData', [sp(3)+zz,      nan, sp(3)+ra*sx_c, nan, sp(3)+ra*sx_c], ...
                'Visible', 'on');
            set(h_zoo_circle, ...
                'XData', [sp(1)+ro*cx_c, nan, sp(1)+ro*cx_c, nan, sp(1)+zz], ...
                'YData', [sp(2)+ro*sx_c, nan, sp(2)+zz,      nan, sp(2)+ro*cx_c], ...
                'ZData', [sp(3)+zz,      nan, sp(3)+ro*sx_c, nan, sp(3)+ro*sx_c], ...
                'Visible', 'on');
            set(h_zor_circle, ...
                'XData', [sp(1)+rr*cx_c, nan, sp(1)+rr*cx_c, nan, sp(1)+zz], ...
                'YData', [sp(2)+rr*sx_c, nan, sp(2)+zz,      nan, sp(2)+rr*cx_c], ...
                'ZData', [sp(3)+zz,      nan, sp(3)+rr*sx_c, nan, sp(3)+rr*sx_c], ...
                'Visible', 'on');

            % 期望方向箭头
            [desired_d, ~] = compute_desired_for_display(si, rr, ro, ra, alpha_rad_val);
            arr_len = 3;
            set(h_desired_arrow, ...
                'XData', sp(1), 'YData', sp(2), 'ZData', sp(3), ...
                'UData', desired_d(1)*arr_len, ...
                'VData', desired_d(2)*arr_len, ...
                'WData', desired_d(3)*arr_len, ...
                'Visible', 'on');
        else
            set(h_zoa_circle, 'Visible', 'off');
            set(h_zoo_circle, 'Visible', 'off');
            set(h_zor_circle, 'Visible', 'off');
            set(h_desired_arrow, 'Visible', 'off');
        end

        % ---- 坐标轴范围跟随质心 ----
        extent_ax = 30;
        set(ax3d, ...
            'XLim', centroid(1) + [-extent_ax extent_ax], ...
            'YLim', centroid(2) + [-extent_ax extent_ax], ...
            'ZLim', centroid(3) + [-extent_ax extent_ax]);

        % ---- 信息文本 ----
        [az_v, el_v] = view(ax3d);
        info_str = sprintf([ ...
            '个体数: %d\n' ...
            '状态: %s\n' ...
            '相机: az=%.0f° el=%.0f°\n' ...
            '\n' ...
            '极化度 p: %.3f\n' ...
            '角动量 m: %.3f'], ...
            N, ...
            conditional_str(paused, '暂停', '运行中'), ...
            mod(az_v,360), el_v, ...
            p_group, m_group);
        if show_debug && selected_idx >= 1 && selected_idx <= N
            info_str = sprintf('%s\n\n选中: #%d\n决策: %s', ...
                info_str, selected_idx, debug_source);
        end
        set(h_info, 'String', info_str);

        % ---- 面板底部区域信息 ----
        set(h_zone_info, 'String', sprintf( ...
            'r_r = %.1f\nr_o = r_r + Dr_o = %.1f\nr_a = r_o + Dr_a = %.1f', ...
            rr, ro, ra));
        set(h_metric_info, 'String', sprintf( ...
            '极化度 p: %.3f\n角动量 m: %.3f', ...
            p_group, m_group));
    end

    % ==============================================================
    %  辅助：计算选中个体的期望方向（用于显示）
    % ==============================================================
    function [desired, src] = compute_desired_for_display(si, rr, ro, ra, alpha_rad_val)
        zor = [];
        zoo = [];
        zoa = [];
        for j = 1:N
            if j == si, continue; end
            diff_v = pos(j,:) - pos(si,:);
            d_ij = norm(diff_v);
            if d_ij < 1e-12
                zor(end+1) = j; %#ok<AGROW>
                continue;
            end
            if d_ij < rr
                zor(end+1) = j; %#ok<AGROW>
            elseif d_ij < ro
                vec_to = diff_v / d_ij;
                if in_fov(dir(si,:), vec_to, alpha_rad_val)
                    zoo(end+1) = j; %#ok<AGROW>
                end
            elseif d_ij < ra
                vec_to = diff_v / d_ij;
                if in_fov(dir(si,:), vec_to, alpha_rad_val)
                    zoa(end+1) = j; %#ok<AGROW>
                end
            end
        end
        [desired, src] = compute_desired(si, zor, zoo, zoa);
    end

    % ==============================================================
    %  回调函数
    % ==============================================================
    function on_key_press(~, evt)
        switch evt.Key
            case 'space'
                do_toggle_pause();
            case 'r'
                do_reset();
            case 'd'
                do_toggle_debug();
            case 'g'
                do_toggle_grid();
            case 'escape'
                on_close(fig, []);
            case '1'
                do_preset(1);
            case '2'
                do_preset(2);
            case '3'
                do_preset(3);
            case '4'
                do_preset(4);
        end
    end

    function on_scroll(~, evt)
        cp = get(fig, 'CurrentPoint');
        if cp(1) > 750, return; end

        factor = 1.1^(-evt.VerticalScrollCount);
        camva(ax3d, max(1, min(120, camva(ax3d) / factor)));
    end

    function on_mouse_down(~, ~)
        cp = get(fig, 'CurrentPoint');
        if cp(1) > 750, return; end

        mouse_down = true;
        mouse_down_pos = cp(1:2);
        mouse_dragged = false;
    end

    function on_mouse_up(~, ~)
        if mouse_down && ~mouse_dragged && show_debug
            cp = get(fig, 'CurrentPoint');
            if cp(1) < 750
                select_agent_at(cp);
            end
        end
        mouse_down = false;
    end

    function on_mouse_move(~, ~)
        if ~mouse_down, return; end
        cp = get(fig, 'CurrentPoint');
        dx = cp(1) - mouse_down_pos(1);
        dy = cp(2) - mouse_down_pos(2);

        if ~mouse_dragged && sqrt(dx^2 + dy^2) > CLICK_TOL
            mouse_dragged = true;
        end

        if mouse_dragged
            [az_cur, el_cur] = view(ax3d);
            az_new = az_cur - dx * 0.5;
            el_new = el_cur + dy * 0.5;
            el_new = max(5, min(85, el_new));
            view(ax3d, az_new, el_new);
            mouse_down_pos = cp(1:2);
        end
    end

    function select_agent_at(click_pos)
        ax_pos = getpixelposition(ax3d);
        lx = click_pos(1) - ax_pos(1);
        ly = click_pos(2) - ax_pos(2);
        if lx < 0 || lx > ax_pos(3) || ly < 0 || ly > ax_pos(4)
            return;
        end

        [az_v, el_v] = view(ax3d);
        cam_pos_val = campos(ax3d);
        cam_tgt_val = camtarget(ax3d);

        best_dist = 30;
        best_idx = 0;

        for i = 1:N
            [px, py] = ds2nfu_approx(ax3d, pos(i,1), pos(i,2), pos(i,3));
            px_pix = ax_pos(1) + px * ax_pos(3);
            py_pix = ax_pos(2) + py * ax_pos(4);
            d = sqrt((px_pix - click_pos(1))^2 + (py_pix - click_pos(2))^2);
            if d < best_dist
                best_dist = d;
                best_idx = i;
            end
        end
        selected_idx = best_idx;
    end

    function [nx, ny] = ds2nfu_approx(ax_h, x, y, z)
        xlm = get(ax_h, 'XLim');
        ylm = get(ax_h, 'YLim');
        zlm = get(ax_h, 'ZLim');

        [az_v, el_v] = view(ax_h);
        az_r = deg2rad(az_v);
        el_r = deg2rad(el_v);

        xn = 2*(x - xlm(1))/(xlm(2)-xlm(1)) - 1;
        yn = 2*(y - ylm(1))/(ylm(2)-ylm(1)) - 1;
        zn = 2*(z - zlm(1))/(zlm(2)-zlm(1)) - 1;

        ca = cos(az_r); sa = sin(az_r);
        ce = cos(el_r); se = sin(el_r);

        px = -xn*sa + yn*ca;
        py = -(xn*ca + yn*sa)*se + zn*ce;

        nx = (px + 1) / 2;
        ny = (py + 1) / 2;
    end

    % ==============================================================
    %  回调分发
    % ==============================================================
    function slider_cb_dispatch(src, ~)
        k_val = get(src, 'UserData');
        on_slider_change(k_val, src);
    end

    function preset_cb_dispatch(src, ~)
        k_val = get(src, 'UserData');
        do_preset(k_val);
    end

    function on_slider_change(k, src)
        val = get(src, 'Value');
        is_int = slider_cfg{k, 6};
        fmt = slider_cfg{k, 7};
        lbl = slider_cfg{k, 1};
        if is_int
            val = round(val);
            set(src, 'Value', val);
        end
        set(h_slider_labels(k), 'String', sprintf([lbl ': ' fmt], val));
    end

    function do_reset()
        p = get_params();
        init_agents(round(p.N));
    end

    function do_toggle_pause()
        paused = ~paused;
    end

    function do_toggle_debug()
        show_debug = ~show_debug;
        if ~show_debug
            selected_idx = 0;
        end
    end

    function do_toggle_grid()
        show_grid = ~show_grid;
    end

    function do_preset(idx)
        dro_idx = find(strcmp(slider_keys, 'dro'));
        dra_idx = find(strcmp(slider_keys, 'dra'));
        alpha_idx = find(strcmp(slider_keys, 'alpha'));

        set(h_sliders(dro_idx), 'Value', preset_dro(idx));
        on_slider_change(dro_idx, h_sliders(dro_idx));
        set(h_sliders(dra_idx), 'Value', preset_dra(idx));
        on_slider_change(dra_idx, h_sliders(dra_idx));
        set(h_sliders(alpha_idx), 'Value', preset_alpha(idx));
        on_slider_change(alpha_idx, h_sliders(alpha_idx));

        do_reset();
    end

    function on_close(~, ~)
        try
            stop(anim_timer);
            delete(anim_timer);
        catch
        end
        delete(fig);
    end

    % ==============================================================
    %  工具函数
    % ==============================================================
    function s = conditional_str(cond, s_true, s_false)
        if cond
            s = s_true;
        else
            s = s_false;
        end
    end

end  % ====== 主函数结束 ======
