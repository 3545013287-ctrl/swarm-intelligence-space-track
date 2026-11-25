function auction_task_allocation()
% AUCTION_TASK_ALLOCATION  基于拍卖的多代理任务分配 
% 快捷键:
%   Space - 暂停/继续    S - 单步拍卖
%   A     - 自动拍卖开关  R - 重置
%   M     - 切换拍卖机制  Esc - 退出
%   鼠标左键点击仿真区 → 生成紧急任务

    %% ======== 全局常量 ========
    SIM_W  = 820;   SIM_H  = 800;
    PANEL_W = 380;
    WIN_W  = SIM_W + PANEL_W;
    WIN_H  = SIM_H;

    AGENT_SPEED    = 80;        % 像素/秒
    ARRIVE_THRESH  = 8;
    MAX_PENDING    = 12;
    MAX_COMPLETED  = 20;
    MAX_LOG_DISPLAY = 6;
    TARGET_FPS     = 30;
    DT             = 1 / TARGET_FPS;

    AGENT_COLORS = [ ...
        255,105,105; 100,190,255; 105,240,140; 255,215, 80; ...
        210,150,255; 255,165,100; 100,240,225; 255,140,200; ...
        180,240,100; 190,200,215 ] / 255;

    MECH_NAMES = {'距离竞价 (Distance)', '加权竞价 (Weighted)'};

    % —— 配色 ——
    COL_BG     = [15,15,25]/255;
    COL_PANEL  = [25,25,40]/255;
    COL_TEXT   = [200,220,240]/255;
    COL_DIM    = [120,130,150]/255;
    COL_TITLE  = [0,220,255]/255;
    COL_SEP    = [60,60,90]/255;
    COL_GRID   = [30,30,45]/255;
    COL_TASK_R = [180,190,200]/255;
    COL_TASK_U = [255,75,75]/255;
    COL_DONE   = [70,70,85]/255;
    COL_HL     = [255,230,50]/255;
    COL_WIN    = [50,255,160]/255;

    %% ======== 仿真状态变量 ========
    % Agent 字段: id, pos(1x2), color(1x3), status, current_task(ID), queued_task(ID)
    agents = [];
    % Task 字段: id, pos(1x2), task_type, status, assigned_agent(ID), created_time, completed_time
    tasks  = [];
    task_id_counter = 0;

    paused           = true;
    auto_auction     = false;
    task_timer_acc   = 0;
    auction_timer_acc = 0;

    mechanism     = 1;      % 1 = 距离竞价, 2 = 加权竞价
    round_num     = 0;
    auction_log   = {};
    last_task_id  = 0;      % 最近拍卖的任务 ID
    last_bids     = [];     % struct array
    last_winner_id = 0;
    pulse_time    = 0;

    param_num_agents      = 5;
    param_task_interval   = 2.0;
    param_auction_interval = 1.5;
    param_busy_penalty    = 50.0;
    prev_num_agents       = 5;

    running = true;

    %% ======== 创建 Figure 与 Axes ========
    fig = figure('Name','基于拍卖的任务分配机制 - 演示 (MATLAB)', ...
        'NumberTitle','off', 'MenuBar','none', 'ToolBar','none', ...
        'Units','pixels', 'Position',[60, 40, WIN_W, WIN_H], ...
        'Color', COL_BG, ...
        'KeyPressFcn',    @on_key_press, ...
        'WindowButtonDownFcn', @on_mouse_click, ...
        'CloseRequestFcn', @on_close, ...
        'Resize','off');

    % 仿真区 Axes
    ax = axes('Parent',fig, 'Units','pixels', ...
        'Position',[1, 1, SIM_W-2, SIM_H-2], ...
        'Color',COL_BG, ...
        'XLim',[0, SIM_W], 'YLim',[0, SIM_H], ...
        'YDir','reverse', ...
        'XTick',[], 'YTick',[], ...
        'Box','on', 'XColor',COL_SEP, 'YColor',COL_SEP, ...
        'Clipping','on');
    hold(ax,'on');

    % 信息面板 Axes
    ax_p = axes('Parent',fig, 'Units','pixels', ...
        'Position',[SIM_W, 1, PANEL_W-2, SIM_H-2], ...
        'Color',COL_PANEL, ...
        'XLim',[0, PANEL_W], 'YLim',[0, SIM_H], ...
        'YDir','reverse', ...
        'XTick',[], 'YTick',[], ...
        'Box','on', 'XColor',COL_SEP, 'YColor',COL_SEP);
    hold(ax_p,'on');

    %% ======== UI 控件（滑块 + 按钮）========
    % 控件区域在面板下半部分，用 figure 像素坐标（原点左下角）
    LX = SIM_W + 15;          % 控件 x 起点
    LW = PANEL_W - 30;        % 控件可用宽度

    % —— 四个滑块（从上到下对应 pygame y=518,560,602,644）——
    sl_py_y    = [518, 560, 602, 644];
    sl_labels  = {'代理数量', '任务生成间隔(s)', '自动拍卖间隔(s)', '忙碌惩罚(机制2)'};
    sl_ranges  = [3,10; 0.3,3.0; 0.1,3.0; 0,200];
    sl_defaults = [5, 2.0, 1.5, 50.0];

    ui_sliders      = gobjects(4,1);
    ui_slider_labels = gobjects(4,1);
    for i = 1:4
        my = WIN_H - sl_py_y(i) - 12;
        ui_slider_labels(i) = uicontrol(fig,'Style','text', ...
            'Position',[LX, my+18, LW, 16], ...
            'String', format_slider_str(i, sl_defaults(i)), ...
            'ForegroundColor',COL_TEXT, 'BackgroundColor',COL_PANEL, ...
            'FontSize',9, 'HorizontalAlignment','left');
        ui_sliders(i) = uicontrol(fig,'Style','slider', ...
            'Position',[LX, my, LW, 16], ...
            'Min',sl_ranges(i,1), 'Max',sl_ranges(i,2), ...
            'Value',sl_defaults(i), ...
            'SliderStep',[0.02, 0.1], ...
            'BackgroundColor',[0.15,0.15,0.22], ...
            'Callback',@(src,~) on_slider_change(i,src));
    end

    % —— 五个按钮 ——
    btn_w = (LW - 10) / 2;
    btn_h = 27;
    by = [692, 724, 756];   % pygame y 坐标

    ui_btn_pause = uicontrol(fig,'Style','pushbutton', ...
        'Position',[LX, WIN_H-by(1)-btn_h, btn_w, btn_h], ...
        'String','暂停/继续 (Space)', 'FontSize',8, ...
        'ForegroundColor',[.8,.9,1], 'BackgroundColor',[.16,.24,.35], ...
        'Callback',@(~,~) toggle_pause());

    uicontrol(fig,'Style','pushbutton', ...
        'Position',[LX+btn_w+10, WIN_H-by(1)-btn_h, btn_w, btn_h], ...
        'String','单步拍卖 (S)', 'FontSize',8, ...
        'ForegroundColor',[.8,.9,1], 'BackgroundColor',[.16,.24,.35], ...
        'Callback',@(~,~) step_auction());

    ui_btn_auto = uicontrol(fig,'Style','pushbutton', ...
        'Position',[LX, WIN_H-by(2)-btn_h, btn_w, btn_h], ...
        'String','自动拍卖 (A)', 'FontSize',8, ...
        'ForegroundColor',[.8,.9,1], 'BackgroundColor',[.16,.24,.35], ...
        'Callback',@(~,~) toggle_auto());

    uicontrol(fig,'Style','pushbutton', ...
        'Position',[LX+btn_w+10, WIN_H-by(2)-btn_h, btn_w, btn_h], ...
        'String','重置 (R)', 'FontSize',8, ...
        'ForegroundColor',[.8,.9,1], 'BackgroundColor',[.16,.24,.35], ...
        'Callback',@(~,~) do_reset());

    uicontrol(fig,'Style','pushbutton', ...
        'Position',[LX, WIN_H-by(3)-btn_h, LW, btn_h], ...
        'String','切换机制 (M)', 'FontSize',8, ...
        'ForegroundColor',[.8,.9,1], 'BackgroundColor',[.16,.24,.35], ...
        'Callback',@(~,~) toggle_mechanism());

    % 控制区标题标签
    uicontrol(fig,'Style','text', ...
        'Position',[LX, WIN_H-478-6, LW, 18], ...
        'String','控制面板:', ...
        'ForegroundColor',COL_TITLE, 'BackgroundColor',COL_PANEL, ...
        'FontSize',10, 'FontWeight','bold', 'HorizontalAlignment','left');

    %% ======== 初始化并进入主循环 ========
    reset_all();
    update_slider_labels();

    while running && isvalid(fig)
        t_start = tic;

        % ---- 读取滑块参数 ----
        cur_n = round(get(ui_sliders(1), 'Value'));
        param_task_interval    = get(ui_sliders(2), 'Value');
        param_auction_interval = get(ui_sliders(3), 'Value');
        param_busy_penalty     = get(ui_sliders(4), 'Value');

        if cur_n ~= prev_num_agents
            param_num_agents = cur_n;
            reset_all();
            set(ui_sliders(1), 'Value', cur_n);
        end

        pulse_time = pulse_time + DT * 4.5;

        % ---- 仿真更新 ----
        if ~paused
            % 自动生成常规任务
            task_timer_acc = task_timer_acc + DT;
            if task_timer_acc >= param_task_interval
                tx = 50 + rand*(SIM_W-100);
                ty = 50 + rand*(SIM_H-100);
                spawn_task(tx, ty, 'regular');
                task_timer_acc = 0;
            end

            % 自动拍卖
            if auto_auction
                auction_timer_acc = auction_timer_acc + DT;
                if auction_timer_acc >= param_auction_interval
                    run_auction_round();
                    auction_timer_acc = 0;
                end
            end

            % 代理运动
            for k = 1:numel(agents)
                if strcmp(agents(k).status,'busy') && agents(k).current_task > 0
                    ti = find_task_idx(agents(k).current_task);
                    if ti == 0, continue; end
                    target = tasks(ti).pos;
                    dvec = target - agents(k).pos;
                    d = norm(dvec);
                    if d < ARRIVE_THRESH
                        agents(k).pos = target;
                        complete_current(k);
                    else
                        dir_v = dvec / d;
                        step_s = min(AGENT_SPEED * DT, d);
                        agents(k).pos = agents(k).pos + dir_v * step_s;
                    end
                end
            end

            % 清理过多已完成任务
            cleanup_completed();
        end

        % ---- 渲染 ----
        draw_scene();
        drawnow limitrate;

        elapsed = toc(t_start);
        if elapsed < DT
            pause(DT - elapsed);
        end
    end

    % 退出清理
    if isvalid(fig), delete(fig); end

    %% ================================================================
    %                       嵌套函数定义
    %  ================================================================

    % ------ 状态管理 ------

    function reset_all()
        task_id_counter = 0;
        n = param_num_agents;
        agents = repmat(struct('id',0,'pos',[0,0],'color',[0,0,0], ...
            'status','idle','current_task',0,'queued_task',0), 1, n);
        for kk = 1:n
            agents(kk).id    = kk;
            agents(kk).pos   = [60+rand*(SIM_W-120), 60+rand*(SIM_H-120)];
            agents(kk).color = AGENT_COLORS(mod(kk-1,10)+1, :);
        end
        tasks = struct('id',{},'pos',{},'task_type',{},'status',{}, ...
                       'assigned_agent',{},'created_time',{},'completed_time',{});
        round_num      = 0;
        auction_log    = {};
        last_task_id   = 0;
        last_bids      = [];
        last_winner_id = 0;
        paused         = true;
        auto_auction   = false;
        task_timer_acc = 0;
        auction_timer_acc = 0;
        prev_num_agents = n;
        pulse_time     = 0;
        update_auto_btn_color();
    end

    function spawn_task(x, y, ttype)
        if ~isempty(tasks)
            pend_n = sum(strcmp({tasks.status}, 'pending'));
        else
            pend_n = 0;
        end
        if pend_n >= MAX_PENDING, return; end
        task_id_counter = task_id_counter + 1;
        t.id             = task_id_counter;
        t.pos            = [x, y];
        t.task_type      = ttype;
        t.status         = 'pending';
        t.assigned_agent = 0;
        t.created_time   = now * 86400;
        t.completed_time = 0;
        if isempty(tasks)
            tasks = t;
        else
            tasks(end+1) = t;
        end
    end

    function ti = find_task_idx(task_id)
        ti = 0;
        if task_id == 0 || isempty(tasks), return; end
        ids = [tasks.id];
        idx = find(ids == task_id, 1);
        if ~isempty(idx), ti = idx; end
    end

    function ai = find_agent_idx(agent_id)
        ai = 0;
        if agent_id == 0 || isempty(agents), return; end
        ids = [agents.id];
        idx = find(ids == agent_id, 1);
        if ~isempty(idx), ai = idx; end
    end

    function complete_current(agent_k)
        ct = agents(agent_k).current_task;
        ti = find_task_idx(ct);
        if ti > 0
            tasks(ti).status = 'completed';
            tasks(ti).completed_time = now * 86400;
        end
        if agents(agent_k).queued_task > 0
            agents(agent_k).current_task = agents(agent_k).queued_task;
            agents(agent_k).queued_task  = 0;
        else
            agents(agent_k).current_task = 0;
            agents(agent_k).status       = 'idle';
        end
    end

    function cleanup_completed()
        if isempty(tasks), return; end
        done_mask = strcmp({tasks.status}, 'completed');
        done_idx  = find(done_mask);
        if numel(done_idx) <= MAX_COMPLETED, return; end
        ctimes = [tasks(done_idx).completed_time];
        [~, ord] = sort(ctimes);
        remove_idx = done_idx(ord(1:end-MAX_COMPLETED));
        remove_ids = [tasks(remove_idx).id];
        tasks(remove_idx) = [];
        % 修正 last_task_id
        if ismember(last_task_id, remove_ids)
            last_task_id = 0;
        end
    end

    % ------ 拍卖引擎 ------

    function success = run_auction_round()
        success = false;
        if isempty(tasks), return; end

        % 找 pending 任务
        pend_mask = strcmp({tasks.status}, 'pending');
        pend_idx  = find(pend_mask);
        if isempty(pend_idx), return; end

        % 按优先级排序（urgent 优先，再按创建时间）
        prios = zeros(numel(pend_idx), 2);
        for kk = 1:numel(pend_idx)
            ii = pend_idx(kk);
            prios(kk,1) = double(strcmp(tasks(ii).task_type,'regular'));
            prios(kk,2) = tasks(ii).created_time;
        end
        [~, ord] = sortrows(prios);
        pend_idx = pend_idx(ord);
        ti = pend_idx(1);
        tpos = tasks(ti).pos;

        % 计算竞标
        bids = repmat(struct('agent_id',0,'cost',NaN,'eligible',false, ...
                             'status_str',''), 1, numel(agents));
        for kk = 1:numel(agents)
            bids(kk).agent_id = agents(kk).id;
            if mechanism == 1
                if strcmp(agents(kk).status,'idle')
                    bids(kk).cost = norm(agents(kk).pos - tpos);
                    bids(kk).eligible = true;
                    bids(kk).status_str = '空闲';
                else
                    bids(kk).eligible = false;
                    bids(kk).status_str = '忙碌';
                end
            else
                if strcmp(agents(kk).status,'idle')
                    bids(kk).cost = norm(agents(kk).pos - tpos);
                    bids(kk).eligible = true;
                    bids(kk).status_str = '空闲';
                elseif strcmp(agents(kk).status,'busy') && agents(kk).queued_task==0
                    ct_idx = find_task_idx(agents(kk).current_task);
                    if ct_idx > 0
                        base_d = norm(tasks(ct_idx).pos - tpos);
                    else
                        base_d = norm(agents(kk).pos - tpos);
                    end
                    bids(kk).cost = base_d + param_busy_penalty;
                    bids(kk).eligible = true;
                    bids(kk).status_str = '忙碌';
                else
                    bids(kk).eligible = false;
                    bids(kk).status_str = '忙碌(满)';
                end
            end
        end

        elig = find([bids.eligible], 1);
        if isempty(elig)
            last_task_id   = tasks(ti).id;
            last_bids      = bids;
            last_winner_id = 0;
            return;
        end

        costs = [bids.cost];
        costs(~[bids.eligible]) = Inf;
        [min_cost, win_k] = min(costs);
        win_id = bids(win_k).agent_id;
        ai = find_agent_idx(win_id);

        % 分配
        if strcmp(agents(ai).status,'idle')
            agents(ai).current_task = tasks(ti).id;
            agents(ai).status = 'busy';
        else
            agents(ai).queued_task = tasks(ti).id;
        end
        tasks(ti).status = 'assigned';
        tasks(ti).assigned_agent = win_id;

        round_num      = round_num + 1;
        last_task_id   = tasks(ti).id;
        last_bids      = bids;
        last_winner_id = win_id;

        if strcmp(tasks(ti).task_type,'urgent'), ttag='紧急'; else, ttag='常规'; end
        entry = sprintf('R%d: T%d(%s) -> A%d (%.1f)', ...
            round_num, tasks(ti).id, ttag, win_id, min_cost);
        auction_log{end+1} = entry;
        if numel(auction_log) > 30
            auction_log = auction_log(end-29:end);
        end
        success = true;
    end

    % ------ 绘制场景 ------

    function draw_scene()
        % ====== 仿真区 ======
        cla(ax);

        % 网格
        for gx = 0:50:SIM_W
            plot(ax, [gx,gx], [0,SIM_H], '-', 'Color',COL_GRID, 'LineWidth',0.5);
        end
        for gy = 0:50:SIM_H
            plot(ax, [0,SIM_W], [gy,gy], '-', 'Color',COL_GRID, 'LineWidth',0.5);
        end

        % 绘制已完成任务
        for kk = 1:numel(tasks)
            if strcmp(tasks(kk).status,'completed')
                plot(ax, tasks(kk).pos(1), tasks(kk).pos(2), '.', ...
                    'Color',COL_DONE, 'MarkerSize',8);
            end
        end

        % 绘制连线（代理 → 当前任务：实线；代理 → 排队任务：虚线）
        for kk = 1:numel(agents)
            if agents(kk).current_task > 0
                cti = find_task_idx(agents(kk).current_task);
                if cti > 0 && ~strcmp(tasks(cti).status,'completed')
                    plot(ax, [agents(kk).pos(1), tasks(cti).pos(1)], ...
                             [agents(kk).pos(2), tasks(cti).pos(2)], ...
                        '-', 'Color',agents(kk).color, 'LineWidth',2);
                end
            end
            if agents(kk).queued_task > 0
                qti = find_task_idx(agents(kk).queued_task);
                if qti > 0 && ~strcmp(tasks(qti).status,'completed')
                    dim_c = max(0, agents(kk).color - 0.25);
                    plot(ax, [agents(kk).pos(1), tasks(qti).pos(1)], ...
                             [agents(kk).pos(2), tasks(qti).pos(2)], ...
                        '--', 'Color',dim_c, 'LineWidth',1);
                end
            end
        end

        % 绘制 pending / assigned 任务
        for kk = 1:numel(tasks)
            if strcmp(tasks(kk).status,'completed'), continue; end
            tx = tasks(kk).pos(1);
            ty = tasks(kk).pos(2);
            sz = 11;
            is_hl = (last_task_id > 0 && tasks(kk).id == last_task_id ...
                     && ~strcmp(tasks(kk).status,'completed'));

            if strcmp(tasks(kk).status,'assigned') && tasks(kk).assigned_agent > 0
                aai = find_agent_idx(tasks(kk).assigned_agent);
                if aai > 0
                    fc = agents(aai).color;
                else
                    fc = COL_TASK_R;
                end
                draw_diamond(ax, tx, ty, sz, fc, [1,1,1], 1);
            else
                if strcmp(tasks(kk).task_type,'urgent')
                    draw_diamond(ax, tx, ty, sz, 'none', COL_TASK_U, 2);
                    draw_diamond(ax, tx, ty, 5, COL_TASK_U, 'none', 0);
                else
                    draw_diamond(ax, tx, ty, sz, 'none', COL_TASK_R, 2);
                end
            end

            % 高亮脉冲
            if is_hl
                glow = sz + 5 + round(2*sin(pulse_time));
                draw_diamond(ax, tx, ty, glow, 'none', COL_HL, 2);
            end

            % 任务ID标签
            tag = '';
            if strcmp(tasks(kk).task_type,'urgent'), tag = '!'; end
            text(ax, tx+14, ty-2, sprintf('T%d%s', tasks(kk).id, tag), ...
                'Color',COL_TEXT, 'FontSize',7);
        end

        % 绘制代理
        for kk = 1:numel(agents)
            px = agents(kk).pos(1);
            py = agents(kk).pos(2);
            if strcmp(agents(kk).status,'busy')
                fc = max(0, agents(kk).color - 0.14);
            else
                fc = agents(kk).color;
            end
            % 主体圆
            plot(ax, px, py, 'o', 'MarkerSize',14, ...
                'MarkerFaceColor',fc, 'MarkerEdgeColor',[0.94,0.94,1], ...
                'LineWidth',1.5);
            % ID标签
            text(ax, px, py, sprintf('A%d',agents(kk).id), ...
                'Color',[0.06,0.06,0.1], 'FontSize',7, 'FontWeight','bold', ...
                'HorizontalAlignment','center', 'VerticalAlignment','middle');
        end

        % 仿真区左上角提示
        info_strs = { ...
            sprintf('状态: %s', status_string()), ...
            '左键点击仿真区 -> 生成紧急任务', ...
            'Space:暂停 S:单步 A:自动 R:重置 M:机制'};
        for kk = 1:numel(info_strs)
            c = COL_TEXT; if kk > 1, c = COL_DIM; end
            text(ax, 10, 8+kk*16, info_strs{kk}, 'Color',c, 'FontSize',8);
        end

        % ====== 信息面板 ======
        cla(ax_p);
        PX = 15;  % 面板内偏移
        y = 12;

        % 标题
        text(ax_p, PX, y, '拍卖任务分配 · 教学演示', ...
            'Color',COL_TITLE, 'FontSize',11, 'FontWeight','bold');
        y = y + 22;
        plot(ax_p, [PX, PANEL_W-PX], [y,y], '-', 'Color',COL_SEP);
        y = y + 14;

        % 轮次与机制
        text(ax_p, PX, y, sprintf('拍卖轮次: %d', round_num), ...
            'Color',COL_TEXT, 'FontSize',9);
        y = y + 16;
        text(ax_p, PX, y, sprintf('当前机制: %s', MECH_NAMES{mechanism}), ...
            'Color',COL_TEXT, 'FontSize',9);
        y = y + 18;
        plot(ax_p, [PX, PANEL_W-PX], [y,y], '-', 'Color',COL_SEP);
        y = y + 12;

        % 拍卖任务信息
        if last_task_id > 0
            lti = find_task_idx(last_task_id);
            if lti > 0
                tt = tasks(lti).task_type;
                if strcmp(tt,'urgent'), tstr='紧急'; tc=COL_TASK_U;
                else, tstr='常规'; tc=COL_TEXT; end
                text(ax_p, PX, y, sprintf('拍卖任务: T%d (%s)  @ (%.0f, %.0f)', ...
                    tasks(lti).id, tstr, tasks(lti).pos(1), tasks(lti).pos(2)), ...
                    'Color',tc, 'FontSize',9);
            else
                text(ax_p, PX, y, sprintf('拍卖任务: T%d (已清理)', last_task_id), ...
                    'Color',COL_DIM, 'FontSize',9);
            end
        else
            text(ax_p, PX, y, '等待第一轮拍卖...', 'Color',COL_DIM, 'FontSize',9);
        end
        y = y + 18;
        plot(ax_p, [PX, PANEL_W-PX], [y,y], '-', 'Color',COL_SEP);
        y = y + 10;

        % 竞价列表
        text(ax_p, PX, y, '竞价列表 (cost 矩阵):', 'Color',COL_TITLE, 'FontSize',9);
        y = y + 16;

        if ~isempty(last_bids)
            text(ax_p, PX, y, '  代理    状态    Cost      结果', ...
                'Color',[0.55,0.6,0.7], 'FontSize',8, 'FontName','FixedWidth');
            y = y + 14;
            for kk = 1:numel(last_bids)
                is_w = (last_winner_id > 0 && last_bids(kk).agent_id == last_winner_id);
                if last_bids(kk).eligible && ~isnan(last_bids(kk).cost)
                    cs = sprintf('%7.1f', last_bids(kk).cost);
                else
                    cs = '    ---';
                end
                if is_w, rs = ' <- 中标'; else, rs = ''; end
                line_str = sprintf('  A%-4d  %-6s %s  %s', ...
                    last_bids(kk).agent_id, last_bids(kk).status_str, cs, rs);
                if is_w
                    tc = COL_WIN;
                elseif ~last_bids(kk).eligible
                    tc = [0.35,0.35,0.43];
                else
                    tc = COL_TEXT;
                end
                text(ax_p, PX, y, line_str, 'Color',tc, 'FontSize',8, 'FontName','FixedWidth');
                y = y + 14;
            end
        else
            text(ax_p, PX, y, '  尚无竞价数据', 'Color',COL_DIM, 'FontSize',8);
            y = y + 14;
        end

        y = max(y + 4, 270);
        plot(ax_p, [PX, PANEL_W-PX], [y,y], '-', 'Color',COL_SEP);
        y = y + 10;

        % 拍卖日志
        text(ax_p, PX, y, '拍卖日志:', 'Color',COL_TITLE, 'FontSize',9);
        y = y + 16;
        if ~isempty(auction_log)
            n_show = min(MAX_LOG_DISPLAY, numel(auction_log));
            disp_log = auction_log(end-n_show+1:end);
            for kk = numel(disp_log):-1:1
                text(ax_p, PX+4, y, disp_log{kk}, 'Color',COL_TEXT, 'FontSize',8);
                y = y + 14;
            end
        else
            text(ax_p, PX+4, y, '暂无日志', 'Color',COL_DIM, 'FontSize',8);
            y = y + 14;
        end

        y = max(y + 4, 390);
        plot(ax_p, [PX, PANEL_W-PX], [y,y], '-', 'Color',COL_SEP);
        y = y + 10;

        % 系统状态
        text(ax_p, PX, y, '系统状态:', 'Color',COL_TITLE, 'FontSize',9);
        y = y + 16;

        if ~isempty(agents)
            idle_n = sum(strcmp({agents.status},'idle'));
            busy_n = sum(strcmp({agents.status},'busy'));
        else
            idle_n = 0; busy_n = 0;
        end
        if ~isempty(tasks)
            pend_n = sum(strcmp({tasks.status},'pending'));
            asgn_n = sum(strcmp({tasks.status},'assigned'));
            done_n = sum(strcmp({tasks.status},'completed'));
        else
            pend_n = 0; asgn_n = 0; done_n = 0;
        end
        na = numel(agents);
        stats = { ...
            sprintf('  空闲代理: %d / %d', idle_n, na), ...
            sprintf('  忙碌代理: %d / %d', busy_n, na), ...
            sprintf('  等待任务: %d', pend_n), ...
            sprintf('  已分配:   %d', asgn_n), ...
            sprintf('  已完成:   %d', done_n)};
        for kk = 1:numel(stats)
            text(ax_p, PX, y, stats{kk}, 'Color',COL_TEXT, 'FontSize',8);
            y = y + 13;
        end
    end

    % ------ 绘图辅助 ------

    function draw_diamond(target_ax, cx, cy, sz, face_c, edge_c, lw)
        vx = [cx, cx+sz, cx, cx-sz];
        vy = [cy-sz, cy, cy+sz, cy];
        if lw > 0 && ischar(face_c) && strcmp(face_c,'none')
            patch(target_ax, 'XData',vx, 'YData',vy, ...
                'FaceColor','none', 'EdgeColor',edge_c, 'LineWidth',lw);
        elseif lw > 0
            patch(target_ax, 'XData',vx, 'YData',vy, ...
                'FaceColor',face_c, 'EdgeColor',edge_c, 'LineWidth',lw);
        else
            patch(target_ax, 'XData',vx, 'YData',vy, ...
                'FaceColor',face_c, 'EdgeColor','none');
        end
    end

    function s = status_string()
        if paused
            s = '暂停';
        elseif auto_auction
            s = '自动拍卖';
        else
            s = '手动模式';
        end
    end

    function s = format_slider_str(idx, val)
        if idx == 1
            s = sprintf('%s: %d', sl_labels{idx}, round(val));
        else
            s = sprintf('%s: %.1f', sl_labels{idx}, val);
        end
    end

    function update_slider_labels()
        for kk = 1:4
            v = get(ui_sliders(kk), 'Value');
            set(ui_slider_labels(kk), 'String', format_slider_str(kk, v));
        end
    end

    function update_auto_btn_color()
        if auto_auction
            set(ui_btn_auto, 'BackgroundColor',[0,.55,.7], ...
                'ForegroundColor',[1,1,1]);
        else
            set(ui_btn_auto, 'BackgroundColor',[.16,.24,.35], ...
                'ForegroundColor',[.8,.9,1]);
        end
    end

    % ------ 回调函数 ------

    function on_slider_change(idx, src)
        v = get(src, 'Value');
        if idx == 1
            v = round(v);
            set(src, 'Value', v);
            param_num_agents = v;
        end
        update_slider_labels();
    end

    function toggle_pause()
        paused = ~paused;
    end

    function step_auction()
        run_auction_round();
    end

    function toggle_auto()
        auto_auction = ~auto_auction;
        auction_timer_acc = 0;
        update_auto_btn_color();
    end

    function do_reset()
        param_num_agents = round(get(ui_sliders(1),'Value'));
        reset_all();
        update_slider_labels();
    end

    function toggle_mechanism()
        if mechanism == 1, mechanism = 2; else, mechanism = 1; end
    end

    function on_key_press(~, evt)
        switch evt.Key
            case 'space',  toggle_pause();
            case 's',      step_auction();
            case 'a',      toggle_auto();
            case 'r',      do_reset();
            case 'm',      toggle_mechanism();
            case 'escape'
                running = false;
        end
    end

    function on_mouse_click(~, ~)
        % 获取点击在仿真区 axes 中的坐标
        cp = get(ax, 'CurrentPoint');
        mx = cp(1,1);  my = cp(1,2);
        if mx < 0 || mx > SIM_W || my < 0 || my > SIM_H
            return;
        end
        % 过滤：不在代理身上
        on_agent = false;
        for kk = 1:numel(agents)
            if norm([mx,my] - agents(kk).pos) < 20
                on_agent = true; break;
            end
        end
        if ~on_agent
            spawn_task(mx, my, 'urgent');
        end
    end

    function on_close(~, ~)
        running = false;
        delete(fig);
    end

end
