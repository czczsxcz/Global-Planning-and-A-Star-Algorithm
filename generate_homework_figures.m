%% 生成作业所需的全部过程与结果高清插图（统一清爽学术风格）
% 依赖同目录下的 build_warehouse_map.m 和 astar_search.m
clear; clc; close all;

env = build_warehouse_map();
out_dir = fullfile(fileparts(mfilename('fullpath')), 'figures');
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

font_name = 'Microsoft YaHei';

% 运行带过程记录的 A* (代价感知)、Dijkstra (h=0) 与 仅最短距离 A*
trace_astar = astar_search_with_trace(env.grid, env.cost_map, env.start, env.goal, 1.0);
trace_dijk  = astar_search_with_trace(env.grid, env.cost_map, env.start, env.goal, 0.0);
trace_short = astar_search_with_trace(env.grid, ones(env.rows, env.cols), env.start, env.goal, 1.0);

%% 图 1：智能仓储栅格地图布置与局部栅格代价示意
fig1 = figure('Position', [80, 80, 1200, 520], 'Color', 'w', 'Visible', 'off');

% 左图：完整 30x30 仓库环境
subplot(1, 2, 1);
plot_base_map(env, false(env.rows, env.cols), false(env.rows, env.cols), font_name);
hold on;
h_s = plot(env.start(2), env.start(1), 'o', 'MarkerSize', 10, 'MarkerFaceColor', [0.15, 0.45, 0.78], ...
    'MarkerEdgeColor', 'w', 'LineWidth', 1.2, 'DisplayName', '起点（装货/充电区）');
h_g = plot(env.goal(2), env.goal(1), 'p', 'MarkerSize', 13, 'MarkerFaceColor', [0.85, 0.33, 0.10], ...
    'MarkerEdgeColor', 'k', 'LineWidth', 0.9, 'DisplayName', '终点（分拣/出库口）');
% 虚线连线表示直线参考方向
plot([env.start(2), env.goal(2)], [env.start(1), env.goal(1)], ':', 'Color', [0.45, 0.45, 0.45], 'LineWidth', 1.3, 'HandleVisibility', 'off');
% 用虚线框标出右图局部放大区域
rectangle('Position', [9.5, 10.5, 10, 9], 'EdgeColor', [0.15, 0.45, 0.78], 'LineStyle', '--', 'LineWidth', 1.5);
text(10.0, 20.3, '局部放大区', 'FontName', font_name, 'FontSize', 9, 'Color', [0.15, 0.45, 0.78], 'FontWeight', 'bold');
title('(a) 30×30 智能仓储全局栅格地图', 'FontName', font_name, 'FontSize', 12, 'FontWeight', 'bold');
legend([h_s, h_g], 'Location', 'southoutside', 'NumColumns', 2, 'FontName', font_name, 'FontSize', 9.5);

% 右图：局部栅格与通行代价权重放大示意
subplot(1, 2, 2);
plot_base_map(env, false(env.rows, env.cols), false(env.rows, env.cols), font_name);
xlim([9.5, 19.5]);
ylim([10.5, 19.5]);
hold on;
for r = 11:19
    for c = 10:19
        if env.grid(r, c) == 1
            text(c, r, '货架', 'HorizontalAlignment', 'center', 'Color', 'w', 'FontName', font_name, 'FontSize', 7.5);
        elseif env.grid(r, c) == 2
            text(c, r, '围挡', 'HorizontalAlignment', 'center', 'Color', 'w', 'FontName', font_name, 'FontSize', 7.5);
        elseif env.slow_zone(r, c)
            text(c, r, '高代价', 'HorizontalAlignment', 'center', 'Color', [0.55, 0.35, 0.05], 'FontName', font_name, 'FontSize', 7.5);
        else
            text(c, r, '普通', 'HorizontalAlignment', 'center', 'Color', [0.45, 0.50, 0.55], 'FontName', font_name, 'FontSize', 7.0);
        end
    end
end
title('(b) 局部栅格属性与通行代价示意', 'FontName', font_name, 'FontSize', 12, 'FontWeight', 'bold');
% 添加色块图例说明
hold on;
p1 = patch(NaN, NaN, [0.24, 0.29, 0.36], 'DisplayName', '静态货架');
p2 = patch(NaN, NaN, [0.80, 0.38, 0.24], 'DisplayName', '维修围挡');
p3 = patch(NaN, NaN, [0.99, 0.92, 0.68], 'DisplayName', '人机减速区');
p4 = patch(NaN, NaN, [1.00, 1.00, 1.00], 'EdgeColor', [0.7 0.7 0.7], 'DisplayName', '普通通道');
legend([p1, p2, p3, p4], 'Location', 'southoutside', 'NumColumns', 4, 'FontName', font_name, 'FontSize', 9.0);

exportgraphics(fig1, fullfile(out_dir, 'fig1_warehouse_map.png'), 'Resolution', 220);

%% 图 2：八邻域扩展与防穿角约束示意图
fig2 = figure('Position', [80, 80, 1150, 480], 'Color', 'w', 'Visible', 'off');

% (a) 自由区域八邻域移动方向
subplot(1, 2, 1);
draw_3x3_grid(zeros(3,3), font_name);
hold on;
dirs_plot = [-1 0; 1 0; 0 -1; 0 1; -1 -1; -1 1; 1 -1; 1 1];
for k = 1:8
    quiver(2, 2, dirs_plot(k,2)*0.72, dirs_plot(k,1)*0.72, 0, ...
        'Color', [0.15, 0.48, 0.78], 'LineWidth', 2.0, 'MaxHeadSize', 0.45);
end
plot(2, 2, 'o', 'MarkerSize', 16, 'MarkerFaceColor', [0.15, 0.48, 0.78], 'MarkerEdgeColor', 'w', 'LineWidth', 1.5);
text(2, 2, '车', 'HorizontalAlignment', 'center', 'Color', 'w', 'FontName', font_name, 'FontSize', 10, 'FontWeight', 'bold');
title('(a) 自由空间的八邻域候选移动方向', 'FontName', font_name, 'FontSize', 11.5, 'FontWeight', 'bold');

% (b) 障碍物拐角处的防穿角判断
subplot(1, 2, 2);
obs3 = zeros(3,3);
obs3(3, 2) = 1; % 上方障碍
obs3(2, 3) = 1; % 右方障碍
draw_3x3_grid(obs3, font_name);
hold on;
text(2, 3, '障碍物', 'HorizontalAlignment', 'center', 'Color', 'w', 'FontName', font_name, 'FontSize', 9.5, 'FontWeight', 'bold');
text(3, 2, '障碍物', 'HorizontalAlignment', 'center', 'Color', 'w', 'FontName', font_name, 'FontSize', 9.5, 'FontWeight', 'bold');

% 可行方向（蓝实线）
valid_dirs = [0 -1; -1 0; -1 -1];
for k = 1:size(valid_dirs,1)
    quiver(2, 2, valid_dirs(k,2)*0.72, valid_dirs(k,1)*0.72, 0, ...
        'Color', [0.15, 0.48, 0.78], 'LineWidth', 2.0, 'MaxHeadSize', 0.45);
end
% 被防穿角禁止的斜穿方向（红虚线 + 叉号）
blocked_dirs = [1 1; 1 -1; -1 1];
for k = 1:size(blocked_dirs,1)
    plot([2, 2 + blocked_dirs(k,2)*0.75], [2, 2 + blocked_dirs(k,1)*0.75], '--', ...
        'Color', [0.85, 0.22, 0.18], 'LineWidth', 2.0);
    plot(2 + blocked_dirs(k,2)*0.78, 2 + blocked_dirs(k,1)*0.78, 'x', ...
        'Color', [0.85, 0.22, 0.18], 'MarkerSize', 11, 'LineWidth', 2.2);
end
plot(2, 2, 'o', 'MarkerSize', 16, 'MarkerFaceColor', [0.15, 0.48, 0.78], 'MarkerEdgeColor', 'w', 'LineWidth', 1.5);
text(2, 2, '车', 'HorizontalAlignment', 'center', 'Color', 'w', 'FontName', font_name, 'FontSize', 10, 'FontWeight', 'bold');
title('(b) 障碍拐角处的防穿角判定（红虚线禁止斜穿）', 'FontName', font_name, 'FontSize', 11.5, 'FontWeight', 'bold');

exportgraphics(fig2, fullfile(out_dir, 'fig2_corner_constraint.png'), 'Resolution', 220);

%% 图 3：A* 搜索过程的三个阶段快照（前期 / 中期绕行 / 到达终点）
fig3 = figure('Position', [60, 80, 1400, 480], 'Color', 'w', 'Visible', 'off');
n_steps = trace_astar.expanded_count;
snap_steps = [round(n_steps * 0.25), round(n_steps * 0.65), n_steps];
snap_titles = {'(a) 搜索前期：向中右侧通道推进', '(b) 搜索中期：绕开围挡与减速区', '(c) 搜索完成：抵达终点并回溯路径'};

for idx = 1:3
    subplot(1, 3, idx);
    s = snap_steps(idx);
    plot_base_map(env, trace_astar.closed_hist{s}, trace_astar.open_hist{s}, font_name);
    hold on;
    % 当前已找到的局部最优回溯链
    cur_chain = trace_back_chain(trace_astar.parent_hist{s}, env.rows, env.cols, env.start, trace_astar.curr_hist(s));
    if idx < 3
        plot(cur_chain(:,2), cur_chain(:,1), '-', 'Color', [0.15, 0.48, 0.78], 'LineWidth', 2.2);
        [cr, cc] = ind2sub([env.rows, env.cols], trace_astar.curr_hist(s));
        plot(cc, cr, 's', 'MarkerSize', 8, 'MarkerFaceColor', [0.92, 0.45, 0.10], 'MarkerEdgeColor', 'k');
    else
        plot(trace_astar.path(:,2), trace_astar.path(:,1), '-', 'Color', [0.85, 0.16, 0.16], 'LineWidth', 2.6);
    end
    plot(env.start(2), env.start(1), 'o', 'MarkerSize', 8, 'MarkerFaceColor', [0.12, 0.65, 0.28], 'MarkerEdgeColor', 'w');
    plot(env.goal(2), env.goal(1), 'p', 'MarkerSize', 11, 'MarkerFaceColor', [0.95, 0.68, 0.05], 'MarkerEdgeColor', 'k');
    title(snap_titles{idx}, 'FontName', font_name, 'FontSize', 11, 'FontWeight', 'bold');
end

exportgraphics(fig3, fullfile(out_dir, 'fig3_search_stages.png'), 'Resolution', 220);

%% 图 4：A* 与 Dijkstra 搜索过程演化对比曲线
fig4 = figure('Position', [80, 80, 1050, 520], 'Color', 'w', 'Visible', 'off');

subplot(2, 1, 1);
plot(1:trace_dijk.expanded_count, trace_dijk.dist_to_goal, '--', 'Color', [0.55, 0.22, 0.70], 'LineWidth', 1.6, 'DisplayName', 'Dijkstra 算法');
hold on;
plot(1:trace_astar.expanded_count, trace_astar.dist_to_goal, '-', 'Color', [0.15, 0.48, 0.78], 'LineWidth', 2.0, 'DisplayName', 'A* 算法（代价感知）');
% 标出图3对应的三个阶段虚线
for idx = 1:3
    xline(snap_steps(idx), ':', 'Color', [0.6, 0.6, 0.6], 'LineWidth', 1.1, 'HandleVisibility', 'off');
end
grid on;
ylabel('当前节点距终点距离 (m)', 'FontName', font_name, 'FontSize', 10);
title('搜索过程中当前扩展节点逼近终点的变化趋势', 'FontName', font_name, 'FontSize', 11.5, 'FontWeight', 'bold');
legend('Location', 'northeast', 'FontName', font_name, 'FontSize', 9.5);
set(gca, 'FontName', font_name, 'FontSize', 9.5);

subplot(2, 1, 2);
plot(1:trace_dijk.expanded_count, trace_dijk.open_size, '--', 'Color', [0.55, 0.22, 0.70], 'LineWidth', 1.6, 'DisplayName', 'Dijkstra 待探索队列规模');
hold on;
plot(1:trace_astar.expanded_count, trace_astar.open_size, '-', 'Color', [0.15, 0.48, 0.78], 'LineWidth', 2.0, 'DisplayName', 'A* 待探索队列规模');
for idx = 1:3
    xline(snap_steps(idx), ':', 'Color', [0.6, 0.6, 0.6], 'LineWidth', 1.1, 'HandleVisibility', 'off');
end
grid on;
xlabel('节点扩展步数', 'FontName', font_name, 'FontSize', 10);
ylabel('Open List 节点数', 'FontName', font_name, 'FontSize', 10);
title('待探索队列（Open List）规模随搜索步数的变化', 'FontName', font_name, 'FontSize', 11.5, 'FontWeight', 'bold');
legend('Location', 'northeast', 'FontName', font_name, 'FontSize', 9.5);
set(gca, 'FontName', font_name, 'FontSize', 9.5);

exportgraphics(fig4, fullfile(out_dir, 'fig4_search_curves.png'), 'Resolution', 220);

%% 图 5：最终规划路径与搜索空间全局对比（A* vs 仅最短距离 vs Dijkstra）
fig5 = figure('Position', [80, 80, 1280, 560], 'Color', 'w', 'Visible', 'off');

subplot(1, 2, 1);
plot_base_map(env, trace_astar.closed_mask, false(env.rows, env.cols), font_name);
hold on;
h_sh = plot(trace_short.path(:,2), trace_short.path(:,1), '--', 'Color', [0.15, 0.48, 0.78], 'LineWidth', 2.0, 'DisplayName', '仅最短几何距离 A*');
h_op = plot(trace_astar.path(:,2), trace_astar.path(:,1), '-',  'Color', [0.86, 0.18, 0.16], 'LineWidth', 2.6, 'DisplayName', '代价感知 A*（本文方案）');
h_st = plot(env.start(2), env.start(1), 'o', 'MarkerSize', 9, 'MarkerFaceColor', [0.12, 0.65, 0.28], 'MarkerEdgeColor', 'w', 'DisplayName', '起点');
h_gl = plot(env.goal(2), env.goal(1), 'p', 'MarkerSize', 12, 'MarkerFaceColor', [0.95, 0.68, 0.05], 'MarkerEdgeColor', 'k', 'DisplayName', '终点');
title('(a) A* 算法规划路线与搜索区域', 'FontName', font_name, 'FontSize', 12, 'FontWeight', 'bold');
legend([h_op, h_sh, h_st, h_gl], 'Location', 'southoutside', 'NumColumns', 2, 'FontName', font_name, 'FontSize', 9.5);

subplot(1, 2, 2);
plot_base_map(env, trace_dijk.closed_mask, false(env.rows, env.cols), font_name);
hold on;
h_dj = plot(trace_dijk.path(:,2), trace_dijk.path(:,1), '-', 'Color', [0.55, 0.18, 0.72], 'LineWidth', 2.5, 'DisplayName', 'Dijkstra 最优路线');
h_st2 = plot(env.start(2), env.start(1), 'o', 'MarkerSize', 9, 'MarkerFaceColor', [0.12, 0.65, 0.28], 'MarkerEdgeColor', 'w', 'DisplayName', '起点');
h_gl2 = plot(env.goal(2), env.goal(1), 'p', 'MarkerSize', 12, 'MarkerFaceColor', [0.95, 0.68, 0.05], 'MarkerEdgeColor', 'k', 'DisplayName', '终点');
title('(b) Dijkstra 算法搜索区域对比', 'FontName', font_name, 'FontSize', 12, 'FontWeight', 'bold');
legend([h_dj, h_st2, h_gl2], 'Location', 'southoutside', 'NumColumns', 3, 'FontName', font_name, 'FontSize', 9.5);

exportgraphics(fig5, fullfile(out_dir, 'fig5_result_comparison.png'), 'Resolution', 220);

%% 图 6：绕行减速区与防穿角效果的局部放大剖析图
fig6 = figure('Position', [80, 80, 1050, 480], 'Color', 'w', 'Visible', 'off');
plot_base_map(env, false(env.rows, env.cols), false(env.rows, env.cols), font_name);
xlim([6.5, 29.5]);
ylim([3.5, 23.5]);
hold on;
h_sh2 = plot(trace_short.path(:,2), trace_short.path(:,1), '--', 'Color', [0.15, 0.48, 0.78], 'LineWidth', 2.4, 'DisplayName', '忽略减速区的几何最短路线（穿过两片减速区）');
h_op2 = plot(trace_astar.path(:,2), trace_astar.path(:,1), '-',  'Color', [0.86, 0.18, 0.16], 'LineWidth', 2.8, 'DisplayName', '代价感知 A* 实际绕行路线（全程走畅通通道）');

% 在关键节点画箭头标注行进方向与防穿角位置
text(10.5, 13.0, '人机减速区①', 'HorizontalAlignment', 'center', 'FontName', font_name, 'FontSize', 9.5, 'Color', [0.55, 0.35, 0.05], 'FontWeight', 'bold');
text(16.5, 18.0, '人机减速区②', 'HorizontalAlignment', 'center', 'FontName', font_name, 'FontSize', 9.5, 'Color', [0.55, 0.35, 0.05], 'FontWeight', 'bold');
text(15.0, 13.0, '维修围挡', 'HorizontalAlignment', 'center', 'FontName', font_name, 'FontSize', 9, 'Color', 'w', 'FontWeight', 'bold');
text(21.5, 18.0, '围挡', 'HorizontalAlignment', 'center', 'FontName', font_name, 'FontSize', 8.5, 'Color', 'w', 'FontWeight', 'bold');

% 圈出两处典型的防穿角拐弯位置
rectangle('Position', [20.5, 4.5, 3, 3], 'Curvature', [1 1], 'EdgeColor', [0.12, 0.60, 0.25], 'LineWidth', 1.8, 'LineStyle', '-');
text(24.2, 5.5, '拐角处先直行再转向\n（防穿角生效）', 'FontName', font_name, 'FontSize', 9, 'Color', [0.10, 0.50, 0.20], 'FontWeight', 'bold');

title('中段绕行减速区与货架拐角防穿角局部对比剖析', 'FontName', font_name, 'FontSize', 12, 'FontWeight', 'bold');
legend([h_op2, h_sh2], 'Location', 'southoutside', 'NumColumns', 1, 'FontName', font_name, 'FontSize', 9.5);

exportgraphics(fig6, fullfile(out_dir, 'fig6_detour_closeup.png'), 'Resolution', 220);

fprintf('All 6 figures generated successfully in: %s\n', out_dir);

%% ==================== 辅助函数 ====================
function res = astar_search_with_trace(obstacle_grid, cost_map, start_pos, goal_pos, heuristic_weight)
[rows, cols] = size(obstacle_grid);
num_nodes = rows * cols;
start_idx = sub2ind([rows, cols], start_pos(1), start_pos(2));
goal_idx  = sub2ind([rows, cols], goal_pos(1), goal_pos(2));

dirs = [-1 0 1; 1 0 1; 0 -1 1; 0 1 1; -1 -1 sqrt(2); -1 1 sqrt(2); 1 -1 sqrt(2); 1 1 sqrt(2)];

g_score   = inf(num_nodes, 1);
f_score   = inf(num_nodes, 1);
parent    = zeros(num_nodes, 1);
in_open   = false(num_nodes, 1);
in_closed = false(num_nodes, 1);

g_score(start_idx) = 0;
f_score(start_idx) = heuristic_weight * octile_h(start_pos(1), start_pos(2), goal_pos(1), goal_pos(2));
in_open(start_idx) = true;

expanded = 0;
closed_hist  = {};
open_hist    = {};
parent_hist  = {};
curr_hist    = [];
dist_to_goal = [];
open_size    = [];

while any(in_open)
    open_indices = find(in_open);
    f_vals = f_score(open_indices);
    min_f = min(f_vals);
    candidates = open_indices(abs(f_vals - min_f) < 1e-12);
    if numel(candidates) > 1
        [~, best_k] = max(g_score(candidates));
        curr_idx = candidates(best_k);
    else
        curr_idx = candidates(1);
    end

    in_open(curr_idx) = false;
    in_closed(curr_idx) = true;
    expanded = expanded + 1;

    [cr, cc] = ind2sub([rows, cols], curr_idx);
    dist_to_goal(expanded) = hypot(cr - goal_pos(1), cc - goal_pos(2)); %#ok<AGROW>
    open_size(expanded)    = sum(in_open); %#ok<AGROW>
    curr_hist(expanded)    = curr_idx; %#ok<AGROW>
    closed_hist{expanded}  = reshape(in_closed, rows, cols); %#ok<AGROW>
    open_hist{expanded}    = reshape(in_open, rows, cols); %#ok<AGROW>
    parent_hist{expanded}  = parent; %#ok<AGROW>

    if curr_idx == goal_idx
        break;
    end

    for k = 1:8
        dr = dirs(k,1); dc = dirs(k,2); step_len = dirs(k,3);
        nr = cr + dr;   nc = cc + dc;
        if nr < 1 || nr > rows || nc < 1 || nc > cols || obstacle_grid(nr, nc) > 0
            continue;
        end
        if dr ~= 0 && dc ~= 0
            if obstacle_grid(cr + dr, cc) > 0 || obstacle_grid(cr, cc + dc) > 0
                continue;
            end
        end
        next_idx = sub2ind([rows, cols], nr, nc);
        if in_closed(next_idx)
            continue;
        end
        edge_w = 0.5 * (cost_map(cr, cc) + cost_map(nr, nc));
        tentative_g = g_score(curr_idx) + step_len * edge_w;
        if tentative_g < g_score(next_idx)
            parent(next_idx)  = curr_idx;
            g_score(next_idx) = tentative_g;
            f_score(next_idx) = tentative_g + heuristic_weight * octile_h(nr, nc, goal_pos(1), goal_pos(2));
            in_open(next_idx) = true;
        end
    end
end

path = trace_back_chain(parent, rows, cols, start_pos, goal_idx);

res.path           = path;
res.expanded_count = expanded;
res.closed_mask    = reshape(in_closed, rows, cols);
res.closed_hist    = closed_hist;
res.open_hist      = open_hist;
res.parent_hist    = parent_hist;
res.curr_hist      = curr_hist;
res.dist_to_goal   = dist_to_goal;
res.open_size      = open_size;
end

function chain = trace_back_chain(parent, rows, cols, start_pos, target_idx)
start_idx = sub2ind([rows, cols], start_pos(1), start_pos(2));
idx_list = target_idx;
curr = target_idx;
guard = 0;
while curr ~= start_idx && curr ~= 0 && guard < rows*cols
    curr = parent(curr);
    if curr == 0, break; end
    idx_list(end+1) = curr; %#ok<AGROW>
    guard = guard + 1;
end
idx_list = fliplr(idx_list);
[pr, pc] = ind2sub([rows, cols], idx_list(:));
chain = [pr, pc];
end

function h = octile_h(r1, c1, r2, c2)
dx = abs(r1 - r2); dy = abs(c1 - c2);
h = (dx + dy) + (sqrt(2) - 2) * min(dx, dy);
end

function plot_base_map(env, closed_mask, open_mask, font_name)
rgb = ones(env.rows, env.cols, 3);

% Closed List（浅蓝）
[cr, cc] = find(closed_mask & env.grid == 0);
for k = 1:numel(cr)
    rgb(cr(k), cc(k), :) = [0.82, 0.91, 0.98];
end

% 人机减速区（柔和浅黄）
[sr, sc] = find(env.slow_zone);
for k = 1:numel(sr)
    if closed_mask(sr(k), sc(k))
        rgb(sr(k), sc(k), :) = [0.94, 0.87, 0.62];
    else
        rgb(sr(k), sc(k), :) = [0.99, 0.93, 0.72];
    end
end

% Open List（待探索波前，浅橙）
[opr, opc] = find(open_mask & env.grid == 0);
for k = 1:numel(opr)
    rgb(opr(k), opc(k), :) = [0.98, 0.76, 0.52];
end

% 静态货架（深灰蓝）
[or, oc] = find(env.grid == 1);
for k = 1:numel(or)
    rgb(or(k), oc(k), :) = [0.24, 0.29, 0.36];
end

% 临时维修围挡（砖橙红）
[tr, tc] = find(env.grid == 2);
for k = 1:numel(tr)
    rgb(tr(k), tc(k), :) = [0.80, 0.38, 0.24];
end

image(1:env.cols, 1:env.rows, rgb);
set(gca, 'YDir', 'normal');
axis equal tight;
xlim([0.5, env.cols + 0.5]);
ylim([0.5, env.rows + 0.5]);
hold on;
for x = 0.5:1:(env.cols + 0.5)
    plot([x, x], [0.5, env.rows + 0.5], 'Color', [0.88, 0.88, 0.88], 'LineWidth', 0.4, 'HandleVisibility', 'off');
end
for y = 0.5:1:(env.rows + 0.5)
    plot([0.5, env.cols + 0.5], [y, y], 'Color', [0.88, 0.88, 0.88], 'LineWidth', 0.4, 'HandleVisibility', 'off');
end
xlabel('X (m)', 'FontName', font_name, 'FontSize', 9.5);
ylabel('Y (m)', 'FontName', font_name, 'FontSize', 9.5);
set(gca, 'FontName', font_name, 'FontSize', 9, 'Box', 'on', 'LineWidth', 0.9);
end

function draw_3x3_grid(obs3, font_name)
rgb = ones(3, 3, 3);
for r = 1:3
    for c = 1:3
        if obs3(r, c) > 0
            rgb(r, c, :) = [0.24, 0.29, 0.36];
        else
            rgb(r, c, :) = [0.96, 0.98, 1.00];
        end
    end
end
image(1:3, 1:3, rgb);
set(gca, 'YDir', 'normal');
axis equal tight;
xlim([0.5, 3.5]); ylim([0.5, 3.5]);
hold on;
for x = 0.5:1:3.5
    plot([x, x], [0.5, 3.5], 'Color', [0.72, 0.76, 0.80], 'LineWidth', 1.0);
    plot([0.5, 3.5], [x, x], 'Color', [0.72, 0.76, 0.80], 'LineWidth', 1.0);
end
set(gca, 'XTick', [], 'YTick', [], 'FontName', font_name, 'Box', 'on', 'LineWidth', 1.0);
end
