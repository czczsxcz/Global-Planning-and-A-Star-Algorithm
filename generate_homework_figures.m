clear; clc; close all;

env = build_warehouse_map();
out_dir = fullfile(fileparts(mfilename('fullpath')), 'figures');
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

trace_astar = astar_search_with_trace(env.grid, env.cost_map, env.start, env.goal, 1.0);
trace_dijk  = astar_search_with_trace(env.grid, env.cost_map, env.start, env.goal, 0.0);
trace_short = astar_search_with_trace(env.grid, ones(env.rows, env.cols), env.start, env.goal, 1.0);

%% 图 1：仓库地图与局部放大
fig1 = figure('Name', '图1 仓库地图', 'NumberTitle', 'off', 'Position', [80, 100, 1050, 460], 'Color', 'w');

subplot(1, 2, 1);
plot_simple_map(env, false(env.rows, env.cols), false(env.rows, env.cols));
hold on;
h1 = plot(env.start(2), env.start(1), 'go', 'MarkerSize', 8, 'MarkerFaceColor', 'g', 'DisplayName', '起点');
h2 = plot(env.goal(2), env.goal(1), 'rp', 'MarkerSize', 11, 'MarkerFaceColor', 'r', 'DisplayName', '终点');
plot([env.start(2), env.goal(2)], [env.start(1), env.goal(1)], 'k:', 'HandleVisibility', 'off');
rectangle('Position', [9.5, 10.5, 10, 9], 'EdgeColor', 'b', 'LineStyle', '--', 'LineWidth', 1.2);
title('仓库栅格地图 (30x30)');
legend([h1, h2], 'Location', 'northwest');

subplot(1, 2, 2);
plot_simple_map(env, false(env.rows, env.cols), false(env.rows, env.cols));
xlim([9.5, 19.5]);
ylim([10.5, 19.5]);
hold on;
for r = 11:19
    for c = 10:19
        if env.grid(r, c) == 1
            text(c, r, '货架', 'HorizontalAlignment', 'center', 'Color', 'w', 'FontSize', 7.5);
        elseif env.grid(r, c) == 2
            text(c, r, '围挡', 'HorizontalAlignment', 'center', 'Color', 'w', 'FontSize', 7.5);
        elseif env.slow_zone(r, c)
            text(c, r, '减速', 'HorizontalAlignment', 'center', 'Color', [0.5 0.3 0], 'FontSize', 7.5);
        end
    end
end
title('中间区域局部放大');
exportgraphics(fig1, fullfile(out_dir, 'fig1_warehouse_map.png'), 'Resolution', 200);

%% 图 2：规划流程图
fig2 = figure('Name', '图2 规划流程图', 'NumberTitle', 'off', 'Position', [120, 140, 920, 230], 'Color', 'w');
ax2 = axes('Position', [0.02, 0.05, 0.96, 0.90]);
axis(ax2, [0, 10, 0, 2.4]);
axis(ax2, 'off');
hold(ax2, 'on');

boxes = {
    0.4, 1.1, 1.8, 0.85, '地图与代价建模';
    2.8, 1.1, 1.9, 0.85, 'A*搜索扩展';
    5.3, 1.1, 1.9, 0.85, '防穿角与代价计算';
    7.8, 1.1, 1.8, 0.85, '路径回溯与画图'
};
for i = 1:size(boxes, 1)
    bx = boxes{i,1}; by = boxes{i,2}; bw = boxes{i,3}; bh = boxes{i,4};
    rectangle('Position', [bx, by, bw, bh], 'FaceColor', 'w', 'EdgeColor', 'k', 'LineWidth', 1.2);
    text(bx + bw/2, by + bh/2, boxes{i,5}, 'HorizontalAlignment', 'center', 'FontSize', 10);
end
quiver(2.2, 1.525, 0.58, 0, 0, 'k', 'LineWidth', 1.2, 'MaxHeadSize', 0.6);
quiver(4.7, 1.525, 0.58, 0, 0, 'k', 'LineWidth', 1.2, 'MaxHeadSize', 0.6);
quiver(7.2, 1.525, 0.58, 0, 0, 'k', 'LineWidth', 1.2, 'MaxHeadSize', 0.6);

plot([6.25, 6.25, 3.75], [1.1, 0.4, 0.4], 'k-', 'LineWidth', 1.1);
quiver(3.75, 0.4, 0, 0.68, 0, 'k', 'LineWidth', 1.1, 'MaxHeadSize', 0.4);
text(5.0, 0.58, '未到达终点则继续循环', 'HorizontalAlignment', 'center', 'FontSize', 9);
exportgraphics(fig2, fullfile(out_dir, 'fig2_workflow.png'), 'Resolution', 200);

%% 图 3：八邻域与防穿角示意图
fig3 = figure('Name', '图3 防穿角示意', 'NumberTitle', 'off', 'Position', [120, 100, 900, 410], 'Color', 'w');

subplot(1, 2, 1);
draw_3x3_simple(zeros(3,3));
hold on;
dirs_plot = [-1 0; 1 0; 0 -1; 0 1; -1 -1; -1 1; 1 -1; 1 1];
for k = 1:8
    quiver(2, 2, dirs_plot(k,2)*0.7, dirs_plot(k,1)*0.7, 0, 'b', 'LineWidth', 1.5, 'MaxHeadSize', 0.45);
end
plot(2, 2, 'bo', 'MarkerSize', 14, 'MarkerFaceColor', 'b');
title('八邻域移动方向');

subplot(1, 2, 2);
obs3 = zeros(3,3);
obs3(3, 2) = 1;
obs3(2, 3) = 1;
draw_3x3_simple(obs3);
hold on;
text(2, 3, '障碍', 'HorizontalAlignment', 'center', 'Color', 'w', 'FontSize', 10);
text(3, 2, '障碍', 'HorizontalAlignment', 'center', 'Color', 'w', 'FontSize', 10);
valid_dirs = [0 -1; -1 0; -1 -1];
for k = 1:size(valid_dirs,1)
    quiver(2, 2, valid_dirs(k,2)*0.7, valid_dirs(k,1)*0.7, 0, 'b', 'LineWidth', 1.5, 'MaxHeadSize', 0.45);
end
blocked_dirs = [1 1; 1 -1; -1 1];
for k = 1:size(blocked_dirs,1)
    plot([2, 2 + blocked_dirs(k,2)*0.7], [2, 2 + blocked_dirs(k,1)*0.7], 'r--', 'LineWidth', 1.5);
    plot(2 + blocked_dirs(k,2)*0.75, 2 + blocked_dirs(k,1)*0.75, 'rx', 'MarkerSize', 9, 'LineWidth', 1.8);
end
plot(2, 2, 'bo', 'MarkerSize', 14, 'MarkerFaceColor', 'b');
title('防穿角限制（红虚线禁止斜穿）');
exportgraphics(fig3, fullfile(out_dir, 'fig3_corner_constraint.png'), 'Resolution', 200);

%% 图 4：A* 搜索过程三阶段
fig4 = figure('Name', '图4 搜索过程', 'NumberTitle', 'off', 'Position', [60, 100, 1280, 420], 'Color', 'w');
n_steps = trace_astar.expanded_count;
snap_steps = [round(n_steps * 0.25), round(n_steps * 0.65), n_steps];
snap_titles = {'搜索前期', '搜索中期', '搜索完成'};

for idx = 1:3
    subplot(1, 3, idx);
    s = snap_steps(idx);
    plot_simple_map(env, trace_astar.closed_hist{s}, trace_astar.open_hist{s});
    hold on;
    cur_chain = trace_back_chain(trace_astar.parent_hist{s}, env.rows, env.cols, env.start, trace_astar.curr_hist(s));
    if idx < 3
        plot(cur_chain(:,2), cur_chain(:,1), 'b-', 'LineWidth', 1.8);
        [cr, cc] = ind2sub([env.rows, env.cols], trace_astar.curr_hist(s));
        plot(cc, cr, 'rs', 'MarkerSize', 6, 'MarkerFaceColor', 'r');
    else
        plot(trace_astar.path(:,2), trace_astar.path(:,1), 'r-', 'LineWidth', 2.2);
    end
    plot(env.start(2), env.start(1), 'go', 'MarkerSize', 7, 'MarkerFaceColor', 'g');
    plot(env.goal(2), env.goal(1), 'rp', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
    title(snap_titles{idx});
end
exportgraphics(fig4, fullfile(out_dir, 'fig4_search_stages.png'), 'Resolution', 200);

%% 图 5：搜索过程变化曲线
fig5 = figure('Name', '图5 搜索过程曲线', 'NumberTitle', 'off', 'Position', [100, 90, 920, 480], 'Color', 'w');

subplot(2, 1, 1);
plot(1:trace_dijk.expanded_count, trace_dijk.dist_to_goal, 'm--', 'LineWidth', 1.2, 'DisplayName', 'Dijkstra');
hold on;
plot(1:trace_astar.expanded_count, trace_astar.dist_to_goal, 'b-', 'LineWidth', 1.5, 'DisplayName', 'A*');
grid on;
ylabel('距终点距离 (m)');
title('当前节点到终点的距离变化');
legend('Location', 'northeast');

subplot(2, 1, 2);
plot(1:trace_dijk.expanded_count, trace_dijk.open_size, 'm--', 'LineWidth', 1.2, 'DisplayName', 'Dijkstra');
hold on;
plot(1:trace_astar.expanded_count, trace_astar.open_size, 'b-', 'LineWidth', 1.5, 'DisplayName', 'A*');
grid on;
xlabel('扩展步数');
ylabel('OpenList节点数');
title('OpenList 队列大小变化');
legend('Location', 'northeast');
exportgraphics(fig5, fullfile(out_dir, 'fig5_search_curves.png'), 'Resolution', 200);

%% 图 6：全局规划结果对比
fig6 = figure('Name', '图6 结果对比', 'NumberTitle', 'off', 'Position', [80, 90, 1100, 480], 'Color', 'w');

subplot(1, 2, 1);
plot_simple_map(env, trace_astar.closed_mask, false(env.rows, env.cols));
hold on;
h_sh = plot(trace_short.path(:,2), trace_short.path(:,1), 'b--', 'LineWidth', 1.8, 'DisplayName', '仅最短距离A*');
h_op = plot(trace_astar.path(:,2), trace_astar.path(:,1), 'r-',  'LineWidth', 2.2, 'DisplayName', '代价感知A*');
plot(env.start(2), env.start(1), 'go', 'MarkerSize', 8, 'MarkerFaceColor', 'g', 'HandleVisibility', 'off');
plot(env.goal(2), env.goal(1), 'rp', 'MarkerSize', 10, 'MarkerFaceColor', 'r', 'HandleVisibility', 'off');
title('A* 路径与搜索范围');
legend([h_op, h_sh], 'Location', 'northwest');

subplot(1, 2, 2);
plot_simple_map(env, trace_dijk.closed_mask, false(env.rows, env.cols));
hold on;
h_dj = plot(trace_dijk.path(:,2), trace_dijk.path(:,1), 'm-', 'LineWidth', 2.2, 'DisplayName', 'Dijkstra路径');
plot(env.start(2), env.start(1), 'go', 'MarkerSize', 8, 'MarkerFaceColor', 'g', 'HandleVisibility', 'off');
plot(env.goal(2), env.goal(1), 'rp', 'MarkerSize', 10, 'MarkerFaceColor', 'r', 'HandleVisibility', 'off');
title('Dijkstra 路径与搜索范围');
legend(h_dj, 'Location', 'northwest');
exportgraphics(fig6, fullfile(out_dir, 'fig6_result_comparison.png'), 'Resolution', 200);

%% 图 7：中段绕行局部放大对比
fig7 = figure('Name', '图7 中段绕行对比', 'NumberTitle', 'off', 'Position', [140, 100, 760, 480], 'Color', 'w');
plot_simple_map(env, false(env.rows, env.cols), false(env.rows, env.cols));
xlim([6.5, 29.5]);
ylim([3.5, 23.5]);
hold on;
h_sh2 = plot(trace_short.path(:,2), trace_short.path(:,1), 'b--', 'LineWidth', 2.0, 'DisplayName', '仅最短距离A*');
h_op2 = plot(trace_astar.path(:,2), trace_astar.path(:,1), 'r-',  'LineWidth', 2.4, 'DisplayName', '代价感知A*');
text(9.0, 13.0, '减速区', 'HorizontalAlignment', 'center', 'FontSize', 9, 'Color', [0.5 0.3 0]);
text(16.5, 18.0, '减速区', 'HorizontalAlignment', 'center', 'FontSize', 9, 'Color', [0.5 0.3 0]);
text(15.0, 13.0, '围挡', 'HorizontalAlignment', 'center', 'FontSize', 9, 'Color', 'w');
title('中段绕行对比（局部放大）');
legend([h_op2, h_sh2], 'Location', 'southeast');
exportgraphics(fig7, fullfile(out_dir, 'fig7_detour_closeup.png'), 'Resolution', 200);

fprintf('>> 7 张图已全部生成并保存在: %s\n', out_dir);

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

function plot_simple_map(env, closed_mask, open_mask)
rgb = ones(env.rows, env.cols, 3);

[cr, cc] = find(closed_mask & env.grid == 0);
for k = 1:numel(cr), rgb(cr(k), cc(k), :) = [0.82, 0.92, 1.00]; end

[sr, sc] = find(env.slow_zone);
for k = 1:numel(sr)
    if closed_mask(sr(k), sc(k))
        rgb(sr(k), sc(k), :) = [0.95, 0.90, 0.55];
    else
        rgb(sr(k), sc(k), :) = [1.00, 0.96, 0.65];
    end
end

[opr, opc] = find(open_mask & env.grid == 0);
for k = 1:numel(opr), rgb(opr(k), opc(k), :) = [1.00, 0.80, 0.50]; end

[or, oc] = find(env.grid == 1);
for k = 1:numel(or), rgb(or(k), oc(k), :) = [0.25, 0.25, 0.25]; end

[tr, tc] = find(env.grid == 2);
for k = 1:numel(tr), rgb(tr(k), tc(k), :) = [0.85, 0.33, 0.10]; end

image(1:env.cols, 1:env.rows, rgb);
set(gca, 'YDir', 'normal');
axis equal tight;
xlim([0.5, env.cols + 0.5]);
ylim([0.5, env.rows + 0.5]);
hold on;
for x = 0.5:1:(env.cols + 0.5)
    plot([x, x], [0.5, env.rows + 0.5], 'Color', [0.85, 0.85, 0.85], 'LineWidth', 0.4, 'HandleVisibility', 'off');
end
for y = 0.5:1:(env.rows + 0.5)
    plot([0.5, env.cols + 0.5], [y, y], 'Color', [0.85, 0.85, 0.85], 'LineWidth', 0.4, 'HandleVisibility', 'off');
end
xlabel('X (m)');
ylabel('Y (m)');
box on;
end

function draw_3x3_simple(obs3)
rgb = ones(3, 3, 3);
for r = 1:3
    for c = 1:3
        if obs3(r, c) > 0
            rgb(r, c, :) = [0.25, 0.25, 0.25];
        else
            rgb(r, c, :) = [1.0, 1.0, 1.0];
        end
    end
end
image(1:3, 1:3, rgb);
set(gca, 'YDir', 'normal');
axis equal tight;
xlim([0.5, 3.5]); ylim([0.5, 3.5]);
hold on;
for x = 0.5:1:3.5
    plot([x, x], [0.5, 3.5], 'k-', 'LineWidth', 0.8);
    plot([0.5, 3.5], [x, x], 'k-', 'LineWidth', 0.8);
end
set(gca, 'XTick', [], 'YTick', []);
box on;
end
