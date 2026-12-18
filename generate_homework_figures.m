%% 生成作业所需的全部 7 张过程与结果高清插图（运行后自动弹出全部图窗）
% 依赖同目录下的 build_warehouse_map.m
% 生成文件与作业图号一一对应：
%   figures/fig1_warehouse_map.png    -> 图 1：仓库全局栅格地图与局部代价示意
%   figures/fig2_workflow.png         -> 图 2：全局路径规划模块流程示意图
%   figures/fig3_corner_constraint.png-> 图 3：八邻域扩展与防穿角判断示意图
%   figures/fig4_search_stages.png    -> 图 4：A* 搜索过程三阶段快照
%   figures/fig5_search_curves.png    -> 图 5：A* 与 Dijkstra 搜索演化对比曲线
%   figures/fig6_result_comparison.png-> 图 6：三种方案全局路线与搜索空间对比
%   figures/fig7_detour_closeup.png   -> 图 7：中段绕行减速区与防穿角局部剖析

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
fig1 = figure('Name', '图 1：智能仓储全局栅格地图与局部代价示意', 'NumberTitle', 'off', ...
    'Position', [60, 80, 1180, 520], 'Color', 'w', 'Visible', 'on');

subplot(1, 2, 1);
plot_base_map(env, false(env.rows, env.cols), false(env.rows, env.cols), font_name);
hold on;
h_s = plot(env.start(2), env.start(1), 'o', 'MarkerSize', 9, 'MarkerFaceColor', [0.11, 0.44, 0.72], ...
    'MarkerEdgeColor', 'w', 'LineWidth', 1.2, 'DisplayName', '起点（装货区）');
h_g = plot(env.goal(2), env.goal(1), 'p', 'MarkerSize', 13, 'MarkerFaceColor', [0.85, 0.33, 0.12], ...
    'MarkerEdgeColor', 'k', 'LineWidth', 0.8, 'DisplayName', '终点（出库口）');
plot([env.start(2), env.goal(2)], [env.start(1), env.goal(1)], ':', 'Color', [0.48, 0.53, 0.58], 'LineWidth', 1.3, 'HandleVisibility', 'off');
rectangle('Position', [9.5, 10.5, 10, 9], 'EdgeColor', [0.11, 0.44, 0.72], 'LineStyle', '--', 'LineWidth', 1.5);
text(10.0, 20.3, '局部放大区', 'FontName', font_name, 'FontSize', 9, 'Color', [0.11, 0.44, 0.72], ...
    'FontWeight', 'bold', 'BackgroundColor', 'w', 'Margin', 1.5);
title('(a) 30×30 智能仓储全局栅格地图', 'FontName', font_name, 'FontSize', 11.5, 'FontWeight', 'bold');
legend([h_s, h_g], 'Location', 'southoutside', 'NumColumns', 2, 'FontName', font_name, 'FontSize', 9.5);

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
            text(c, r, '高代价', 'HorizontalAlignment', 'center', 'Color', [0.55, 0.35, 0.05], 'FontName', font_name, 'FontSize', 7.2);
        else
            text(c, r, '普通', 'HorizontalAlignment', 'center', 'Color', [0.48, 0.53, 0.58], 'FontName', font_name, 'FontSize', 7.0);
        end
    end
end
title('(b) 局部栅格属性与通行代价示意', 'FontName', font_name, 'FontSize', 11.5, 'FontWeight', 'bold');
p1 = patch(NaN, NaN, [0.25, 0.30, 0.37], 'DisplayName', '静态货架');
p2 = patch(NaN, NaN, [0.80, 0.38, 0.24], 'DisplayName', '维修围挡');
p3 = patch(NaN, NaN, [0.99, 0.93, 0.72], 'DisplayName', '人机减速区');
p4 = patch(NaN, NaN, [1.00, 1.00, 1.00], 'EdgeColor', [0.75, 0.78, 0.82], 'DisplayName', '普通通道');
legend([p1, p2, p3, p4], 'Location', 'southoutside', 'NumColumns', 4, 'FontName', font_name, 'FontSize', 9.0);
exportgraphics(fig1, fullfile(out_dir, 'fig1_warehouse_map.png'), 'Resolution', 220);

%% 图 2：AGV 全局路径规划模块流程示意图
fig2 = figure('Name', '图 2：全局路径规划模块流程示意图', 'NumberTitle', 'off', ...
    'Position', [100, 120, 1020, 260], 'Color', 'w', 'Visible', 'on');
ax2 = axes('Position', [0.02, 0.05, 0.96, 0.90]);
axis(ax2, [0, 10, 0, 2.5]);
axis(ax2, 'off');
hold(ax2, 'on');

boxes = {
    0.30, 1.10, 1.95, 0.95, '环境与代价建模',   '构建栅格与减速区权重';
    2.75, 1.10, 2.05, 0.95, 'A* 启发式搜索',    '维护 Open/Closed 列表';
    5.30, 1.10, 2.05, 0.95, '防穿角与代价更新', '八邻域判定与 f=g+h';
    7.85, 1.10, 1.85, 0.95, '路径回溯与对比',   '输出轨迹并可视化分析'
};
for i = 1:size(boxes, 1)
    bx = boxes{i,1}; by = boxes{i,2}; bw = boxes{i,3}; bh = boxes{i,4};
    rectangle('Position', [bx, by, bw, bh], 'Curvature', [0.15, 0.25], ...
        'FaceColor', [0.93, 0.97, 0.96], 'EdgeColor', [0.23, 0.55, 0.55], 'LineWidth', 1.4);
    text(bx + bw/2, by + bh*0.65, boxes{i,5}, 'HorizontalAlignment', 'center', ...
        'FontName', font_name, 'FontSize', 10.5, 'FontWeight', 'bold', 'Color', [0.12, 0.16, 0.22]);
    text(bx + bw/2, by + bh*0.28, boxes{i,6}, 'HorizontalAlignment', 'center', ...
        'FontName', font_name, 'FontSize', 8.8, 'Color', [0.30, 0.34, 0.39]);
end

% 模块间水平箭头
arrow_xs = [2.28, 2.72; 4.83, 5.27; 7.38, 7.82];
for i = 1:size(arrow_xs, 1)
    quiver(arrow_xs(i,1), 1.575, arrow_xs(i,2) - arrow_xs(i,1), 0, 0, ...
        'Color', [0.30, 0.34, 0.39], 'LineWidth', 1.6, 'MaxHeadSize', 0.8);
end

% 下方循环扩展反馈框与折线箭头
rectangle('Position', [4.10, 0.18, 1.95, 0.45], 'Curvature', [0.2, 0.35], ...
    'FaceColor', [0.95, 0.98, 0.98], 'EdgeColor', [0.23, 0.55, 0.55], 'LineWidth', 1.2);
text(5.075, 0.405, '未到终点则循环扩展', 'HorizontalAlignment', 'center', ...
    'FontName', font_name, 'FontSize', 8.8, 'Color', [0.18, 0.42, 0.42]);
plot([6.32, 6.32, 6.08], [1.08, 0.405, 0.405], '-', 'Color', [0.23, 0.55, 0.55], 'LineWidth', 1.3);
plot([4.08, 3.78], [0.405, 0.405], '-', 'Color', [0.23, 0.55, 0.55], 'LineWidth', 1.3);
quiver(3.78, 0.405, 0, 0.675, 0, 'Color', [0.23, 0.55, 0.55], 'LineWidth', 1.3, 'MaxHeadSize', 0.5);
exportgraphics(fig2, fullfile(out_dir, 'fig2_workflow.png'), 'Resolution', 220);

%% 图 3：八邻域扩展与防穿角约束示意图
fig3 = figure('Name', '图 3：八邻域候选移动方向与防穿角判断示意图', 'NumberTitle', 'off', ...
    'Position', [120, 100, 1020, 450], 'Color', 'w', 'Visible', 'on');

subplot(1, 2, 1);
draw_3x3_grid(zeros(3,3), font_name);
hold on;
dirs_plot = [-1 0; 1 0; 0 -1; 0 1; -1 -1; -1 1; 1 -1; 1 1];
for k = 1:8
    quiver(2, 2, dirs_plot(k,2)*0.72, dirs_plot(k,1)*0.72, 0, ...
        'Color', [0.11, 0.44, 0.72], 'LineWidth', 2.0, 'MaxHeadSize', 0.45);
end
plot(2, 2, 'o', 'MarkerSize', 22, 'MarkerFaceColor', [0.11, 0.44, 0.72], 'MarkerEdgeColor', 'w', 'LineWidth', 1.5);
text(2, 2, '车', 'HorizontalAlignment', 'center', 'Color', 'w', 'FontName', font_name, 'FontSize', 10, 'FontWeight', 'bold');
title('(a) 自由区域的八邻域候选移动方向', 'FontName', font_name, 'FontSize', 11, 'FontWeight', 'bold');

subplot(1, 2, 2);
obs3 = zeros(3,3);
obs3(3, 2) = 1; % 上方障碍
obs3(2, 3) = 1; % 右方障碍
draw_3x3_grid(obs3, font_name);
hold on;
text(2, 3, '障碍物', 'HorizontalAlignment', 'center', 'Color', 'w', 'FontName', font_name, 'FontSize', 9.5, 'FontWeight', 'bold');
text(3, 2, '障碍物', 'HorizontalAlignment', 'center', 'Color', 'w', 'FontName', font_name, 'FontSize', 9.5, 'FontWeight', 'bold');

valid_dirs = [0 -1; -1 0; -1 -1];
for k = 1:size(valid_dirs,1)
    quiver(2, 2, valid_dirs(k,2)*0.72, valid_dirs(k,1)*0.72, 0, ...
        'Color', [0.11, 0.44, 0.72], 'LineWidth', 2.0, 'MaxHeadSize', 0.45);
end
blocked_dirs = [1 1; 1 -1; -1 1];
for k = 1:size(blocked_dirs,1)
    plot([2, 2 + blocked_dirs(k,2)*0.74], [2, 2 + blocked_dirs(k,1)*0.74], '--', ...
        'Color', [0.85, 0.22, 0.16], 'LineWidth', 2.0);
    plot(2 + blocked_dirs(k,2)*0.78, 2 + blocked_dirs(k,1)*0.78, 'x', ...
        'Color', [0.85, 0.22, 0.16], 'MarkerSize', 10, 'LineWidth', 2.2);
end
plot(2, 2, 'o', 'MarkerSize', 22, 'MarkerFaceColor', [0.11, 0.44, 0.72], 'MarkerEdgeColor', 'w', 'LineWidth', 1.5);
text(2, 2, '车', 'HorizontalAlignment', 'center', 'Color', 'w', 'FontName', font_name, 'FontSize', 10, 'FontWeight', 'bold');
title('(b) 障碍拐角处的防穿角判断（红虚线禁止斜穿）', 'FontName', font_name, 'FontSize', 11, 'FontWeight', 'bold');
exportgraphics(fig3, fullfile(out_dir, 'fig3_corner_constraint.png'), 'Resolution', 220);

%% 图 4：A* 搜索过程的三个阶段快照（前期 / 中期绕行 / 到达终点）
fig4 = figure('Name', '图 4：A* 搜索过程三阶段快照', 'NumberTitle', 'off', ...
    'Position', [50, 90, 1380, 480], 'Color', 'w', 'Visible', 'on');
n_steps = trace_astar.expanded_count;
snap_steps = [round(n_steps * 0.25), round(n_steps * 0.65), n_steps];
snap_titles = {'(a) 搜索前期：向中右侧通道推进', '(b) 搜索中期：绕开围挡与减速区', '(c) 搜索完成：抵达终点并回溯路径'};

for idx = 1:3
    subplot(1, 3, idx);
    s = snap_steps(idx);
    plot_base_map(env, trace_astar.closed_hist{s}, trace_astar.open_hist{s}, font_name);
    hold on;
    cur_chain = trace_back_chain(trace_astar.parent_hist{s}, env.rows, env.cols, env.start, trace_astar.curr_hist(s));
    if idx < 3
        plot(cur_chain(:,2), cur_chain(:,1), '-', 'Color', [0.11, 0.44, 0.72], 'LineWidth', 2.2);
        [cr, cc] = ind2sub([env.rows, env.cols], trace_astar.curr_hist(s));
        plot(cc, cr, 's', 'MarkerSize', 8, 'MarkerFaceColor', [0.90, 0.42, 0.12], 'MarkerEdgeColor', 'k');
    else
        plot(trace_astar.path(:,2), trace_astar.path(:,1), '-', 'Color', [0.85, 0.18, 0.15], 'LineWidth', 2.6);
    end
    plot(env.start(2), env.start(1), 'o', 'MarkerSize', 8, 'MarkerFaceColor', [0.12, 0.62, 0.29], 'MarkerEdgeColor', 'w');
    plot(env.goal(2), env.goal(1), 'p', 'MarkerSize', 11, 'MarkerFaceColor', [0.95, 0.69, 0.12], 'MarkerEdgeColor', 'k');
    title(snap_titles{idx}, 'FontName', font_name, 'FontSize', 10.5, 'FontWeight', 'bold');
end
exportgraphics(fig4, fullfile(out_dir, 'fig4_search_stages.png'), 'Resolution', 220);

%% 图 5：A* 与 Dijkstra 搜索过程演化对比曲线
fig5 = figure('Name', '图 5：A* 与 Dijkstra 搜索过程演化对比曲线', 'NumberTitle', 'off', ...
    'Position', [100, 80, 1020, 520], 'Color', 'w', 'Visible', 'on');

subplot(2, 1, 1);
plot(1:trace_dijk.expanded_count, trace_dijk.dist_to_goal, '--', 'Color', [0.55, 0.25, 0.66], 'LineWidth', 1.5, 'DisplayName', 'Dijkstra 算法');
hold on;
plot(1:trace_astar.expanded_count, trace_astar.dist_to_goal, '-', 'Color', [0.11, 0.44, 0.72], 'LineWidth', 2.0, 'DisplayName', 'A* 算法（代价感知）');
for idx = 1:3
    xline(snap_steps(idx), ':', 'Color', [0.60, 0.65, 0.70], 'LineWidth', 1.1, 'HandleVisibility', 'off');
end
grid on;
ylabel('距终点距离 / m', 'FontName', font_name, 'FontSize', 10);
title('搜索过程中当前扩展节点逼近终点的变化趋势', 'FontName', font_name, 'FontSize', 11, 'FontWeight', 'bold');
legend('Location', 'northeast', 'FontName', font_name, 'FontSize', 9.5);
set(gca, 'FontName', font_name, 'FontSize', 9.5);

subplot(2, 1, 2);
plot(1:trace_dijk.expanded_count, trace_dijk.open_size, '--', 'Color', [0.55, 0.25, 0.66], 'LineWidth', 1.5, 'DisplayName', 'Dijkstra 待探索队列规模');
hold on;
plot(1:trace_astar.expanded_count, trace_astar.open_size, '-', 'Color', [0.11, 0.44, 0.72], 'LineWidth', 2.0, 'DisplayName', 'A* 待探索队列规模');
for idx = 1:3
    xline(snap_steps(idx), ':', 'Color', [0.60, 0.65, 0.70], 'LineWidth', 1.1, 'HandleVisibility', 'off');
end
grid on;
xlabel('节点扩展步数', 'FontName', font_name, 'FontSize', 10);
ylabel('Open List 规模', 'FontName', font_name, 'FontSize', 10);
title('待探索队列（Open List）规模随扩展步数的变化', 'FontName', font_name, 'FontSize', 11, 'FontWeight', 'bold');
legend('Location', 'northeast', 'FontName', font_name, 'FontSize', 9.5);
set(gca, 'FontName', font_name, 'FontSize', 9.5);
exportgraphics(fig5, fullfile(out_dir, 'fig5_search_curves.png'), 'Resolution', 220);

%% 图 6：最终规划路径与搜索空间全局对比（A* vs 仅最短距离 vs Dijkstra）
fig6 = figure('Name', '图 6：三种规划方案全局路线与搜索空间对比', 'NumberTitle', 'off', ...
    'Position', [70, 70, 1220, 540], 'Color', 'w', 'Visible', 'on');

subplot(1, 2, 1);
plot_base_map(env, trace_astar.closed_mask, false(env.rows, env.cols), font_name);
hold on;
h_sh = plot(trace_short.path(:,2), trace_short.path(:,1), '--', 'Color', [0.11, 0.44, 0.72], 'LineWidth', 2.0, 'DisplayName', '仅最短几何距离 A*');
h_op = plot(trace_astar.path(:,2), trace_astar.path(:,1), '-',  'Color', [0.85, 0.18, 0.15], 'LineWidth', 2.6, 'DisplayName', '代价感知 A*（本文方案）');
h_st = plot(env.start(2), env.start(1), 'o', 'MarkerSize', 9, 'MarkerFaceColor', [0.12, 0.62, 0.29], 'MarkerEdgeColor', 'w', 'DisplayName', '起点');
h_gl = plot(env.goal(2), env.goal(1), 'p', 'MarkerSize', 12, 'MarkerFaceColor', [0.95, 0.69, 0.12], 'MarkerEdgeColor', 'k', 'DisplayName', '终点');
title('(a) A* 算法规划路线与已搜索区域', 'FontName', font_name, 'FontSize', 11.5, 'FontWeight', 'bold');
legend([h_op, h_sh, h_st, h_gl], 'Location', 'southoutside', 'NumColumns', 2, 'FontName', font_name, 'FontSize', 9.5);

subplot(1, 2, 2);
plot_base_map(env, trace_dijk.closed_mask, false(env.rows, env.cols), font_name);
hold on;
h_dj = plot(trace_dijk.path(:,2), trace_dijk.path(:,1), '-', 'Color', [0.55, 0.25, 0.66], 'LineWidth', 2.5, 'DisplayName', 'Dijkstra 最优路线');
h_st2 = plot(env.start(2), env.start(1), 'o', 'MarkerSize', 9, 'MarkerFaceColor', [0.12, 0.62, 0.29], 'MarkerEdgeColor', 'w', 'DisplayName', '起点');
h_gl2 = plot(env.goal(2), env.goal(1), 'p', 'MarkerSize', 12, 'MarkerFaceColor', [0.95, 0.69, 0.12], 'MarkerEdgeColor', 'k', 'DisplayName', '终点');
title('(b) Dijkstra 算法已搜索区域对比', 'FontName', font_name, 'FontSize', 11.5, 'FontWeight', 'bold');
legend([h_dj, h_st2, h_gl2], 'Location', 'southoutside', 'NumColumns', 3, 'FontName', font_name, 'FontSize', 9.5);
exportgraphics(fig6, fullfile(out_dir, 'fig6_result_comparison.png'), 'Resolution', 220);

%% 图 7：绕行减速区与防穿角效果的局部放大剖析图
fig7 = figure('Name', '图 7：中段绕行减速区与货架拐角防穿角局部剖析', 'NumberTitle', 'off', ...
    'Position', [120, 90, 900, 520], 'Color', 'w', 'Visible', 'on');
plot_base_map(env, false(env.rows, env.cols), false(env.rows, env.cols), font_name);
xlim([6.5, 29.5]);
ylim([3.5, 23.5]);
hold on;
h_sh2 = plot(trace_short.path(:,2), trace_short.path(:,1), '--', 'Color', [0.11, 0.44, 0.72], 'LineWidth', 2.4, 'DisplayName', '忽略减速区的几何最短路线（直接穿过两片减速区）');
h_op2 = plot(trace_astar.path(:,2), trace_astar.path(:,1), '-',  'Color', [0.85, 0.18, 0.15], 'LineWidth', 2.8, 'DisplayName', '代价感知 A* 实际绕行路线（沿右侧畅通通道绕行）');

text(8.8, 13.0, '人机减速区①', 'HorizontalAlignment', 'center', 'FontName', font_name, 'FontSize', 9, 'Color', [0.54, 0.35, 0.00], 'FontWeight', 'bold');
text(16.5, 17.8, '人机减速区②', 'HorizontalAlignment', 'center', 'FontName', font_name, 'FontSize', 9, 'Color', [0.54, 0.35, 0.00], 'FontWeight', 'bold');
text(15.0, 13.0, '维修围挡', 'HorizontalAlignment', 'center', 'FontName', font_name, 'FontSize', 8.8, 'Color', 'w', 'FontWeight', 'bold');
text(21.5, 18.0, '围挡', 'HorizontalAlignment', 'center', 'FontName', font_name, 'FontSize', 8.2, 'Color', 'w', 'FontWeight', 'bold');

rectangle('Position', [20.4, 4.4, 3.2, 3.2], 'Curvature', [1 1], 'EdgeColor', [0.12, 0.62, 0.29], 'LineWidth', 1.8);
text(24.0, 10.6, sprintf('拐角处先直行再转向\n（防穿角约束生效）'), 'FontName', font_name, 'FontSize', 8.8, ...
    'Color', [0.09, 0.48, 0.22], 'FontWeight', 'bold', 'BackgroundColor', 'w', 'EdgeColor', [0.78, 0.91, 0.81], 'Margin', 3);
quiver(25.2, 9.4, -1.7, -2.6, 0, 'Color', [0.12, 0.62, 0.29], 'LineWidth', 1.5, 'MaxHeadSize', 0.45);

title('仓库中段绕行减速区与拐角防穿角局部对比剖析', 'FontName', font_name, 'FontSize', 11.5, 'FontWeight', 'bold');
legend([h_op2, h_sh2], 'Location', 'southoutside', 'NumColumns', 1, 'FontName', font_name, 'FontSize', 9.5);
exportgraphics(fig7, fullfile(out_dir, 'fig7_detour_closeup.png'), 'Resolution', 220);

fprintf('>> 全部 7 张高清图窗已弹出并保存至: %s\n', out_dir);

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

[cr, cc] = find(closed_mask & env.grid == 0);
for k = 1:numel(cr)
    rgb(cr(k), cc(k), :) = [0.83, 0.91, 0.98];
end

[sr, sc] = find(env.slow_zone);
for k = 1:numel(sr)
    if closed_mask(sr(k), sc(k))
        rgb(sr(k), sc(k), :) = [0.94, 0.87, 0.62];
    else
        rgb(sr(k), sc(k), :) = [0.99, 0.93, 0.72];
    end
end

[opr, opc] = find(open_mask & env.grid == 0);
for k = 1:numel(opr)
    rgb(opr(k), opc(k), :) = [0.98, 0.77, 0.54];
end

[or, oc] = find(env.grid == 1);
for k = 1:numel(or)
    rgb(or(k), oc(k), :) = [0.25, 0.30, 0.37];
end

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
xlabel('X / m', 'FontName', font_name, 'FontSize', 9.5);
ylabel('Y / m', 'FontName', font_name, 'FontSize', 9.5);
set(gca, 'FontName', font_name, 'FontSize', 9, 'Box', 'on', 'LineWidth', 0.9);
end

function draw_3x3_grid(obs3, font_name)
rgb = ones(3, 3, 3);
for r = 1:3
    for c = 1:3
        if obs3(r, c) > 0
            rgb(r, c, :) = [0.25, 0.30, 0.37];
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
    plot([x, x], [0.5, 3.5], 'Color', [0.74, 0.77, 0.81], 'LineWidth', 1.0);
    plot([0.5, 3.5], [x, x], 'Color', [0.74, 0.77, 0.81], 'LineWidth', 1.0);
end
set(gca, 'XTick', [], 'YTick', [], 'FontName', font_name, 'Box', 'on', 'LineWidth', 1.0);
end
