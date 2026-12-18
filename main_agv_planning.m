%% 智能仓储 AGV 全局路径规划仿真 (A* 算法 vs Dijkstra 对比)
% 实际问题背景：
%   30m x 30m 自动化物流仓库，AGV 需从左下角充电/装货区 (2,2) 前往右上角分拣出库口 (28,28)。
%   地图包含：静态货架、临时维修围挡、以及人机混行减速区（通行代价系数 2.8）。
%   算法要求：8 邻域移动、禁止斜穿货架棱角（防穿角约束）、在全局代价最优与搜索效率间对比验证。

clear; clc; close all;

% 1. 构建仓储环境
env = build_warehouse_map();

% 2. 运行三种方案进行对比
% 方案 A：标准 A*（考虑人机混行减速区代价，综合代价最优）
res_astar_weighted = astar_search(env.grid, env.cost_map, env.start, env.goal, 1.0);

% 方案 B：Dijkstra 算法（h=0，同样考虑减速区代价，用于对比搜索效率）
res_dijkstra = astar_search(env.grid, env.cost_map, env.start, env.goal, 0.0);

% 方案 C：标准 A*（仅考虑几何距离，忽略减速区代价，用于对比路径策略差异）
uniform_cost = ones(env.rows, env.cols);
res_astar_shortest = astar_search(env.grid, uniform_cost, env.start, env.goal, 1.0);

% 计算方案 C 在真实代价地图下的实际通行代价（便于公平对比）
real_cost_shortest = compute_real_cost(res_astar_shortest.path, env.cost_map);

% 3. 命令行输出性能对比表
fprintf('=================================================================================\n');
fprintf('                  智能仓储 AGV 全局路径规划仿真结果对比 (30m x 30m)                \n');
fprintf('=================================================================================\n');
fprintf('%-26s | %8s | %10s | %10s | %6s | %9s\n', ...
    '规划方案', '综合代价', '几何长度(m)', '扩展节点数', '拐点数', '耗时(ms)');
fprintf('---------------------------------------------------------------------------------\n');
fprintf('%-26s | %8.2f | %10.2f | %10d | %6d | %9.2f\n', ...
    'A* (综合代价最优)', res_astar_weighted.total_cost, res_astar_weighted.euclidean_len, ...
    res_astar_weighted.expanded_count, res_astar_weighted.turns, res_astar_weighted.elapsed_ms);
fprintf('%-26s | %8.2f | %10.2f | %10d | %6d | %9.2f\n', ...
    'Dijkstra (h=0 基准)', res_dijkstra.total_cost, res_dijkstra.euclidean_len, ...
    res_dijkstra.expanded_count, res_dijkstra.turns, res_dijkstra.elapsed_ms);
fprintf('%-26s | %8.2f | %10.2f | %10d | %6d | %9.2f\n', ...
    'A* (仅最短几何距离)', real_cost_shortest, res_astar_shortest.euclidean_len, ...
    res_astar_shortest.expanded_count, res_astar_shortest.turns, res_astar_shortest.elapsed_ms);
fprintf('=================================================================================\n');

reduction_pct = (1 - res_astar_weighted.expanded_count / res_dijkstra.expanded_count) * 100;
cost_saving_pct = (1 - res_astar_weighted.total_cost / real_cost_shortest) * 100;
fprintf('>> 相比 Dijkstra，A* 在保证相同全局最优代价 (%.2f) 的前提下，扩展节点数减少 %.1f%%！\n', ...
    res_astar_weighted.total_cost, reduction_pct);
fprintf('>> 相比仅走几何最短路径，代价感知 A* 绕开人机混行减速区，实际综合通行代价降低 %.1f%%！\n', ...
    cost_saving_pct);

% 4. 绘制高清可视化对比图（运行时自动弹出图窗，方便观察与截图）
fig = figure('Name', '智能仓储 AGV 全局路径规划对比', 'NumberTitle', 'off', ...
    'Position', [100, 100, 1360, 620], 'Color', 'w', 'Visible', 'on');

% 设置支持中文的字体（Windows 常见字体）
font_name = 'Microsoft YaHei';

% --- 子图 1：A* 综合代价最优路径 vs 仅最短几何路径 ---
subplot(1, 2, 1);
plot_warehouse_scene(env, res_astar_weighted.closed_mask, font_name);
hold on;
% 绘制几何最短路径 (虚线)
h_short = plot(res_astar_shortest.path(:,2), res_astar_shortest.path(:,1), '--', ...
    'Color', [0.10, 0.45, 0.85], 'LineWidth', 2.0, 'DisplayName', ...
    sprintf('仅最短距离 A* (长 %.1fm, 实际代价 %.1f)', res_astar_shortest.euclidean_len, real_cost_shortest));
% 绘制综合代价最优 A* 路径 (实线)
h_opt = plot(res_astar_weighted.path(:,2), res_astar_weighted.path(:,1), '-', ...
    'Color', [0.88, 0.15, 0.15], 'LineWidth', 2.8, 'DisplayName', ...
    sprintf('代价感知 A* (长 %.1fm, 实际代价 %.1f)', res_astar_weighted.euclidean_len, res_astar_weighted.total_cost));

% 标记起终点
h_start = plot(env.start(2), env.start(1), 'p', 'MarkerSize', 14, ...
    'MarkerFaceColor', [0.1, 0.75, 0.25], 'MarkerEdgeColor', 'k', 'LineWidth', 1.2, 'DisplayName', '起点 (装货区)');
h_goal  = plot(env.goal(2), env.goal(1), 'h', 'MarkerSize', 14, ...
    'MarkerFaceColor', [0.95, 0.70, 0.05], 'MarkerEdgeColor', 'k', 'LineWidth', 1.2, 'DisplayName', '终点 (出库口)');

title(sprintf('A* 全局路径规划 (扩展节点: %d)', res_astar_weighted.expanded_count), ...
    'FontName', font_name, 'FontSize', 13, 'FontWeight', 'bold');
legend([h_opt, h_short, h_start, h_goal], 'Location', 'southoutside', ...
    'NumColumns', 2, 'FontName', font_name, 'FontSize', 9.5);

% --- 子图 2：Dijkstra 搜索空间对比 ---
subplot(1, 2, 2);
plot_warehouse_scene(env, res_dijkstra.closed_mask, font_name);
hold on;
h_dijk = plot(res_dijkstra.path(:,2), res_dijkstra.path(:,1), '-', ...
    'Color', [0.55, 0.10, 0.75], 'LineWidth', 2.6, 'DisplayName', ...
    sprintf('Dijkstra 最优路径 (代价 %.1f)', res_dijkstra.total_cost));
h_s2 = plot(env.start(2), env.start(1), 'p', 'MarkerSize', 14, ...
    'MarkerFaceColor', [0.1, 0.75, 0.25], 'MarkerEdgeColor', 'k', 'LineWidth', 1.2, 'DisplayName', '起点 (装货区)');
h_g2 = plot(env.goal(2), env.goal(1), 'h', 'MarkerSize', 14, ...
    'MarkerFaceColor', [0.95, 0.70, 0.05], 'MarkerEdgeColor', 'k', 'LineWidth', 1.2, 'DisplayName', '终点 (出库口)');

title(sprintf('Dijkstra 算法对比 (扩展节点: %d, 多扩展 %.1f%%)', ...
    res_dijkstra.expanded_count, (res_dijkstra.expanded_count / res_astar_weighted.expanded_count - 1)*100), ...
    'FontName', font_name, 'FontSize', 13, 'FontWeight', 'bold');
legend([h_dijk, h_s2, h_g2], 'Location', 'southoutside', ...
    'NumColumns', 2, 'FontName', font_name, 'FontSize', 9.5);

sgtitle('智能仓储 AGV 全局路径规划仿真 (深灰:货架 | 橙红:维修围挡 | 浅黄:人机减速区 | 浅蓝:已搜索节点)', ...
    'FontName', font_name, 'FontSize', 12, 'FontWeight', 'bold');

% 保存结果图片
out_img = fullfile(fileparts(mfilename('fullpath')), 'agv_astar_result.png');
exportgraphics(fig, out_img, 'Resolution', 200);
fprintf('>> 仿真对比图已保存至: %s\n', out_img);

% -------------------------------------------------------------------------
function total_c = compute_real_cost(path, cost_map)
total_c = 0;
for i = 1:size(path, 1)-1
    r1 = path(i,1);   c1 = path(i,2);
    r2 = path(i+1,1); c2 = path(i+1,2);
    step_len = hypot(r2 - r1, c2 - c1);
    total_c = total_c + step_len * 0.5 * (cost_map(r1,c1) + cost_map(r2,c2));
end
end

function plot_warehouse_scene(env, closed_mask, font_name)
% 构建 RGB 渲染图
rgb = ones(env.rows, env.cols, 3);

% 已扩展节点（浅蓝色底纹）
[er, ec] = find(closed_mask & env.grid == 0);
for k = 1:numel(er)
    rgb(er(k), ec(k), :) = [0.82, 0.92, 0.99];
end

% 人机混行减速区（浅琥珀黄；若同时被搜索过则偏暖黄绿）
[sr, sc] = find(env.slow_zone);
for k = 1:numel(sr)
    if closed_mask(sr(k), sc(k))
        rgb(sr(k), sc(k), :) = [0.95, 0.88, 0.62];
    else
        rgb(sr(k), sc(k), :) = [1.00, 0.94, 0.72];
    end
end

% 静态货架障碍（深灰蓝）
[or, oc] = find(env.grid == 1);
for k = 1:numel(or)
    rgb(or(k), oc(k), :) = [0.22, 0.26, 0.32];
end

% 临时维修围挡（砖红/橙红）
[tr, tc] = find(env.grid == 2);
for k = 1:numel(tr)
    rgb(tr(k), tc(k), :) = [0.82, 0.36, 0.22];
end

image(1:env.cols, 1:env.rows, rgb);
set(gca, 'YDir', 'normal');
axis equal tight;
xlim([0.5, env.cols + 0.5]);
ylim([0.5, env.rows + 0.5]);

% 绘制细栅格线
hold on;
for x = 0.5:1:(env.cols + 0.5)
    plot([x, x], [0.5, env.rows + 0.5], 'Color', [0.85, 0.85, 0.85], 'LineWidth', 0.4, 'HandleVisibility', 'off');
end
for y = 0.5:1:(env.rows + 0.5)
    plot([0.5, env.cols + 0.5], [y, y], 'Color', [0.85, 0.85, 0.85], 'LineWidth', 0.4, 'HandleVisibility', 'off');
end

xlabel('仓库 X 坐标 (m)', 'FontName', font_name, 'FontSize', 10.5);
ylabel('仓库 Y 坐标 (m)', 'FontName', font_name, 'FontSize', 10.5);
set(gca, 'FontName', font_name, 'FontSize', 9.5, 'Box', 'on', 'LineWidth', 1.0);
end
