clear; clc; close all;

env = build_warehouse_map();
font_name = 'Microsoft YaHei';

[path, closed_seq] = run_astar_steps(env.grid, env.cost_map, env.start, env.goal);

fig = figure('Name', 'AGV 全局路径规划动态模拟', 'NumberTitle', 'off', ...
    'Position', [200, 120, 680, 640], 'Color', 'w', 'Visible', 'on');

base_rgb = build_base_rgb(env);
h_img = image(1:env.cols, 1:env.rows, base_rgb);
set(gca, 'YDir', 'normal');
axis equal tight;
xlim([0.5, env.cols + 0.5]);
ylim([0.5, env.rows + 0.5]);
hold on;

for x = 0.5:1:(env.cols + 0.5)
    plot([x, x], [0.5, env.rows + 0.5], 'Color', [0.88, 0.88, 0.88], 'LineWidth', 0.4);
end
for y = 0.5:1:(env.rows + 0.5)
    plot([0.5, env.cols + 0.5], [y, y], 'Color', [0.88, 0.88, 0.88], 'LineWidth', 0.4);
end

plot(env.start(2), env.start(1), 'o', 'MarkerSize', 10, 'MarkerFaceColor', [0.12, 0.65, 0.28], 'MarkerEdgeColor', 'w', 'LineWidth', 1.2);
plot(env.goal(2),  env.goal(1),  'p', 'MarkerSize', 13, 'MarkerFaceColor', [0.95, 0.69, 0.12], 'MarkerEdgeColor', 'k', 'LineWidth', 0.9);
xlabel('X / m', 'FontName', font_name, 'FontSize', 10);
ylabel('Y / m', 'FontName', font_name, 'FontSize', 10);
h_title = title('阶段 1：A* 算法全局搜索中...', 'FontName', font_name, 'FontSize', 12, 'FontWeight', 'bold');
set(gca, 'FontName', font_name, 'FontSize', 9.5, 'Box', 'on');

gif_path = fullfile(fileparts(mfilename('fullpath')), 'agv_demo.gif');
first_frame = true;

% 阶段 1：A* 搜索动画
cur_rgb = base_rgb;
n_exp = size(closed_seq, 1);
for i = 1:n_exp
    r = closed_seq(i, 1);
    c = closed_seq(i, 2);
    if env.slow_zone(r, c)
        cur_rgb(r, c, :) = [0.94, 0.87, 0.62];
    else
        cur_rgb(r, c, :) = [0.83, 0.91, 0.98];
    end
    if mod(i, 6) == 0 || i == n_exp
        set(h_img, 'CData', cur_rgb);
        set(h_title, 'String', sprintf('阶段 1：A* 算法搜索中（已探索 %d / %d 节点）', i, n_exp));
        drawnow;
        first_frame = append_gif_frame(fig, gif_path, first_frame, 0.06);
    end
end

plot(path(:,2), path(:,1), '--', 'Color', [0.85, 0.18, 0.15], 'LineWidth', 1.6);
set(h_title, 'String', '搜索完成！开始模拟 AGV 沿最优路径行驶...');
drawnow;
first_frame = append_gif_frame(fig, gif_path, first_frame, 0.5);

% 阶段 2：AGV 行驶动画
h_trail = plot(path(1,2), path(1,1), '-', 'Color', [0.85, 0.18, 0.15], 'LineWidth', 2.8);
h_agv   = plot(path(1,2), path(1,1), 's', 'MarkerSize', 12, ...
    'MarkerFaceColor', [0.11, 0.44, 0.72], 'MarkerEdgeColor', 'w', 'LineWidth', 1.4);

for k = 1:size(path, 1)
    set(h_trail, 'XData', path(1:k, 2), 'YData', path(1:k, 1));
    set(h_agv,   'XData', path(k, 2),   'YData', path(k, 1));
    set(h_title, 'String', sprintf('阶段 2：AGV 沿全局最优路径行驶（第 %d / %d 步）', k, size(path,1)));
    drawnow;
    first_frame = append_gif_frame(fig, gif_path, first_frame, 0.08);
end

set(h_title, 'String', 'AGV 已安全抵达出库口！');
drawnow;
append_gif_frame(fig, gif_path, first_frame, 1.2);
fprintf('>> 动态模拟完成！GIF 动图已保存至: %s\n', gif_path);

function first_frame = append_gif_frame(fig, gif_path, first_frame, delay_sec)
frame = getframe(fig);
[im_ind, cm] = rgb2ind(frame2im(frame), 128);
if first_frame
    imwrite(im_ind, cm, gif_path, 'gif', 'LoopCount', inf, 'DelayTime', delay_sec);
    first_frame = false;
else
    imwrite(im_ind, cm, gif_path, 'gif', 'WriteMode', 'append', 'DelayTime', delay_sec);
end
end

function rgb = build_base_rgb(env)
rgb = ones(env.rows, env.cols, 3);
[sr, sc] = find(env.slow_zone);
for k = 1:numel(sr), rgb(sr(k), sc(k), :) = [0.99, 0.93, 0.72]; end
[or, oc] = find(env.grid == 1);
for k = 1:numel(or), rgb(or(k), oc(k), :) = [0.25, 0.30, 0.37]; end
[tr, tc] = find(env.grid == 2);
for k = 1:numel(tr), rgb(tr(k), tc(k), :) = [0.80, 0.38, 0.24]; end
end

function [path, closed_seq] = run_astar_steps(grid, cost_map, start_pos, goal_pos)
[rows, cols] = size(grid);
n = rows * cols;
s_idx = sub2ind([rows, cols], start_pos(1), start_pos(2));
g_idx = sub2ind([rows, cols], goal_pos(1), goal_pos(2));
dirs = [-1 0 1; 1 0 1; 0 -1 1; 0 1 1; -1 -1 sqrt(2); -1 1 sqrt(2); 1 -1 sqrt(2); 1 1 sqrt(2)];

g_score = inf(n, 1); f_score = inf(n, 1); parent = zeros(n, 1);
in_open = false(n, 1); in_closed = false(n, 1);
g_score(s_idx) = 0;
f_score(s_idx) = octile_h(start_pos(1), start_pos(2), goal_pos(1), goal_pos(2));
in_open(s_idx) = true;
closed_seq = [];

while any(in_open)
    oi = find(in_open);
    fv = f_score(oi);
    cands = oi(abs(fv - min(fv)) < 1e-12);
    if numel(cands) > 1
        [~, bk] = max(g_score(cands)); curr = cands(bk);
    else
        curr = cands(1);
    end
    in_open(curr) = false; in_closed(curr) = true;
    [cr, cc] = ind2sub([rows, cols], curr);
    closed_seq(end+1, :) = [cr, cc]; %#ok<AGROW>
    if curr == g_idx, break; end

    for k = 1:8
        dr = dirs(k,1); dc = dirs(k,2); sl = dirs(k,3);
        nr = cr + dr; nc = cc + dc;
        if nr < 1 || nr > rows || nc < 1 || nc > cols || grid(nr, nc) > 0, continue; end
        if dr ~= 0 && dc ~= 0
            if grid(cr + dr, cc) > 0 || grid(cr, cc + dc) > 0, continue; end
        end
        ni = sub2ind([rows, cols], nr, nc);
        if in_closed(ni), continue; end
        tg = g_score(curr) + sl * 0.5 * (cost_map(cr,cc) + cost_map(nr,nc));
        if tg < g_score(ni)
            parent(ni) = curr; g_score(ni) = tg;
            f_score(ni) = tg + octile_h(nr, nc, goal_pos(1), goal_pos(2));
            in_open(ni) = true;
        end
    end
end

idx_list = g_idx; cur = g_idx;
while cur ~= s_idx
    cur = parent(cur); idx_list(end+1) = cur; %#ok<AGROW>
end
idx_list = fliplr(idx_list);
[pr, pc] = ind2sub([rows, cols], idx_list(:));
path = [pr, pc];
end

function h = octile_h(r1, c1, r2, c2)
dx = abs(r1 - r2); dy = abs(c1 - c2);
h = (dx + dy) + (sqrt(2) - 2) * min(dx, dy);
end
