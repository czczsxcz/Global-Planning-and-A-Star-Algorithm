function result = astar_search(obstacle_grid, cost_map, start_pos, goal_pos, heuristic_weight)
% ASTAR_SEARCH 基于 8 邻域加权栅格地图的 A* 全局路径规划算法
%   obstacle_grid    : 二维矩阵，0 表示可通行，>0 表示障碍物
%   cost_map         : 与 obstacle_grid 同尺寸，表示每个栅格的通行代价系数 (>= 1)
%   start_pos        : [row, col] 起点坐标
%   goal_pos         : [row, col] 终点坐标
%   heuristic_weight : 启发函数权重 (1.0 为标准 A*，0.0 退化为 Dijkstra)
%
%   输出 result 结构体包含：
%     found          : 是否找到可行路径
%     path           : N x 2 矩阵，每行为 [row, col]
%     total_cost     : 加权总通行代价
%     euclidean_len  : 实际几何路径长度 (m)
%     expanded_count : 扩展节点数 (进入 Closed List 的节点数)
%     closed_mask    : 已扩展节点的布尔矩阵
%     turns          : 路径转向次数
%     elapsed_ms     : 算法运行时间 (ms)

if nargin < 5
    heuristic_weight = 1.0;
end

t_start = tic;

[rows, cols] = size(obstacle_grid);
num_nodes = rows * cols;

start_idx = sub2ind([rows, cols], start_pos(1), start_pos(2));
goal_idx  = sub2ind([rows, cols], goal_pos(1), goal_pos(2));

% 8 邻域移动方向: [dRow, dCol, baseStepCost]
dirs = [
    -1,  0, 1.0;
     1,  0, 1.0;
     0, -1, 1.0;
     0,  1, 1.0;
    -1, -1, sqrt(2);
    -1,  1, sqrt(2);
     1, -1, sqrt(2);
     1,  1, sqrt(2)
];

g_score   = inf(num_nodes, 1);
f_score   = inf(num_nodes, 1);
parent    = zeros(num_nodes, 1);
in_open   = false(num_nodes, 1);
in_closed = false(num_nodes, 1);

% 计算 Octile 启发函数 (对 8 邻域最小权值为 1 的地图可采纳且一致)
h_start = octile_heuristic(start_pos(1), start_pos(2), goal_pos(1), goal_pos(2));
g_score(start_idx) = 0;
f_score(start_idx) = heuristic_weight * h_start;
in_open(start_idx) = true;

found = false;
expanded_count = 0;

while any(in_open)
    % 从 Open List 中选取 f_score 最小的节点 (若 f 相等，优先选 g 较大即更接近终点的)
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

    if curr_idx == goal_idx
        found = true;
        in_closed(curr_idx) = true;
        expanded_count = expanded_count + 1;
        break;
    end

    in_open(curr_idx)   = false;
    in_closed(curr_idx) = true;
    expanded_count = expanded_count + 1;

    [cr, cc] = ind2sub([rows, cols], curr_idx);

    % 遍历 8 个邻居
    for k = 1:8
        dr = dirs(k, 1);
        dc = dirs(k, 2);
        step_len = dirs(k, 3);

        nr = cr + dr;
        nc = cc + dc;

        % 越界检测
        if nr < 1 || nr > rows || nc < 1 || nc > cols
            continue;
        end

        % 障碍检测
        if obstacle_grid(nr, nc) > 0
            continue;
        end

        % 防穿角约束：斜向移动时，相邻两个正交栅格不能有障碍物
        if dr ~= 0 && dc ~= 0
            if obstacle_grid(cr + dr, cc) > 0 || obstacle_grid(cr, cc + dc) > 0
                continue;
            end
        end

        next_idx = sub2ind([rows, cols], nr, nc);
        if in_closed(next_idx)
            continue;
        end

        % 边权 = 几何步长 * 两端点通行代价系数的均值
        edge_weight = 0.5 * (cost_map(cr, cc) + cost_map(nr, nc));
        tentative_g = g_score(curr_idx) + step_len * edge_weight;

        if tentative_g < g_score(next_idx)
            parent(next_idx)  = curr_idx;
            g_score(next_idx) = tentative_g;
            h_val = octile_heuristic(nr, nc, goal_pos(1), goal_pos(2));
            f_score(next_idx) = tentative_g + heuristic_weight * h_val;
            in_open(next_idx) = true;
        end
    end
end

elapsed_ms = toc(t_start) * 1000;

% 回溯路径
path = [];
euclidean_len = 0;
turns = 0;
total_cost = inf;

if found
    idx_list = goal_idx;
    curr = goal_idx;
    while curr ~= start_idx
        curr = parent(curr);
        idx_list(end+1) = curr; %#ok<AGROW>
    end
    idx_list = fliplr(idx_list);
    [pr, pc] = ind2sub([rows, cols], idx_list(:));
    path = [pr, pc];
    total_cost = g_score(goal_idx);

    % 计算几何路径长度与转向次数
    diffs = diff(path, 1, 1);
    euclidean_len = sum(hypot(diffs(:,1), diffs(:,2)));
    if size(diffs, 1) >= 2
        for i = 2:size(diffs, 1)
            if any(diffs(i, :) ~= diffs(i-1, :))
                turns = turns + 1;
            end
        end
    end
end

result.found          = found;
result.path           = path;
result.total_cost     = total_cost;
result.euclidean_len  = euclidean_len;
result.expanded_count = expanded_count;
result.closed_mask    = reshape(in_closed, rows, cols);
result.turns          = turns;
result.elapsed_ms     = elapsed_ms;
end

function h = octile_heuristic(r1, c1, r2, c2)
% OCTILE_HEURISTIC 8 邻域对角线距离 (Octile Distance)
dx = abs(r1 - r2);
dy = abs(c1 - c2);
h = (dx + dy) + (sqrt(2) - 2) * min(dx, dy);
end
