function result = astar_search(obstacle_grid, cost_map, start_pos, goal_pos, heuristic_weight)
if nargin < 5
    heuristic_weight = 1.0;
end

t_start = tic;

[rows, cols] = size(obstacle_grid);
num_nodes = rows * cols;

start_idx = sub2ind([rows, cols], start_pos(1), start_pos(2));
goal_idx  = sub2ind([rows, cols], goal_pos(1), goal_pos(2));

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

h_start = octile_heuristic(start_pos(1), start_pos(2), goal_pos(1), goal_pos(2));
g_score(start_idx) = 0;
f_score(start_idx) = heuristic_weight * h_start;
in_open(start_idx) = true;

found = false;
expanded_count = 0;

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

    for k = 1:8
        dr = dirs(k, 1);
        dc = dirs(k, 2);
        step_len = dirs(k, 3);

        nr = cr + dr;
        nc = cc + dc;

        if nr < 1 || nr > rows || nc < 1 || nc > cols
            continue;
        end
        if obstacle_grid(nr, nc) > 0
            continue;
        end

        % 防穿角
        if dr ~= 0 && dc ~= 0
            if obstacle_grid(cr + dr, cc) > 0 || obstacle_grid(cr, cc + dc) > 0
                continue;
            end
        end

        next_idx = sub2ind([rows, cols], nr, nc);
        if in_closed(next_idx)
            continue;
        end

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
dx = abs(r1 - r2);
dy = abs(c1 - c2);
h = (dx + dy) + (sqrt(2) - 2) * min(dx, dy);
end
