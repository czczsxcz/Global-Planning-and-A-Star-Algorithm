function env = build_warehouse_map()
rows = 30;
cols = 30;

grid = zeros(rows, cols);
cost_map = ones(rows, cols);

% 静态货架
shelf_cols_bottom = [5:7, 11:13, 17:19, 23:25];
for c = shelf_cols_bottom
    grid(5:11, c) = 1;
end

grid(15:16, 4:10)  = 1;
grid(15:16, 14:21) = 1;
grid(15:16, 25:27) = 1;

shelf_cols_top = [4:6, 10:12, 16:18, 22:24];
for c = shelf_cols_top
    grid(20:26, c) = 1;
end

% 临时围挡
grid(12:14, 14:16) = 2;
grid(17:19, 21:22) = 2;
grid(6:8, 14:16)   = 2;

% 人机减速区
slow_zone = false(rows, cols);
slow_zone(12:14, 7:13)  = true;
slow_zone(17:19, 13:20) = true;
slow_zone(27:29, 15:23) = true;
slow_zone(grid > 0) = false;
cost_map(slow_zone) = 2.8;

start_pos = [2, 2];
goal_pos  = [28, 28];
grid(start_pos(1), start_pos(2)) = 0;
grid(goal_pos(1), goal_pos(2))   = 0;

env.rows      = rows;
env.cols      = cols;
env.grid      = grid;
env.cost_map  = cost_map;
env.slow_zone = slow_zone;
env.start     = start_pos;
env.goal      = goal_pos;
end
