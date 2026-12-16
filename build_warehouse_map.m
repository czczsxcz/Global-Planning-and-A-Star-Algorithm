function env = build_warehouse_map()
% BUILD_WAREHOUSE_MAP 构建 30x30 智能仓储 AGV 全局路径规划地图
%   每格代表 1m x 1m
%   env.grid      : 0=自由通行, 1=静态货架障碍, 2=临时维修围挡障碍
%   env.cost_map  : 通行代价权重矩阵 (默认 1.0, 人机混行减速区为 2.8)
%   env.start     : [row, col] 起点 (装货/充电区)
%   env.goal      : [row, col] 终点 (分拣/出库口)

rows = 30;
cols = 30;

grid = zeros(rows, cols);
cost_map = ones(rows, cols);

% 1. 仓库外围墙体保留可通行内部，仅在内部布置多排货架 (障碍值 = 1)
% 下半区 4 排货架 (第 5~11 行)
shelf_cols_bottom = [5:7, 11:13, 17:19, 23:25];
for c = shelf_cols_bottom
    grid(5:11, c) = 1;
end

% 中间横向分拣台/立柱区 (第 15~16 行)
grid(15:16, 4:10)  = 1;
grid(15:16, 14:21) = 1;
grid(15:16, 25:27) = 1;

% 上半区 4 排货架 (第 20~26 行)
shelf_cols_top = [4:6, 10:12, 16:18, 22:24];
for c = shelf_cols_top
    grid(20:26, c) = 1;
end

% 2. 临时维修围挡 / 堆货阻断 (障碍值 = 2)
% 阻断中间主干道的一处关键通道，迫使 AGV 进行全局绕行
grid(12:14, 14:16) = 2;
grid(17:19, 21:22) = 2;
grid(6:8, 14:16)   = 2;

% 3. 人机混行减速区 / 湿滑地面 (可通行，但代价权重为 2.8)
% 位于中左侧通道与右上过渡区，模拟需低速谨慎通行的区域
slow_zone = false(rows, cols);
slow_zone(12:14, 7:13)  = true;
slow_zone(17:19, 13:20) = true;
slow_zone(27:29, 15:23) = true;
% 确保减速区仅覆盖非障碍栅格
slow_zone(grid > 0) = false;
cost_map(slow_zone) = 2.8;

% 4. 起点与终点 [row, col]
start_pos = [2, 2];
goal_pos  = [28, 28];

% 确保起点和终点无障碍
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
