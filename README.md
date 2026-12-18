# Global Planning and A* Algorithm

基于 **MATLAB** 实现的智能仓储 AGV（自动导引车）全局路径规划仿真项目。本项目在包含**静态货架**、**临时维修围挡**与**人机混行减速区**的二维加权栅格地图中，完整实现了 8 邻域加权 **A\*** 算法与**防穿角约束（No Corner Cutting）**，并从搜索过程、队列演化、路径策略与搜索空间多个维度，系统对比了 **代价感知 A\***、**仅最短几何距离 A\*** 与 **Dijkstra（$h=0$）** 三种规划方案。

---

## 1. 问题建模与环境设计

将自动化物流仓库抽象为 $30\text{ m} \times 30\text{ m}$ 的二维栅格地图（分辨率 $1\text{ m/格}$），AGV 从左下角装货/充电区出发，规划无碰撞且综合代价最优的全局路径抵达右上角分拣/出库口。地图包含三类典型区域：

- **静态货架区**：多排货架与中间分拣台（不可通行硬障碍）；
- **临时维修围挡**：阻断中段主干道，迫使规划器从全局重新寻找绕行路线；
- **人机混行减速区**：可通行但需低速谨慎行驶，赋予更高的通行代价权重，使算法在“几何距离更短”与“通行更顺畅”之间进行全局权衡。

![智能仓储全局栅格地图布置与局部栅格代价属性示意](figures/fig1_warehouse_map.png)

---

## 2. 算法流程与核心机制

### 2.1 规划流程
系统拆分为环境建模、A\* 启发式搜索、防穿角与代价更新、路径回溯与对比可视化四个环节：

![AGV 全局路径规划模块流程示意图](figures/fig2_workflow.png)

### 2.2 八邻域扩展与防穿角约束
采用 8 邻域搜索与 **Octile（对角线）启发函数**，在满足可采纳性与一致性的前提下保证全局最优性。针对斜向移动容易擦碰货架棱角的问题，引入防穿角约束：当对角线移动相邻的两个正交栅格中存在任意障碍物时，禁止该斜向扩展。

![八邻域候选移动方向与障碍拐角处的防穿角判断示意图](figures/fig3_corner_constraint.png)

---

## 3. 搜索过程可视化分析

### 3.1 A\* 搜索三阶段快照
记录算法运行期间每一步的已探索集合（Closed List，浅蓝）与待探索前沿（Open List，浅橙），抽取前期、中期绕行与抵达终点三个阶段：

![A* 算法搜索过程的三个阶段快照](figures/fig4_search_stages.png)

### 3.2 A\* 与 Dijkstra 演化曲线对比
将启发权重设为 `0` 退化为 Dijkstra 算法进行对照。可以看到，借助启发函数的方向引导，A\* 在打通右侧畅通通道后迅速收敛至终点，避免了 Dijkstra 在无关区域的反复扩散：

![A* 与 Dijkstra 在搜索过程中的逼近趋势及队列规模演化对比](figures/fig5_search_curves.png)

---

## 4. 仿真结果与局部剖析

### 4.1 三种方案全局对比
- **搜索效率**：相比 Dijkstra，A\* 在获得相同全局最优代价的前提下，搜索空间大幅缩减（扩展节点减少超过一半）；
- **代价权衡**：相比仅追求最短几何距离的方案，代价感知 A\* 主动绕开维修围挡与两片人机减速区，沿右侧畅通通道抵达出库口，综合通行代价显著降低且拐弯更少。

![代价感知 A*、仅最短距离 A* 与 Dijkstra 搜索空间全局对比](figures/fig6_result_comparison.png)

### 4.2 绕行减速区与防穿角局部放大
放大仓库中段可以看到，代价感知路线全程避开了两片高代价减速区，且在货架拐角处先直行留出余量再转向，防穿角约束有效避免了对障碍物尖角的斜穿。

![仓库中段绕行减速区与货架拐角防穿角局部对比剖析](figures/fig7_detour_closeup.png)

---

## 5. 仓库目录结构

```text
.
├── build_warehouse_map.m        # 30×30 智能仓储地图、障碍与减速区代价矩阵建模
├── astar_search.m               # 8 邻域加权 A* 核心算法（支持防穿角与 Dijkstra 退化）
├── main_agv_planning.m          # 主仿真脚本：运行三种方案对比、打印指标并导出总览图
├── generate_homework_figures.m  # 过程快照、演化曲线与局部剖析插图导出脚本
├── animate_agv_planning.m       # A* 搜索与 AGV 行驶动态模拟脚本
├── agv_astar_result.png         # 主脚本运行生成的总览对比图
├── figures/                     # 过程与结果分析高清插图（fig1 ~ fig7）
├── .gitignore
└── README.md
```

---

## 6. 运行方法

在 MATLAB 中将工作目录切换至本仓库根目录：

1. 运行主仿真对比脚本（输出命令行指标对比表并生成 `agv_astar_result.png`）：
   ```matlab
   main_agv_planning
   ```
2. 运行过程可视化脚本（在 `figures/` 下生成全部过程快照、曲线与局部剖析图）：
   ```matlab
   generate_homework_figures
   ```

---

## 7. 参考文献

1. Hart P E, Nilsson N J, Raphael B. *A formal basis for the heuristic determination of minimum cost paths*. IEEE Transactions on Systems Science and Cybernetics, 1968, 4(2): 100-107.
2. LaValle S M. *Planning Algorithms*. Cambridge University Press, 2006.
3. MathWorks. *Navigation Toolbox: Path Planning using A\* Algorithm*. https://www.mathworks.com/help/nav/
