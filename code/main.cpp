#include <iostream>
#include <vector>
#include <algorithm>
#include <climits>
#include <map>
#include <iomanip>

using namespace std;

// 数据结构
// 节点
struct Node
{
    int id;
    int capacity; // 总GPU数量
    int used_gpu; // 被使用的GPU数量

    Node(int _id = 0, int _cap = 0) : id(_id), capacity(_cap), used_gpu(0) {}

    // 判断是否超载
    bool isOverloaded() const
    {
        return used_gpu > capacity;
    }
    // 获取超载量
    int getOverflow() const
    {
        return used_gpu - capacity;
    }
};
// 任务点
struct Task
{
    int id;
    int start_node;
    int demand; // 需要的GPU数量

    int end_node;
    long long migration_cost; // 迁移该任务产生的成本

    int sim_curr_node; // 在附加要求中，当前时间步所在的节点
    bool sim_finished; // 在附加要求中，是否已经到达目标节点

    Task(int _id = 0, int _start = 0, int _dem = 0)
        : id(_id), start_node(_start), demand(_dem),
          end_node(_start), migration_cost(0),
          sim_curr_node(_start), sim_finished(false) {}
};

// 移动日志
struct Log
{
    int time, tid, u, v;
};
// 全局变量
int N, M, T;
vector<Node> nodes;
vector<Task> tasks;
vector<Log> logs;
int time_steps;

// 图的邻接信息
// adj_cost:两点间迁移一个需要一个单GPU的任务的迁移成本
// adj_bw:两点间的带宽容量
// dist:Floyd计算出的最短路径成本
// next_hop:Floyd计算出的路径路由表(从i去j)
vector<vector<int>> adj_cost;
vector<vector<int>> adj_bw;
vector<vector<long long>> dist_matrix;
vector<vector<int>> next_hop;

const long long INF = LLONG_MAX / 2;

// 核心算法

// Floyd算法得到每两点之间的最短路，复杂度为O(n^3) 因节点数量级足够小，在这里适用
void Floyd()
{
    dist_matrix.assign(N + 1, vector<long long>(N + 1, INF));
    next_hop.assign(N + 1, vector<int>(N + 1, 0));

    for (int i = 1; i <= N; i++)
    {
        dist_matrix[i][i] = 0;
        for (int j = 1; j <= N; j++)
        {
            if (adj_cost[i][j] != -1)
            {
                dist_matrix[i][j] = adj_cost[i][j];
                next_hop[i][j] = j;
            }
        }
    }

    // 更新最短路
    for (int k = 1; k <= N; k++)
    {
        for (int i = 1; i <= N; i++)
        {
            for (int j = 1; j <= N; j++)
            {
                if (dist_matrix[i][k] + dist_matrix[k][j] < dist_matrix[i][j])
                {
                    dist_matrix[i][j] = dist_matrix[i][k] + dist_matrix[k][j];
                    next_hop[i][j] = next_hop[i][k]; // 这里从i到j要先从i到k，原先从i到j的下一步变成从i到k的下一步
                }
            }
        }
    }
}
// 解决基本要求
void Part1()
{
    // 初始化
    for (int i = 1; i <= N; i++)
        nodes[i].used_gpu = 0;
    for (auto &t : tasks)
    {
        // 每个任务初始在start_node中
        t.end_node = t.start_node;
        nodes[t.start_node].used_gpu += t.demand;
        t.migration_cost = 0;
    }

    // 贪心迭代
    bool overloaded = true;
    while (overloaded)
    {
        overloaded = false;

        // 遍历所有节点，找到超载最严重的节点
        int worst_node_idx = -1;
        int max_overflow = 0;
        for (int i = 1; i <= N; i++)
        {
            if (nodes[i].isOverloaded())
            {
                overloaded = true;
                if (nodes[i].getOverflow() > max_overflow)
                {
                    max_overflow = nodes[i].getOverflow();
                    worst_node_idx = i;
                }
            }
        }

        if (!overloaded)
            break; // 不超载说明当前情况符合基本要求

        // 从选出的节点中选择一个任务进行迁移，基本要求中不需要考虑迁移成本和带宽，直接选择该节点中的第一个任务进行迁移
        int best_task_idx = -1;
        int best_target_node = -1;
        int max_demand = -1;

        // 遍历该节点上的所有任务
        for (int i = 0; i < T; i++)
        {
            if (tasks[i].end_node == worst_node_idx)
            {
                // 尝试所有可能的接收节点
                for (int target = 1; target <= N; target++)
                {
                    if (target == worst_node_idx)
                        continue;

                    // 连通性检查(检查是否能和目标节点进行转移)
                    if (dist_matrix[worst_node_idx][target] == INF)
                        continue;

                    // 容量检查 (检查目标节点剩余空间是否足够)
                    if (nodes[target].used_gpu + tasks[i].demand <= nodes[target].capacity)
                    {

                        // 策略：取demand最大的合法任务
                        if (tasks[i].demand > max_demand)
                        {
                            max_demand = tasks[i].demand;
                            best_task_idx = i;
                            best_target_node = target;
                        }
                    }
                }
            }
        }

        // 进行迁移
        if (best_task_idx != -1)
        {
            tasks[best_task_idx].end_node = best_target_node;
            nodes[worst_node_idx].used_gpu -= tasks[best_task_idx].demand;
            nodes[best_target_node].used_gpu += tasks[best_task_idx].demand;
        }
        else
        {
            // 如果出现一个节点的过载无法解决，即找不到best_task，结束迁移防止死循环
            break;
        }
    }
}
// 解决高级要求
void Part2()
{
    // 初始化
    for (int i = 1; i <= N; i++)
        nodes[i].used_gpu = 0;
    for (auto &t : tasks)
    {
        // 每个任务初始在start_node中
        t.end_node = t.start_node;
        nodes[t.start_node].used_gpu += t.demand;
        t.migration_cost = 0;
    }

    // 贪心迭代
    bool overloaded = true;
    while (overloaded)
    {
        overloaded = false;

        // 遍历所有节点，找到超载最严重的节点
        int worst_node_idx = -1;
        int max_overflow = 0;
        for (int i = 1; i <= N; i++)
        {
            if (nodes[i].isOverloaded())
            {
                overloaded = true;
                if (nodes[i].getOverflow() > max_overflow)
                {
                    max_overflow = nodes[i].getOverflow();
                    worst_node_idx = i;
                }
            }
        }

        if (!overloaded)
            break; // 不超载说明当前情况符合基本要求

        // 从选出的节点中选择一个任务进行迁移，要求是移动该该任务对整体迁移成本的影响最小，即adj_cost*demand最小
        int best_task_idx = -1;
        int best_target_node = -1;
        long long min_cost = INF;

        // 遍历该节点上的所有任务
        for (int i = 0; i < T; i++)
        {
            if (tasks[i].end_node == worst_node_idx)
            {

                // 尝试所有可能的接收节点
                for (int target = 1; target <= N; target++)
                {
                    if (target == worst_node_idx)
                        continue;

                    // 连通性检查(检查是否能和目标节点进行转移)
                    if (dist_matrix[worst_node_idx][target] == INF)
                        continue;

                    // 容量检查 (检查目标节点剩余空间是否足够)
                    if (nodes[target].used_gpu + tasks[i].demand <= nodes[target].capacity)
                    {

                        // 成本计算 (高级要求与基础要求的不同)：贪心策略总是希望每次迁移对整体迁移成本的影响最小，所以应该选择成本最小的合法任务
                        // 计算当前任务从起点到新终点的迁移成本
                        long long current_cost = dist_matrix[tasks[i].start_node][target] * tasks[i].demand;
                        // 策略：取成本最小的任务。如果成本一样，取demand大的（这里与基础要求类似，起到快速完成降载的效果）
                        if (current_cost < min_cost)
                        {
                            min_cost = current_cost;
                            best_task_idx = i;
                            best_target_node = target;
                        }
                        else if (current_cost == min_cost)
                        {
                            if (best_task_idx != -1 && tasks[i].demand > tasks[best_task_idx].demand)
                            {
                                best_task_idx = i;
                                best_target_node = target;
                            }
                        }
                    }
                }
            }
        }

        // 进行迁移
        if (best_task_idx != -1)
        {
            tasks[best_task_idx].end_node = best_target_node;
            nodes[worst_node_idx].used_gpu -= tasks[best_task_idx].demand;
            nodes[best_target_node].used_gpu += tasks[best_task_idx].demand;
        }
        else
        {
            // 如果出现一个节点的过载无法解决，即找不到best_task，结束迁移防止死循环
            break;
        }
    }

    // 计算最终各个任务的迁移成本
    for (auto &t : tasks)
    {
        if (t.start_node != t.end_node)
            t.migration_cost = dist_matrix[t.start_node][t.end_node] * t.demand;
        else
            t.migration_cost = 0;
    }
}

// 解决附加要求
// 这里的贪心策略与高级要求中完全一致，都是选取最优路径，如果最优路径拥堵，直接停下等待
long long Part31()
{
    long long total_real_cost = 0;
    // 基于高级要求的基础上完成
    // 这里模拟时间步来进行迁移，每个时间步迁移前要检查当前链路是否达到带宽上限
    //  重置模拟状态
    int finished_count = 0;
    for (auto &t : tasks)
    {
        t.sim_curr_node = t.start_node;
        t.sim_finished = (t.start_node == t.end_node);
        if (t.sim_finished)
            finished_count++;
    }
    // 时间步循环
    while (finished_count < T)
    {
        time_steps++;

        // 记录本时间轮次各边的占用量 (无向边->边上被占用的带宽）
        // 因为是无向图这里统一使用pair<min, max>做key，防止出现pair<u,v>和pair<v,u>的重复计数以及缺漏
        map<pair<int, int>, int> link_usage;

        for (auto &t : tasks)
        {
            if (t.sim_finished)
                continue;

            // 任务t当前所在节点
            int u = t.sim_curr_node;
            int target = t.end_node;

            // 查路由表
            int v = next_hop[u][target];

            // 检查带宽
            int u_key = min(u, v);
            int v_key = max(u, v);
            int limit = adj_bw[u][v];

            if (link_usage[{u_key, v_key}] < limit)
            {
                // 带宽足够，将任务t通过u-v进行移动
                link_usage[{u_key, v_key}]++;
                logs.push_back({time_steps, t.id, u, v});                // 加入移动日志
                total_real_cost += (long long)adj_cost[u][v] * t.demand; // 累加实际迁移成本

                t.sim_curr_node = v;
                if (t.sim_curr_node == target)
                {
                    t.sim_finished = true;
                    finished_count++;
                }
            }
            else
            {
                // 拥堵，原地等待
            }
        }

        if (time_steps > 5000)
            break; // 防止死锁，陷入死循环
    }

    return total_real_cost;
}

// 这里是另外一种策略，用部分迁移成本的增加尝试减少时间轮次
long long Part32()
{
    long long total_real_cost = 0;
    // 基于高级要求的基础上完成
    // 这里模拟时间步来进行迁移，每个时间步迁移前要检查当前链路是否达到带宽上限
    // 重置模拟状态
    int finished_count = 0;
    for (auto &t : tasks)
    {
        t.sim_curr_node = t.start_node;
        t.sim_finished = (t.start_node == t.end_node);
        if (t.sim_finished)
            finished_count++;
    }

    // 时间步循环
    while (finished_count < T)
    {
        time_steps++;

        // 记录本时间轮次各边的占用量 (无向边->边上被占用的带宽）
        // 因为是无向图这里统一使用pair<min, max>做key，防止出现pair<u,v>和pair<v,u>的重复计数以及缺漏
        map<pair<int, int>, int> link_usage;

        for (auto &t : tasks)
        {
            if (t.sim_finished)
                continue;

            // 任务t当前所在节点
            int u = t.sim_curr_node;
            int target = t.end_node;
            // 要求下一跳满足以下两点：
            // 1、<u,v>有带宽；
            // 2、v能够到达u的target
            // v是在u的邻接节点中满足上述条件的最近节点，是一个相对最近点
            // 只有不存在这样的v时才进行等待，用部分迁移成本换取可能的时间轮次的减少
            int best_v = -1;
            long long min_estimated_cost = INF;

            // 遍历所有可能的下一跳节点v
            for (int v = 1; v <= N; v++)
            {
                // 必须是邻居（有边相连）
                if (adj_cost[u][v] == -1)
                    continue;

                //<u,v>必须有剩余带宽
                int u_key = min(u, v);
                int v_key = max(u, v);
                if (link_usage[{u_key, v_key}] >= adj_bw[u][v])
                    continue;

                // 计算代价 = (u到v的成本) + (v到终点的最短路成本)
                if (dist_matrix[v][target] == INF)
                    continue; // 无法到达终点，跳过

                long long current_cost = adj_cost[u][v] + dist_matrix[v][target];

                // 贪心选择代价最小的可用邻居
                if (current_cost < min_estimated_cost)
                {
                    min_estimated_cost = current_cost;
                    best_v = v;
                }
            }

            if (best_v != -1)
            {
                // 找到了可用的下一跳（可能是最优路，也可能是绕路）
                int u_key = min(u, best_v);
                int v_key = max(u, best_v);

                link_usage[{u_key, v_key}]++;
                logs.push_back({time_steps, t.id, u, best_v});
                total_real_cost += (long long)adj_cost[u][best_v] * t.demand;

                t.sim_curr_node = best_v;
                if (t.sim_curr_node == target)
                {
                    t.sim_finished = true;
                    finished_count++;
                }
            }
            else
            {
                // 所有能走的邻居都堵死了，只能原地等待
                // 不做任何操作，下一轮时间步再试
            }
        }

        if (time_steps > 5000)
            break;
    }

    return total_real_cost;
}

// 整体逻辑拼接和输出
int main()
{
    ios_base::sync_with_stdio(false);
    cin.tie(NULL);

    if (!(cin >> N >> M >> T))
        return 0;

    nodes.resize(N + 1);
    for (int i = 1; i <= N; i++)
    {
        int id, cap;
        cin >> id >> cap;
        nodes[id] = Node(id, cap);
    }

    // 建图
    adj_cost.assign(N + 1, vector<int>(N + 1, -1));
    adj_bw.assign(N + 1, vector<int>(N + 1, 0));

    for (int i = 0; i < M; i++)
    {
        int u, v, c, b;
        cin >> u >> v >> c >> b;
        adj_cost[u][v] = adj_cost[v][u] = c;
        adj_bw[u][v] = adj_bw[v][u] = b;
    }

    tasks.resize(T);
    for (int i = 0; i < T; i++)
    {
        cin >> tasks[i].id >> tasks[i].start_node >> tasks[i].demand;
    }

    Floyd();

    // 基础要求
    Part1();

    cout << "\nBasic Requirement\n";
    // 输出1：task_id start_node end_node（T行）
    for (const auto &t : tasks)
    {
        cout << t.id << " " << t.start_node << " " << t.end_node << "\n";
    }

    // 输出2：node_id final_load（N行）
    vector<int> basic_final_loads(N + 1, 0);
    for (const auto &t : tasks)
        basic_final_loads[t.end_node] += t.demand;

    for (int i = 1; i <= N; i++)
    {
        cout << nodes[i].id << " " << basic_final_loads[i] << "\n";
    }

    // 高级要求
    Part2();
    cout << "\nAdvanced Requirement\n";
    // 输出1 task_id start_node end_node migration_cost（T行）
    for (const auto &t : tasks)
    {
        cout << t.id << " " << t.start_node << " " << t.end_node << " " << t.migration_cost << "\n";
    }
    // 输出2：node_id final_load（N行）
    vector<int> advanced_final_loads(N + 1, 0);
    for (const auto &t : tasks)
        advanced_final_loads[t.end_node] += t.demand;

    for (int i = 1; i <= N; i++)
    {
        cout << nodes[i].id << " " << advanced_final_loads[i] << "\n";
    }
    // 输出3：total_migration_cost
    long long total_migration_cost = 0;
    for (const auto &t : tasks)
        total_migration_cost += t.migration_cost;
    cout << total_migration_cost << "\n";

    // 附加要求
    // 对于附加要求，这里基于高级要求，采取了两种不同的策略，便于进行分析
    cout << "\nAdditional Requirement";

    // 策略一
    cout << "\n[Strategy 1: Additional Requirement Totally Base on Advanced Requirement]\n";
    time_steps = 0;
    long long Basic_real_migration_cost = Part31();
    // 输出的是加入带宽限制后的日志
    //  输出1：time_steps Basic_real_migration_cost
    cout << time_steps << " " << Basic_real_migration_cost << endl;
    // 输出2：time_step task_id from_node to_node
    for (const auto &l : logs)
    {
        cout << l.time << " " << l.tid << " " << l.u << " " << l.v << endl;
    }

    // 策略二
    cout << "\n[Strategy 2: Additional Requirement A Little Differently]\n";
    time_steps = 0;
    logs.clear();
    long long Diff_real_migration_cost = Part32();
    // 输出格式与31相同
    cout << time_steps << " " << Diff_real_migration_cost << endl;
    for (const auto &l : logs)
    {
        cout << l.time << " " << l.tid << " " << l.u << " " << l.v << endl;
    }
}