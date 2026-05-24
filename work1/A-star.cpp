#include <iostream>
#include <queue>
#include <vector>
#include <cmath>
#include <unordered_set>
#include <functional>
 
// 节点结构
struct Node {
    int x, y;        // 坐标
    double g, h, f;  // 代价函数
    Node* parent;    // 父节点
    
    Node(int x, int y) : x(x), y(y), g(INFINITY), h(0), f(INFINITY), parent(nullptr) {} // 构造函数，初始化g和f为无穷大
    
    // 重载<运算符用于优先队列
    bool operator<(const Node& other) const {
        return f > other.f; // 最小堆
    }
};
 
// 启发函数：曼哈顿距离
double heuristic(const Node& a, const Node& b) {
    return abs(a.x - b.x) + abs(a.y - b.y);
}
 
/**
 * @addtogroup
 * @param start 起点节点
 * @param goal 目标节点
 * @param grid 网格地图
 * @return 从起点到目标的路径（节点指针列表）

*/
std::vector<Node*> aStar(Node& start, Node& goal, std::vector<std::vector<Node>>& grid) {
    // 优先队列（最小堆）
    std::priority_queue<Node*> openSet;
    
    // 已访问集合
    std::unordered_set<Node*> closedSet;
    
    // 初始化起点
    start.g = 0;
    start.h = heuristic(start, goal);
    start.f = start.g + start.h;
    openSet.push(&start);
    
    while (!openSet.empty()) {
        // 获取f值最小的节点
        Node* current = openSet.top();
        openSet.pop();
        
        // 到达目标
        if (current->x == goal.x && current->y == goal.y) {
            // 重建路径
            std::vector<Node*> path;
            Node* node = current;
            while (node != nullptr) {
                path.push_back(node);
                node = node->parent;
            }
            std::reverse(path.begin(), path.end());
            return path;
        }
        
        closedSet.insert(current);
        
        // 检查邻居（4方向）
        const int dx[] = {0, 1, 0, -1};
        const int dy[] = {1, 0, -1, 0};
        
        for (int i = 0; i < 4; ++i) {
            int nx = current->x + dx[i];
            int ny = current->y + dy[i];
            
            // 边界检查
            if (nx < 0 || nx >= grid.size() || ny < 0 || ny >= grid[0].size()) {
                continue;
            }
            
            Node* neighbor = &grid[nx][ny];
            
            // 跳过已访问节点
            if (closedSet.find(neighbor) != closedSet.end()) {
                continue;
            }
            
            // 计算临时g值
            double tentativeG = current->g + 1; // 假设每步代价为1
            
            // 发现更优路径
            if (tentativeG < neighbor->g) {
                neighbor->parent = current;
                neighbor->g = tentativeG;
                neighbor->h = heuristic(*neighbor, goal);
                neighbor->f = neighbor->g + neighbor->h;
                
                // 如果不在开放集中，则加入
                // 注意：实际实现中需要更高效的方式检查节点是否在开放集中
                openSet.push(neighbor);
            }
        }
    }
    
    return {}; // 未找到路径
}
 
int main() {
    // 创建5x5网格
    std::vector<std::vector<Node>> grid(5, std::vector<Node>(5, Node(0, 0)));
    for (int i = 0; i < 5; ++i) {
        for (int j = 0; j < 5; ++j) {
            grid[i][j] = Node(i, j);
        }
    }
    
    // 设置起点和终点
    Node& start = grid[0][0];
    Node& goal = grid[4][4];
    
    // 运行A*算法
    std::vector<Node*> path = aStar(start, goal, grid);

    // 输出路径
    std::cout << "A*算法找到的路径：" << std::endl;
    for (Node* node : path) {
        std::cout << "(" << node->x << ", " << node->y << ") ";
    }
    std::cout << std::endl;
    
    return 0;
}