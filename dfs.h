#pragma once
#include <vector>
#include <stack>
inline std::vector<int> findComponents(const std::vector<std::vector<int>>& graph) {
    std::vector<int> component(graph.size(), -1);
    int id = 0;
    for (int i = 0; i < static_cast<int>(graph.size()); ++i) {
        if (component[i] != -1) continue;
        std::stack<int> s;
        s.push(i); component[i] = id;
        while (!s.empty()) {
            int v = s.top(); s.pop();
            for (int u : graph[v]) if (component[u] == -1) {
                component[u] = id; s.push(u);
            }
        }
        ++id;
    }
    return component;
}
