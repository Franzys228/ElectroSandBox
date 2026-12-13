#include "circuit.h"
#include "gauss.h"
#include "dsu.h"
#include "dfs.h"
#include <cmath>
#include <limits>
#include <algorithm>
#include <stdexcept>
using namespace std;

const char* stateName(State s) {
    if (s == State::Open) return "OPEN";
    if (s == State::Short) return "SHORT";
    return "WORKING";
}
Circuit::Circuit(int n) : nodes(n) {
    if (n < 1 || n > 500) throw runtime_error("Количество узлов должно быть от 1 до 500");
}
void Circuit::add(Component c) {
    if (c.from < 0 || c.from >= nodes || c.to < 0 || c.to >= nodes)
        throw runtime_error("Неверный узел: " + c.name);
    for (const auto& e : elements) if (e.name == c.name) throw runtime_error("Повтор имени: " + c.name);
    if (!isfinite(c.value) || !isfinite(c.seriesR) || !isfinite(c.leakage) ||
        c.seriesR < 0 || c.leakage < 0) throw runtime_error("Неверный параметр: " + c.name);
    if ((c.type == Type::Resistor || c.type == Type::Capacitor || c.type == Type::Inductor) && c.value <= 0)
        throw runtime_error("Номинал должен быть положительным: " + c.name);
    elements.push_back(c);
}
void Circuit::fail(const string& name, State state) {
    for (auto& c : elements) if (c.name == name) {
        if (c.state != State::Working) throw runtime_error("Компонент уже отказал: " + name);
        c.state = state; c.memory = 0; c.overloaded = false;
        return;
    }
    throw runtime_error("Неизвестный компонент: " + name);
}

struct Branch { double g = 0, j = 0; };
static constexpr double shortR = 0.01;
// C и L на шаге заменяем ветвью I = gU + j, память берём с прошлого шага.
static Branch equivalent(const Component& c, double h) {
    if (c.state == State::Short) return {1.0 / shortR, 0};
    if (c.state == State::Open) return {};
    if (c.type == Type::Resistor) return {1.0 / c.value, 0};
    if (c.type == Type::Capacitor) {
        if (h <= 0) throw runtime_error("Для конденсатора нужна .tran");
        double gc = c.value / h, g = gc + c.leakage;
        double d = 1 + c.seriesR * g;
        return {g / d, -gc * c.memory / d};
    }
    if (c.type == Type::Inductor) {
        if (h <= 0) throw runtime_error("Для катушки нужна .tran");
        double z = c.value / h;
        return {1 / (c.seriesR + z), z * c.memory / (c.seriesR + z)};
    }
    return {};
}
static void stamp(vector<vector<double>>& a, int i, int j, double v) {
    if (i >= 0 && j >= 0) a[i][j] += v;
}
static bool wire(const Component& c) { return c.type == Type::Wire && c.state == State::Working; }
static bool source(const Component& c) { return c.type == Type::VoltageSource && c.state == State::Working; }

Result Circuit::solve(double h) const {
    DSU dsu(nodes);
    for (const auto& c : elements) if (wire(c)) dsu.unite(c.from, c.to);
    vector<int> index(nodes, -1), mapping(nodes);
    index[dsu.find(0)] = 0;
    int count = 1;
    for (int i = 0; i < nodes; ++i) {
        int root = dsu.find(i);
        if (index[root] == -1) index[root] = count++;
        mapping[i] = index[root];
    }

    // Обрывы выкидываем из графа, иначе DFS склеит независимые куски схемы.
    vector<vector<int>> graph(count);
    for (const auto& c : elements) {
        if (c.state == State::Open) continue;
        int u = mapping[c.from], v = mapping[c.to];
        if (u != v) { graph[u].push_back(v); graph[v].push_back(u); }
    }
    vector<int> groups = findComponents(graph);
    vector<int> reference(count, -1), equation(count, -1);
    int n = 0, m = 0;
    for (int i = 0; i < count; ++i) {
        int group = groups[i];
        if (reference[group] == -1) reference[group] = i;
        else equation[i] = n++;
    }
    for (const auto& c : elements) if (source(c)) ++m;
    vector<vector<double>> a(n + m, vector<double>(n + m, 0));
    vector<double> b(n + m, 0);
    vector<Branch> branches(elements.size());
    int k = n;
    for (size_t z = 0; z < elements.size(); ++z) {
        const auto& c = elements[z];
        if (wire(c) || c.state == State::Open) continue;
        int i = equation[mapping[c.from]], j = equation[mapping[c.to]];
        if (source(c)) {
            if (mapping[c.from] == mapping[c.to] && c.seriesR == 0)
                throw runtime_error("Замкнут идеальный источник напряжения: " + c.name);
            stamp(a, i, k, 1); stamp(a, j, k, -1);
            stamp(a, k, i, 1); stamp(a, k, j, -1);
            a[k][k] -= c.seriesR;
            b[k++] = c.value;
        } else {
            Branch p = equivalent(c, h); branches[z] = p;
            if (!isfinite(p.g) || !isfinite(p.j)) throw runtime_error("Некорректная эквивалентная ветвь");
            if (i == j) continue;
            stamp(a, i, i, p.g); stamp(a, j, j, p.g);
            stamp(a, i, j, -p.g); stamp(a, j, i, -p.g);
            if (i >= 0) b[i] -= p.j;
            if (j >= 0) b[j] += p.j;
        }
    }
    vector<double> x = gauss(a, b);
    Result r;
    for (size_t i = 0; i < b.size(); ++i) {
        double sum = 0, scale = abs(b[i]);
        for (size_t j = 0; j < x.size(); ++j) {
            double term = a[i][j] * x[j]; sum += term; scale += abs(term);
        }
        if (!isfinite(sum) || !isfinite(scale)) throw runtime_error("Некорректная невязка");
        r.residual = max(r.residual, abs(sum - b[i]) / max(scale, 1e-15));
    }
    if (r.residual > 1e-7) throw runtime_error("Слишком большая масштабированная невязка");
    for (int i = 0; i < nodes; ++i) {
        int id = equation[mapping[i]];
        r.potentials.push_back(id < 0 ? 0 : x[id]);
        r.groups.push_back(groups[mapping[i]]);
    }
    k = n;
    for (size_t z = 0; z < elements.size(); ++z) {
        const auto& c = elements[z];
        double u = r.potentials[c.from] - r.potentials[c.to];
        if (r.groups[c.from] != r.groups[c.to]) u = numeric_limits<double>::quiet_NaN();
        double i = 0, p = 0, memory = c.memory;
        if (wire(c)) i = numeric_limits<double>::quiet_NaN();
        else if (c.state == State::Open) i = 0;
        else if (c.state == State::Short) { i = u / shortR; p = i*i*shortR; }
        else if (source(c)) { i = x[k++]; p = i*i*c.seriesR; }
        else {
            i = branches[z].g * u + branches[z].j;
            if (c.type == Type::Resistor) p = i*i*c.value;
            if (c.type == Type::Capacitor) {
                memory = u - i*c.seriesR;
                p = i*i*c.seriesR + memory*memory*c.leakage;
            }
            if (c.type == Type::Inductor) { memory = i; p = i*i*c.seriesR; }
        }
        if ((!wire(c) && !isfinite(i)) || !isfinite(p) || !isfinite(memory))
            throw runtime_error("Неконечный результат: " + c.name);
        r.voltages.push_back(u); r.currents.push_back(i); r.powers.push_back(p); r.memory.push_back(memory);
    }
    return r;
}
