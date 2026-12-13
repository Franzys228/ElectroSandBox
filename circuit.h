#pragma once
#include "catalog.h"
#include <optional>
#include <vector>
#include <string>

enum class Type { Resistor, VoltageSource, Wire, Capacitor, Inductor };
enum class State { Working, Open, Short };
struct Component {
    std::string name;
    Type type = Type::Resistor;
    int from = 0, to = 0;
    double value = 0;
    double seriesR = 0, leakage = 0; // leakage conductance, S
    std::optional<PartSpec> spec;
    // State variables from the previous accepted time step.
    double memory = 0; // capacitor voltage or inductor current
    double temperature = 25, damage = 0;
    State state = State::Working;
    bool overloaded = false;
};
struct Result {
    std::vector<double> potentials, currents, voltages, powers, memory;
    std::vector<int> groups;
    double residual = 0;
};
class Circuit {
    int nodes;
    std::vector<Component> elements;
public:
    explicit Circuit(int n);
    void add(Component c);
    Result solve(double h = 0) const;
    std::vector<Component>& getComponents() { return elements; }
    const std::vector<Component>& getComponents() const { return elements; }
    void fail(const std::string& name, State state);
};
const char* stateName(State s);
