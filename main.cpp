#include "circuit.h"
#include <iostream>
#include <iomanip>
#include <fstream>
#include <sstream>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <limits>
using namespace std;

struct Event { double time; string name; State state; };
struct Simulation {
    double step = 0, end = 0;
    vector<Event> events;
};
static double number(const string& s) {
    size_t pos = 0;
    double x = stod(s, &pos);
    if (pos != s.size() || !isfinite(x)) throw runtime_error("Invalid number: " + s);
    return x;
}
static double required(istream& row) {
    string s;
    if (!(row >> s)) throw runtime_error("Missing parameter");
    return number(s);
}
static void noExtra(istream& row) {
    string s;
    if (row >> s) throw runtime_error("Unexpected parameter: " + s);
}
static Circuit load(const string& filename, const Catalog& catalog, Simulation& sim) {
    ifstream file(filename);
    if (!file) throw runtime_error("Cannot open " + filename);
    string line;
    int nodes = 0, lineNo = 0;
    bool header = false;
    optional<Circuit> circuit;
    while (getline(file, line)) {
        ++lineNo;
        istringstream row(line.substr(0, line.find('#')));
        string name;
        if (!(row >> name)) continue;
        try {
            if (!header) {
                double x = number(name);
                if (x < 1 || x > 500 || floor(x) != x) throw runtime_error("Invalid node count");
                nodes = static_cast<int>(x);
                noExtra(row); circuit.emplace(nodes); header = true; continue;
            }
            if (name == ".tran") {
                if (sim.step != 0) throw runtime_error("Duplicate .tran");
                sim.step = required(row); sim.end = required(row);
                if (sim.step <= 0 || sim.end <= 0 || sim.end / sim.step > 1000000)
                    throw runtime_error("Invalid .tran (max 1 million steps)");
                noExtra(row); continue;
            }
            if (name == ".fail") {
                Event e; e.time = required(row);
                string mode;
                if (!(row >> e.name >> mode) || e.time < 0) throw runtime_error("Invalid .fail");
                if (mode == "open") e.state = State::Open;
                else if (mode == "short") e.state = State::Short;
                else throw runtime_error("Expected open or short");
                noExtra(row); sim.events.push_back(e); continue;
            }
            Component c; c.name = name;
            if (!(row >> c.from >> c.to)) throw runtime_error("Invalid nodes");
            switch (name[0]) {
                case 'R': c.type = Type::Resistor; break;
                case 'V': c.type = Type::VoltageSource; break;
                case 'W': c.type = Type::Wire; break;
                case 'C': c.type = Type::Capacitor; break;
                case 'L': c.type = Type::Inductor; break;
                default: throw runtime_error("Unknown component: " + name);
            }
            if (c.type != Type::Wire) {
                string param;
                if (!(row >> param)) throw runtime_error("Missing nominal");
                if (param[0] == '@') {
                    const auto& p = catalog.get(param.substr(1));
                    if (p.type != name[0]) throw runtime_error("Part type mismatch");
                    c.spec = p; c.value = p.value;
                } else c.value = number(param);
                // The optional ESR is an explicit modeling input, not catalog impedance.
                if (c.type == Type::VoltageSource || c.type == Type::Capacitor || c.type == Type::Inductor) {
                    if (row >> param) c.seriesR = number(param);
                }
                if (c.type == Type::Capacitor) {
                    if (row >> param) {
                        double leakR = number(param);
                        if (leakR < 0) throw runtime_error("Invalid leakage resistance");
                        c.leakage = leakR == 0 ? 0 : 1 / leakR;
                    }
                }
            }
            noExtra(row); circuit->add(c);
        } catch (const exception& e) {
            throw runtime_error("Line " + to_string(lineNo) + ": " + e.what());
        }
    }
    if (!circuit) throw runtime_error("Empty circuit file");
    for (const auto& c : circuit->getComponents())
        if (sim.step == 0 && (c.type == Type::Capacitor || c.type == Type::Inductor))
            throw runtime_error("Reactive components require .tran");
    for (const auto& e : sim.events) {
        if (sim.step == 0 || e.time >= sim.end) throw runtime_error(".fail must be before end of .tran");
        bool found = false;
        for (const auto& c : circuit->getComponents()) if (c.name == e.name) found = true;
        if (!found) throw runtime_error("Unknown event component: " + e.name);
    }
    stable_sort(sim.events.begin(), sim.events.end(), [](const Event& a, const Event& b) {return a.time < b.time;});
    return *circuit;
}

static void logEvent(ostream& log, double t, const string& name, const string& text, bool echo = true) {
    if (echo) cout << '[' << t << " s] " << name << ": " << text << '\n';
    log << '[' << t << " s] " << name << ": " << text << '\n';
}
static void saveRows(ostream& out, const Circuit& circuit, const Result& r, double t) {
    const auto& a = circuit.getComponents();
    for (size_t i = 0; i < a.size(); ++i) {
        const auto& c = a[i];
        out << t << ',' << c.name << ',' << r.voltages[i] << ',' << r.currents[i] << ','
            << r.powers[i] << ',' << c.temperature << ',' << c.damage << ',' << stateName(c.state)
            << ',' << (c.overloaded ? 1 : 0) << ',' << r.residual << '\n';
    }
}
static void printResult(const Circuit& circuit, const Result& r) {
    cout << "\nNODE POTENTIALS (relative to local reference)\n";
    for (size_t i = 0; i < r.potentials.size(); ++i)
        cout << "Node " << i << ": " << r.potentials[i] << " V [island " << r.groups[i] << "]\n";
    const auto& a = circuit.getComponents();
    cout << "\nCOMPONENTS\n";
    for (size_t i = 0; i < a.size(); ++i) {
        const auto& c = a[i];
        cout << c.name;
        if (c.spec) cout << " (" << c.spec->manufacturer << ' ' << c.spec->partNumber << ')';
        cout << ": " << stateName(c.state) << ", U=" << r.voltages[i] << " V, I=" << r.currents[i]
             << " A, P_loss=" << r.powers[i] << " W, T=" << c.temperature << " C";
        if (c.overloaded) cout << " [OVERLOAD]";
        cout << '\n';
    }
    cout << "Scaled residual: " << r.residual << '\n';
}

// Illustrative thermal model, not measured parameters for these part numbers.
struct Thermal { double rth, cth, limit; };
static Thermal thermal(const Component& c) {
    if (c.type == Type::Capacitor) return {40, 0.1, 120};
    return {300, 0.02, 150};
}
static bool checkRating(const Component& c, const Result& r, size_t i) {
    if (!c.spec || c.state != State::Working) return false;
    if (c.type == Type::Resistor) return r.powers[i] > c.spec->ratedPower;
    if (c.type == Type::Capacitor)
        return r.memory[i] > c.spec->ratedVoltage || r.memory[i] < 0;
    return false;
}
// Evaluate one accepted time step. Apply newly detected failures only after saving it.
static vector<pair<string, State>> update(Circuit& circuit, const Result& r, double h,
                                          double t, ostream& log, bool echo = true) {
    vector<pair<string, State>> failures;
    auto& a = circuit.getComponents();
    for (size_t i = 0; i < a.size(); ++i) {
        auto& c = a[i];
        c.memory = r.memory[i];
        bool overload = checkRating(c, r, i);
        if (overload != c.overloaded)
            logEvent(log, t, c.name, overload ? "OVERLOAD: rating exceeded" : "rating recovered", echo);
        c.overloaded = overload;
        if (!c.spec || c.state != State::Working || h == 0) continue;
        Thermal q = thermal(c);
        double target = 25 + r.powers[i] * q.rth;
        // Exact thermal solution for constant power over this step.
        c.temperature += (target - c.temperature) * (-expm1(-h / (q.rth * q.cth)));
        if (c.type == Type::Capacitor) {
            double u = r.memory[i];
            double stress = max(0.0, u / c.spec->ratedVoltage - 1);
            // Reverse polarity and overvoltage damage are demonstration assumptions.
            if (u < 0) stress += -u / c.spec->ratedVoltage;
            c.damage += h * 5 * stress * stress;
        }
        if (!isfinite(c.temperature) || !isfinite(c.damage)) throw runtime_error("Invalid thermal state");
        if (c.temperature >= q.limit || c.damage >= 1) {
            string reason = c.temperature >= q.limit ? "thermal threshold" : "voltage damage threshold";
            logEvent(log, t, c.name, reason + " reached (model)", echo);
            failures.push_back({c.name, c.type == Type::Capacitor ? State::Short : State::Open});
        }
    }
    return failures;
}

// Peaks are accumulated only from accepted samples, not from trial calculations.
struct Peak {
    double voltage = NAN, current = NAN, power = NAN, temperature = NAN;
    double load = NAN;
    bool overloaded = false;
};
struct RunReport {
    vector<Peak> peaks;
    vector<string> modelFailures;
    vector<string> forcedFailures;
    vector<State> finalStates;
    int steps = 0;
};
static void peak(double& old, double value) {
    if (isfinite(value) && (!isfinite(old) || value > old)) old = value;
}
static void observe(RunReport& report, const Circuit& circuit, const Result& r) {
    const auto& a = circuit.getComponents();
    for (size_t i = 0; i < a.size(); ++i) {
        const auto& c = a[i];
        auto& p = report.peaks[i];
        peak(p.voltage, abs(r.voltages[i]));
        peak(p.current, abs(r.currents[i]));
        peak(p.power, r.powers[i]);
        peak(p.temperature, c.temperature);
        p.overloaded = p.overloaded || c.overloaded;
        if (!c.spec || c.state != State::Working) continue;
        if (c.type == Type::Resistor) peak(p.load, r.powers[i] / c.spec->ratedPower);
        if (c.type == Type::Capacitor) peak(p.load, abs(r.memory[i]) / c.spec->ratedVoltage);
    }
}
static string verdict(const RunReport& report) {
    if (!report.modelFailures.empty()) return "MODEL_FAILURE";
    for (const auto& p : report.peaks) if (p.overloaded) return "OVERLOAD";
    if (!report.forcedFailures.empty()) return "FORCED_FAULT";
    return "NO_DETECTED_VIOLATION";
}
static string trialVerdict(const RunReport& report) {
    if (!report.modelFailures.empty()) return "MODEL_FAILURE";
    for (const auto& p : report.peaks) if (p.overloaded) return "OVERLOAD";
    return "NO_ADDITIONAL_VIOLATION";
}
static string join(const vector<string>& names) {
    string result;
    for (const auto& name : names) { if (!result.empty()) result += ';'; result += name; }
    return result;
}
static string csvText(const string& s) {
    string out = "\"";
    for (char c : s) { if (c == '"') out += '"'; out += c; }
    return out + '"';
}
static RunReport run(Circuit circuit, const Simulation& sim, ostream& csv, ostream& log,
                     bool verbose, bool saveSamples) {
    RunReport report;
    report.peaks.resize(circuit.getComponents().size());
    if (saveSamples) csv << "time_s,name,voltage_V,current_A,loss_W,temperature_C,damage,state,overload,residual\n";
    if (sim.step == 0) {
        Result r = circuit.solve();
        update(circuit, r, 0, 0, log, verbose);
        observe(report, circuit, r);
        if (saveSamples) saveRows(csv, circuit, r, 0);
        if (verbose) printResult(circuit, r);
    } else {
        double t = 0;
        size_t eventIndex = 0;
        Result last;
        Circuit lastCircuit = circuit;
        logEvent(log, t, "SIM", "Started (illustrative failure model)", verbose);
        while (t < sim.end) {
            while (eventIndex < sim.events.size() && sim.events[eventIndex].time <= t) {
                const auto& e = sim.events[eventIndex++];
                bool working = false;
                for (const auto& c : circuit.getComponents()) if (c.name == e.name) working = c.state == State::Working;
                if (working) {
                    circuit.fail(e.name, e.state);
                    report.forcedFailures.push_back(e.name);
                    logEvent(log, t, e.name, string("FORCED FAILURE -> ") + stateName(e.state), verbose);
                    logEvent(log, t, "SIM", "Topology will be rebuilt", verbose);
                } else logEvent(log, t, e.name, "Scheduled fault skipped: already failed", verbose);
            }
            double boundary = sim.end;
            if (eventIndex < sim.events.size()) boundary = min(boundary, sim.events[eventIndex].time);
            double next = min(boundary, t + sim.step);
            if (boundary - next <= 1e-10 * sim.step) next = boundary;
            double h = next - t;
            if (!(h > 0) || ++report.steps > 1000000) throw runtime_error("Step count or resolution exceeded");
            last = circuit.solve(h);
            t = next;
            auto failures = update(circuit, last, h, t, log, verbose);
            observe(report, circuit, last);
            if (saveSamples) saveRows(csv, circuit, last, t);
            if (verbose) lastCircuit = circuit;
            for (const auto& f : failures) {
                circuit.fail(f.first, f.second);
                report.modelFailures.push_back(f.first);
                logEvent(log, t, f.first, string("MODEL FAILURE -> ") + stateName(f.second), verbose);
                logEvent(log, t, "SIM", "Topology will be rebuilt", verbose);
            }
        }
        if (verbose) printResult(lastCircuit, last);
    }
    for (const auto& c : circuit.getComponents()) report.finalStates.push_back(c.state);
    if (verbose) {
        cout << "\nSIMULATION SUMMARY\nSteps: " << report.steps
             << "\nForced failures: " << report.forcedFailures.size()
             << "\nModel failures: " << report.modelFailures.size() << '\n';
        cout << "Final component states (after boundary events):\n";
        for (const auto& c : circuit.getComponents()) cout << c.name << ": " << stateName(c.state) << '\n';
    }
    return report;
}
static void savePeaks(const Circuit& circuit, const RunReport& report) {
    ofstream out("peaks.csv");
    if (!out) throw runtime_error("Cannot create peaks.csv");
    out << setprecision(12);
    out << "name,max_abs_voltage_V,max_abs_current_A,max_loss_W,max_temperature_C,max_rating_ratio,ever_overloaded,final_state\n";
    const auto& a = circuit.getComponents();
    cout << "\nPEAK LOADS (sampled)\n";
    for (size_t i = 0; i < a.size(); ++i) {
        const auto& p = report.peaks[i];
        out << csvText(a[i].name) << ',' << p.voltage << ',' << p.current << ',' << p.power
            << ',' << p.temperature << ',' << p.load << ',' << p.overloaded << ',' << stateName(report.finalStates[i]) << '\n';
        if (a[i].spec) {
            cout << a[i].name << ": rating ratio=" << p.load << ", Tmax=" << p.temperature << " C";
            if (p.overloaded) cout << " [OVERLOAD]";
            cout << '\n';
        }
    }
    cout << "RESULT: " << verdict(report) << '\n';
    cout << "Only implemented ratings checked; no guarantee of stability or functionality.\n";
}
// Each trial starts from the same initial circuit, with a single injected fault.
static int stress(const Circuit& circuit, Simulation sim, double time) {
    if (sim.step <= 0 || time < 0 || time >= sim.end) throw runtime_error("Stress requires .tran and a fault time in [0, end)");
    vector<Event> trials;
    for (const auto& c : circuit.getComponents()) {
        if (c.type == Type::VoltageSource) continue;
        trials.push_back({time, c.name, State::Open});
        if (c.type != Type::Wire) trials.push_back({time, c.name, State::Short});
    }
    if ((trials.size() + 1.0) * (ceil(sim.end / sim.step) + 1) > 2000000)
        throw runtime_error("Stress run too large; reduce duration, components or number of steps");
    if (!sim.events.empty()) cout << "Stress: ignoring scheduled .fail directives; testing single faults only.\n";
    sim.events.clear();
    ofstream table("stress.csv"), log("stress_events.txt");
    if (!table || !log) throw runtime_error("Cannot create stress output");
    table << "target,mode,status,forced_applied,model_failures,overloaded_components,error\n";
    log << setprecision(12);
    ostringstream unused;
    auto overloads = [&](const RunReport& r) {
        vector<string> names;
        for (size_t i = 0; i < r.peaks.size(); ++i)
            if (r.peaks[i].overloaded) names.push_back(circuit.getComponents()[i].name);
        return join(names);
    };
    log << "=== BASELINE ===\n";
    RunReport base = run(circuit, sim, unused, log, false, false);
    table << "BASELINE,NONE," << verdict(base) << ",0," << csvText(join(base.modelFailures))
          << ',' << csvText(overloads(base)) << ",\n";
    cout << "BASELINE: " << verdict(base) << "\nFault time: " << time << " s\n";
    int failures = 0, overloaded = 0, clean = 0, skipped = 0, errors = 0;
    for (const auto& e : trials) {
        sim.events = {e};
        log << "\n=== " << e.name << ' ' << stateName(e.state) << " ===\n";
        string status;
        try {
            RunReport r = run(circuit, sim, unused, log, false, false);
            status = r.forcedFailures.empty() ? "FAULT_NOT_APPLIED" : trialVerdict(r);
            if (status == "MODEL_FAILURE") ++failures;
            else if (status == "OVERLOAD") ++overloaded;
            else if (status == "FAULT_NOT_APPLIED") ++skipped;
            else ++clean;
            table << csvText(e.name) << ',' << stateName(e.state) << ',' << status << ','
                  << !r.forcedFailures.empty() << ',' << csvText(join(r.modelFailures)) << ','
                  << csvText(overloads(r)) << ",\n";
        } catch (const exception& ex) {
            status = "SOLVER_ERROR"; ++errors;
            table << csvText(e.name) << ',' << stateName(e.state) << ',' << status << ",,,," << csvText(ex.what()) << '\n';
            log << "ERROR: " << ex.what() << '\n';
        }
        cout << e.name << ' ' << stateName(e.state) << ": " << status << '\n';
    }
    cout << "\nSTRESS SUMMARY\nTrials: " << trials.size() << "\nModel failures: " << failures
         << "\nOverload only: " << overloaded << "\nNo detected additional violation: " << clean
         << "\nFault not applied: " << skipped << "\nSolver errors: " << errors << '\n';
    cout << "Saved stress.csv and stress_events.txt\n";
    cout << "Compare trials with baseline; existing violations are not necessarily caused by the injected fault.\n";
    cout << "Sources excluded; functional success and mathematical stability not evaluated.\n";
    return errors ? 2 : 0;
}
int main(int argc, char** argv) {
    try {
        bool doStress = argc > 1 && string(argv[1]) == "--stress";
        if ((!doStress && argc > 2) || (doStress && argc > 4))
            throw runtime_error("Usage: ElectroSandbox [file] or ElectroSandbox --stress [file] [fault_time]");
        string input = doStress ? (argc > 2 ? argv[2] : "circuit.txt") : (argc > 1 ? argv[1] : "circuit.txt");
        Catalog catalog("parts.txt");
        Simulation sim;
        Circuit circuit = load(input, catalog, sim);
        cout << setprecision(9);
        if (doStress) return stress(circuit, sim, argc > 3 ? number(argv[3]) : sim.end * 0.1);
        ofstream csv("results.csv"), log("events.txt");
        if (!csv || !log) throw runtime_error("Cannot create output files");
        csv << setprecision(12); log << setprecision(12);
        auto report = run(circuit, sim, csv, log, true, true);
        savePeaks(circuit, report);
        cout << "Saved results.csv, events.txt and peaks.csv\n";
        return 0;
    } catch (const exception& e) {
        cerr << "ERROR: " << e.what() << '\n'; return 1;
    }
}
