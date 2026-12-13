#include "circuit.h"
#include <iostream>
#include <iomanip>
#include <fstream>
#include <sstream>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <limits>
#ifdef _WIN32
#define NOMINMAX
#include <windows.h>
#endif
using namespace std;

static const char* stateText(State s) {
    if (s == State::Open) return "ОБРЫВ";
    if (s == State::Short) return "ЗАМЫКАНИЕ";
    return "ИСПРАВЕН";
}
static string statusText(const string& s) {
    if (s == "MODEL_FAILURE") return "Модельный отказ";
    if (s == "OVERLOAD") return "Перегрузка";
    if (s == "FORCED_FAULT") return "Заданный отказ";
    if (s == "NO_DETECTED_VIOLATION") return "Нарушений не обнаружено";
    if (s == "NO_ADDITIONAL_VIOLATION") return "Дополнительных нарушений не обнаружено";
    if (s == "FAULT_NOT_APPLIED") return "Отказ не применён";
    if (s == "SOLVER_ERROR") return "Ошибка решателя";
    return s;
}

struct Event { double time; string name; State state; };
struct Simulation {
    double step = 0, end = 0;
    vector<Event> events;
};
static double number(const string& s) {
    size_t pos = 0;
    double x = stod(s, &pos);
    if (pos != s.size() || !isfinite(x)) throw runtime_error("Неверное число: " + s);
    return x;
}
static double required(istream& row) {
    string s;
    if (!(row >> s)) throw runtime_error("Не задан параметр");
    return number(s);
}
static void noExtra(istream& row) {
    string s;
    if (row >> s) throw runtime_error("Лишний параметр: " + s);
}
static Circuit load(const string& filename, const Catalog& catalog, Simulation& sim) {
    ifstream file(filename);
    if (!file) throw runtime_error("Не удалось открыть " + filename);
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
                if (x < 1 || x > 500 || floor(x) != x) throw runtime_error("Неверное количество узлов");
                nodes = static_cast<int>(x);
                noExtra(row); circuit.emplace(nodes); header = true; continue;
            }
            if (name == ".tran") {
                if (sim.step != 0) throw runtime_error("Повтор .tran");
                sim.step = required(row); sim.end = required(row);
                if (sim.step <= 0 || sim.end <= 0 || sim.end / sim.step > 1000000)
                    throw runtime_error("Неверная .tran (не более миллиона шагов)");
                noExtra(row); continue;
            }
            if (name == ".fail") {
                Event e; e.time = required(row);
                string mode;
                if (!(row >> e.name >> mode) || e.time < 0) throw runtime_error("Неверная .fail");
                if (mode == "open") e.state = State::Open;
                else if (mode == "short") e.state = State::Short;
                else throw runtime_error("Ожидается open или short");
                noExtra(row); sim.events.push_back(e); continue;
            }
            Component c; c.name = name;
            if (!(row >> c.from >> c.to)) throw runtime_error("Неверные узлы");
            switch (name[0]) {
                case 'R': c.type = Type::Resistor; break;
                case 'V': c.type = Type::VoltageSource; break;
                case 'W': c.type = Type::Wire; break;
                case 'C': c.type = Type::Capacitor; break;
                case 'L': c.type = Type::Inductor; break;
                default: throw runtime_error("Неизвестный компонент: " + name);
            }
            if (c.type != Type::Wire) {
                string param;
                if (!(row >> param)) throw runtime_error("Не задан номинал");
                if (param[0] == '@') {
                    const auto& p = catalog.get(param.substr(1));
                    if (p.type != name[0]) throw runtime_error("Тип детали не совпадает");
                    c.spec = p; c.value = p.value;
                } else c.value = number(param);

                if (c.type == Type::VoltageSource || c.type == Type::Capacitor || c.type == Type::Inductor) {
                    if (row >> param) c.seriesR = number(param);
                }
                if (c.type == Type::Capacitor) {
                    if (row >> param) {
                        double leakR = number(param);
                        if (leakR < 0) throw runtime_error("Неверное сопротивление утечки");
                        c.leakage = leakR == 0 ? 0 : 1 / leakR;
                    }
                }
            }
            noExtra(row); circuit->add(c);
        } catch (const exception& e) {
            throw runtime_error("Строка " + to_string(lineNo) + ": " + e.what());
        }
    }
    if (!circuit) throw runtime_error("Пустой файл схемы");
    for (const auto& c : circuit->getComponents())
        if (sim.step == 0 && (c.type == Type::Capacitor || c.type == Type::Inductor))
            throw runtime_error("Для конденсаторов и катушек нужна .tran");
    for (const auto& e : sim.events) {
        if (sim.step == 0 || e.time >= sim.end) throw runtime_error(".fail должна предшествовать концу .tran");
        bool found = false;
        for (const auto& c : circuit->getComponents()) if (c.name == e.name) found = true;
        if (!found) throw runtime_error("Неизвестный компонент в событии: " + e.name);
    }
    stable_sort(sim.events.begin(), sim.events.end(), [](const Event& a, const Event& b) {return a.time < b.time;});
    return *circuit;
}

static void logEvent(ostream& log, double t, const string& name, const string& text, bool echo = true) {
    if (echo) cout << '[' << t << " с] " << name << ": " << text << '\n';
    log << '[' << t << " с] " << name << ": " << text << '\n';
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
    cout << "\nПОТЕНЦИАЛЫ УЗЛОВ (относительно локального нуля)\n";
    for (size_t i = 0; i < r.potentials.size(); ++i)
        cout << "Узел " << i << ": " << r.potentials[i] << " В [группа " << r.groups[i] << "]\n";
    const auto& a = circuit.getComponents();
    cout << "\nКОМПОНЕНТЫ\n";
    for (size_t i = 0; i < a.size(); ++i) {
        const auto& c = a[i];
        cout << c.name;
        if (c.spec) cout << " (" << c.spec->manufacturer << ' ' << c.spec->partNumber << ')';
        cout << ": " << stateText(c.state) << ", U=" << r.voltages[i] << " В, I=" << r.currents[i]
             << " А, P_потерь=" << r.powers[i] << " Вт, T=" << c.temperature << " °C";
        if (c.overloaded) cout << " [ПЕРЕГРУЗКА]";
        cout << '\n';
    }
    cout << "Масштабированная невязка: " << r.residual << '\n';
}

// Тепловые параметры условные, не из даташитов.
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

static vector<pair<string, State>> update(Circuit& circuit, const Result& r, double h,
                                          double t, ostream& log, bool echo = true) {
    vector<pair<string, State>> failures;
    auto& a = circuit.getComponents();
    for (size_t i = 0; i < a.size(); ++i) {
        auto& c = a[i];
        c.memory = r.memory[i];
        bool overload = checkRating(c, r, i);
        if (overload != c.overloaded)
            logEvent(log, t, c.name, overload ? "ПЕРЕГРУЗКА: превышен номинал" : "Нагрузка вернулась в допустимые пределы", echo);
        c.overloaded = overload;
        if (!c.spec || c.state != State::Working || h == 0) continue;
        Thermal q = thermal(c);
        double target = 25 + r.powers[i] * q.rth;

        c.temperature += (target - c.temperature) * (-expm1(-h / (q.rth * q.cth)));
        if (c.type == Type::Capacitor) {
            double u = r.memory[i];
            double stress = max(0.0, u / c.spec->ratedVoltage - 1);

            if (u < 0) stress += -u / c.spec->ratedVoltage;
            c.damage += h * 5 * stress * stress;
        }
        if (!isfinite(c.temperature) || !isfinite(c.damage)) throw runtime_error("Некорректное тепловое состояние");
        if (c.temperature >= q.limit || c.damage >= 1) {
            string reason = c.temperature >= q.limit ? "Достигнут температурный порог" : "Достигнут порог повреждения от напряжения";
            logEvent(log, t, c.name, reason + " (модель)", echo);
            failures.push_back({c.name, c.type == Type::Capacitor ? State::Short : State::Open});
        }
    }
    return failures;
}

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
        logEvent(log, t, "СИМ", "Запуск (приближённая модель отказов)", verbose);
        while (t < sim.end) {
            while (eventIndex < sim.events.size() && sim.events[eventIndex].time <= t) {
                const auto& e = sim.events[eventIndex++];
                bool working = false;
                for (const auto& c : circuit.getComponents()) if (c.name == e.name) working = c.state == State::Working;
                if (working) {
                    circuit.fail(e.name, e.state);
                    report.forcedFailures.push_back(e.name);
                    logEvent(log, t, e.name, string("ЗАДАННЫЙ ОТКАЗ -> ") + stateText(e.state), verbose);
                    logEvent(log, t, "СИМ", "Топология будет перестроена", verbose);
                } else logEvent(log, t, e.name, "Заданный отказ пропущен: компонент уже отказал", verbose);
            }
            double boundary = sim.end;
            if (eventIndex < sim.events.size()) boundary = min(boundary, sim.events[eventIndex].time);
            double next = min(boundary, t + sim.step); //вот эту залупу переделать на переменный шаг потом
            if (boundary - next <= 1e-10 * sim.step) next = boundary;
            double h = next - t;
            if (!(h > 0) || ++report.steps > 1000000) throw runtime_error("Превышено число шагов или исчерпана точность времени");
            last = circuit.solve(h);
            t = next;
            auto failures = update(circuit, last, h, t, log, verbose);
            observe(report, circuit, last);
            if (saveSamples) saveRows(csv, circuit, last, t);
            if (verbose) lastCircuit = circuit;
            // Сначала сохраняем шаг, потом ломаем элементы, чтобы не смешать два состояния.
            for (const auto& f : failures) {
                circuit.fail(f.first, f.second);
                report.modelFailures.push_back(f.first);
                logEvent(log, t, f.first, string("МОДЕЛЬНЫЙ ОТКАЗ -> ") + stateText(f.second), verbose);
                logEvent(log, t, "СИМ", "Топология будет перестроена", verbose);
            }
        }
        if (verbose) printResult(lastCircuit, last);
    }
    for (const auto& c : circuit.getComponents()) report.finalStates.push_back(c.state);
    if (verbose) {
        cout << "\nИТОГ МОДЕЛИРОВАНИЯ\nШагов: " << report.steps
             << "\nЗаданных отказов: " << report.forcedFailures.size()
             << "\nМодельных отказов: " << report.modelFailures.size() << '\n';
        cout << "Конечные состояния (после событий на границе шага):\n";
        for (const auto& c : circuit.getComponents()) cout << c.name << ": " << stateText(c.state) << '\n';
    }
    return report;
}
static void savePeaks(const Circuit& circuit, const RunReport& report) {
    ofstream out("peaks.csv");
    if (!out) throw runtime_error("Не удалось создать peaks.csv");
    out << setprecision(12);
    out << "name,max_abs_voltage_V,max_abs_current_A,max_loss_W,max_temperature_C,max_rating_ratio,ever_overloaded,final_state\n";
    const auto& a = circuit.getComponents();
    cout << "\nМАКСИМАЛЬНЫЕ НАГРУЗКИ (по шагам)\n";
    for (size_t i = 0; i < a.size(); ++i) {
        const auto& p = report.peaks[i];
        out << csvText(a[i].name) << ',' << p.voltage << ',' << p.current << ',' << p.power
            << ',' << p.temperature << ',' << p.load << ',' << p.overloaded << ',' << stateName(report.finalStates[i]) << '\n';
        if (a[i].spec) {
            cout << a[i].name << ": отношение к номиналу=" << p.load << ", Tmax=" << p.temperature << " °C";
            if (p.overloaded) cout << " [ПЕРЕГРУЗКА]";
            cout << '\n';
        }
    }
    cout << "РЕЗУЛЬТАТ: " << statusText(verdict(report)) << '\n';
    cout << "Проверены только реализованные ограничения; устойчивость и работоспособность не гарантируются.\n";
}

static int stress(const Circuit& circuit, Simulation sim, double time) {
    if (sim.step <= 0 || time < 0 || time >= sim.end) throw runtime_error("Для стресс-теста нужны .tran и время отказа от 0 до конца расчёта (не включая конец)");
    vector<Event> trials;
    for (const auto& c : circuit.getComponents()) {
        if (c.type == Type::VoltageSource) continue;
        trials.push_back({time, c.name, State::Open});
        if (c.type != Type::Wire) trials.push_back({time, c.name, State::Short});
    }
    if ((trials.size() + 1.0) * (ceil(sim.end / sim.step) + 1) > 2000000)
        throw runtime_error("Слишком большой стресс-тест: уменьшите длительность, число элементов или шагов");
    if (!sim.events.empty()) cout << "Стресс-тест: директивы .fail игнорируются, проверяются одиночные отказы.\n";
    sim.events.clear();
    ofstream table("stress.csv"), log("stress_events.txt");
    if (!table || !log) throw runtime_error("Не удалось создать файлы стресс-теста");
    table << "target,mode,status,forced_applied,model_failures,overloaded_components,error\n";
    log << setprecision(12);
    ostringstream unused;
    auto overloads = [&](const RunReport& r) {
        vector<string> names;
        for (size_t i = 0; i < r.peaks.size(); ++i)
            if (r.peaks[i].overloaded) names.push_back(circuit.getComponents()[i].name);
        return join(names);
    };
    log << "=== ИСХОДНАЯ СХЕМА ===\n";
    RunReport base = run(circuit, sim, unused, log, false, false);
    table << "BASELINE,NONE," << verdict(base) << ",0," << csvText(join(base.modelFailures))
          << ',' << csvText(overloads(base)) << ",\n";
    cout << "ИСХОДНАЯ СХЕМА: " << statusText(verdict(base)) << "\nВремя отказа: " << time << " с\n";
    int failures = 0, overloaded = 0, clean = 0, skipped = 0, errors = 0;
    for (const auto& e : trials) {
        sim.events = {e};
        log << "\n=== " << e.name << ' ' << stateText(e.state) << " ===\n";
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
            log << "ОШИБКА: " << ex.what() << '\n';
        }
        cout << e.name << ' ' << stateText(e.state) << ": " << statusText(status) << '\n';
    }
    cout << "\nИТОГ СТРЕСС-ТЕСТА\nСценариев: " << trials.size() << "\nМодельных отказов: " << failures
         << "\nТолько перегрузка: " << overloaded << "\nБез дополнительных нарушений: " << clean
         << "\nОтказ не применён: " << skipped << "\nОшибок решателя: " << errors << '\n';
    cout << "Сохранены stress.csv и stress_events.txt\n";
    cout << "Сравнивайте с исходной схемой: нарушения могли существовать до заданного отказа.\n";
    cout << "Источники исключены; работоспособность и математическая устойчивость не оцениваются.\n";
    return errors ? 2 : 0;
}
int main(int argc, char** argv) {
#ifdef _WIN32
    SetConsoleOutputCP(CP_UTF8);
#endif
    try {
        bool doStress = argc > 1 && string(argv[1]) == "--stress";
        if ((!doStress && argc > 2) || (doStress && argc > 4))
            throw runtime_error("Запуск: ElectroSandbox [файл] или ElectroSandbox --stress [файл] [время_отказа]");
        string input = doStress ? (argc > 2 ? argv[2] : "circuit.txt") : (argc > 1 ? argv[1] : "circuit.txt");
        Catalog catalog("parts.txt");
        Simulation sim;
        Circuit circuit = load(input, catalog, sim);
        cout << setprecision(9);
        if (doStress) return stress(circuit, sim, argc > 3 ? number(argv[3]) : sim.end * 0.1);
        ofstream csv("results.csv"), log("events.txt");
        if (!csv || !log) throw runtime_error("Не удалось создать выходные файлы");
        csv << setprecision(12); log << setprecision(12);
        auto report = run(circuit, sim, csv, log, true, true);
        savePeaks(circuit, report);
        cout << "Сохранены results.csv, events.txt и peaks.csv\n";
        return 0;
    } catch (const exception& e) {
        cerr << "ОШИБКА: " << e.what() << '\n'; return 1;
    }
}
