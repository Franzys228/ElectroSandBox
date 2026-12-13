#pragma once
#include <string>
#include <fstream>
#include <sstream>
#include <unordered_map>
#include <stdexcept>
#include <cmath>
struct PartSpec {
    char type = ' ';
    std::string manufacturer, partNumber;
    double value = 0, tolerance = 0, ratedPower = 0, ratedVoltage = 0;
    double impedance = 0, rippleCurrent = 0;
};
class Catalog {
    std::unordered_map<std::string, PartSpec> parts;
public:
    explicit Catalog(const std::string& filename) {
        std::ifstream file(filename);
        if (!file) throw std::runtime_error("Не удалось открыть " + filename);
        std::string line;
        while (std::getline(file, line)) {
            std::istringstream row(line.substr(0, line.find('#')));
            PartSpec p;
            if (!(row >> p.type)) continue;
            if (!(row >> p.manufacturer >> p.partNumber >> p.value >> p.tolerance))
                throw std::runtime_error("Неверная запись каталога");
            if (p.type == 'R') {
                if (!(row >> p.ratedPower) || !std::isfinite(p.ratedPower) || p.ratedPower <= 0)
                    throw std::runtime_error("Неверная мощность резистора");
            } else if (p.type == 'C') {
                if (!(row >> p.ratedVoltage >> p.impedance >> p.rippleCurrent) ||
                    !std::isfinite(p.ratedVoltage) || p.ratedVoltage <= 0 ||
                    !std::isfinite(p.impedance) || p.impedance < 0 ||
                    !std::isfinite(p.rippleCurrent) || p.rippleCurrent <= 0)
                    throw std::runtime_error("Неверные паспортные данные конденсатора");
            } else throw std::runtime_error("Неизвестный тип детали в каталоге");
            std::string extra;
            if ((row >> extra) || !std::isfinite(p.value) || p.value <= 0 ||
                !std::isfinite(p.tolerance) || p.tolerance < 0)
                throw std::runtime_error("Неверные параметры каталога");
            if (!parts.emplace(p.partNumber, p).second) throw std::runtime_error("Повтор артикула");
        }
    }
    const PartSpec& get(const std::string& number) const {
        auto it = parts.find(number);
        if (it == parts.end()) throw std::runtime_error("Неизвестный артикул: " + number);
        return it->second;
    }
};
