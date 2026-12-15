/**
 * @file main.cpp
 * @brief Interactive console entry point for OTIS Lab 3 PID control simulation.
 */

#include <cmath>
#include <cstddef>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <string>

#include "ClosedLoopSimulator.h"
#include "ControlPlant.h"
#include "PidRegulator.h"
#include "PlantModels.h"

namespace {

void clearBadInput() {
    std::cin.clear();
    std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
}

std::optional<int> readIntRange(const std::string& prompt, int minVal, int maxVal) {
    while (true) {
        std::cout << prompt;
        int val = 0;
        if (std::cin >> val) {
            if (val >= minVal && val <= maxVal) {
                return val;
            }
            std::cerr << "Please enter an integer in [" << minVal << ", " << maxVal << "].\n";
        } else {
            if (std::cin.eof()) {
                return std::nullopt;
            }
            std::cerr << "Invalid integer input. Try again.\n";
            clearBadInput();
        }
    }
}

std::optional<double> readFiniteDouble(const std::string& prompt) {
    while (true) {
        std::cout << prompt;
        double val = 0.0;
        if (std::cin >> val && std::isfinite(val)) {
            return val;
        }
        if (std::cin.eof()) {
            return std::nullopt;
        }
        std::cerr << "Invalid numeric input. Try again.\n";
        clearBadInput();
    }
}

std::optional<double> readPositiveDouble(const std::string& prompt) {
    while (true) {
        const auto val = readFiniteDouble(prompt);
        if (!val.has_value()) {
            return std::nullopt;
        }
        if (*val > 0.0) {
            return val;
        }
        std::cerr << "Value must be strictly positive.\n";
    }
}

std::unique_ptr<ControlPlant> selectPlant(double& defaultDt) {
    std::cout << "=== Select Controlled Object (Variant 8) ===\n"
              << "1 - Model 1.8 (Linear: y(t+1) = a1*y(t) + a2*y(t-1) + b1*u(t) + b2*u(t-1))\n"
              << "2 - Model 2.10 (Non-linear: y(t+1) = a*tanh(y(t)) + b*u(t)^3)\n"
              << "3 - Model 3.2 (Differential: y(t+1) = y(t) + dt*b*u(t))\n";

    const auto choice = readIntRange("Plant choice (1-3): ", 1, 3);
    if (!choice.has_value()) {
        return nullptr;
    }

    const auto y0 = readFiniteDouble("Initial temperature y0: ");
    if (!y0.has_value()) {
        return nullptr;
    }

    if (*choice == 1) {
        const auto a1 = readFiniteDouble("a1 (e.g. 0.5): ");
        const auto a2 = readFiniteDouble("a2 (e.g. 0.2): ");
        const auto b1 = readFiniteDouble("b1 (e.g. 0.4): ");
        const auto b2 = readFiniteDouble("b2 (e.g. 0.1): ");
        if (!a1 || !a2 || !b1 || !b2) {
            return nullptr;
        }
        defaultDt = 1.0;
        return std::make_unique<AutoregressivePlant>(*a1, *a2, *b1, *b2, *y0);
    }

    if (*choice == 2) {
        const auto a = readFiniteDouble("a (e.g. 0.6): ");
        const auto b = readFiniteDouble("b (e.g. 0.4): ");
        if (!a || !b) {
            return nullptr;
        }
        defaultDt = 1.0;
        return std::make_unique<TanhCubicPlant>(*a, *b, *y0);
    }

    const auto b = readFiniteDouble("b (e.g. 0.5): ");
    const auto dt = readPositiveDouble("dt (e.g. 0.1): ");
    if (!b || !dt) {
        return nullptr;
    }
    defaultDt = *dt;
    return std::make_unique<IntegratorPlant>(*b, *dt, *y0);
}

} // namespace

/**
 * @brief Application entry point.
 * @return 0 on successful completion, non-zero on aborted input.
 */
int main() {
    double defaultDt = 1.0;
    auto plant = selectPlant(defaultDt);
    if (!plant) {
        return 1;
    }

    std::cout << "\n=== PID Controller Parameters ===\n";
    const auto setpoint = readFiniteDouble("Target temperature w (setpoint): ");
    const auto kp = readFiniteDouble("Kp (proportional gain): ");
    const auto ki = readFiniteDouble("Ki (integral gain): ");
    const auto kd = readFiniteDouble("Kd (derivative gain): ");
    const auto dt = readPositiveDouble("Sampling step dt (recommended " + std::to_string(defaultDt) + "): ");
    const auto uMin = readFiniteDouble("Actuator lower limit uMin (e.g. -100): ");
    const auto uMax = readFiniteDouble("Actuator upper limit uMax (e.g. 100): ");

    if (!setpoint || !kp || !ki || !kd || !dt || !uMin || !uMax) {
        return 1;
    }
    if (*uMin >= *uMax) {
        std::cerr << "Error: uMin must be strictly less than uMax.\n";
        return 1;
    }

    PidRegulator regulator(*kp, *ki, *kd, *dt, *uMin, *uMax);
    const auto gains = regulator.discreteGains();
    std::cout << "Discrete recurrent gains: q0=" << gains.q0
              << ", q1=" << gains.q1
              << ", q2=" << gains.q2 << "\n";

    std::cout << "\n=== Simulation Mode ===\n"
              << "1 - Mode A: Fixed number of discrete steps n\n"
              << "2 - Mode B: Run until |e(tau)| <= epsilon (steady state)\n";

    const auto mode = readIntRange("Mode choice (1-2): ", 1, 2);
    if (!mode.has_value()) {
        return 1;
    }

    SimulationSummary summary{{}, false};
    if (*mode == 1) {
        const auto steps = readIntRange("Number of steps n (1-5000): ", 1, 5000);
        if (!steps.has_value()) {
            return 1;
        }
        summary = ClosedLoopSimulator::runFixedSteps(
            *plant,
            regulator,
            *setpoint,
            static_cast<std::size_t>(*steps)
        );
    } else {
        const auto epsilon = readPositiveDouble("Error tolerance epsilon (e.g. 0.05): ");
        const auto maxSteps = readIntRange("Safety max steps limit (10-10000): ", 10, 10000);
        if (!epsilon || !maxSteps) {
            return 1;
        }
        summary = ClosedLoopSimulator::runUntilSettled(
            *plant,
            regulator,
            *setpoint,
            *epsilon,
            static_cast<std::size_t>(*maxSteps)
        );
    }

    ClosedLoopSimulator::printTable(std::cout, plant->name(), summary);

    if (*mode == 2) {
        std::cout << (summary.converged
                          ? "[INFO] Steady state reached within tolerance in "
                          : "[WARNING] Tolerance was NOT reached within max steps; stopped after ")
                  << summary.history.size() << " steps.\n";
    }

    const std::string csvFile = "pid_results.csv";
    if (ClosedLoopSimulator::exportCsv(csvFile, summary)) {
        std::cout << "Data exported to " << csvFile
                  << ". Plot with: python src/plot.py " << csvFile << "\n";
    } else {
        std::cerr << "Warning: failed to write " << csvFile << "\n";
    }

    return 0;
}