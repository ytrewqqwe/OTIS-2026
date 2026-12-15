/**
 * @file PlantModels.cpp
 * @brief Implementation of Variant 8 plant models (1.8, 2.10, 3.2).
 */

#include "PlantModels.h"

#include <cmath>
#include <stdexcept>

namespace {

void requireFinite(double value, const char* label) {
    if (!std::isfinite(value)) {
        throw std::invalid_argument(std::string(label) + " must be finite.");
    }
}

} // namespace

AutoregressivePlant::AutoregressivePlant(double a1, double a2, double b1, double b2, double y0)
    : ControlPlant("Model 1.8 (Linear Autoregressive)"),
      a1_(a1),
      a2_(a2),
      b1_(b1),
      b2_(b2),
      initialY_(y0),
      yCurr_(y0),
      yPrev_(y0),
      uPrev_(0.0) {
    requireFinite(a1, "a1");
    requireFinite(a2, "a2");
    requireFinite(b1, "b1");
    requireFinite(b2, "b2");
    requireFinite(y0, "y0");
}

double AutoregressivePlant::step(double controlSignal) {
    requireFinite(controlSignal, "controlSignal");
    const double yNext = a1_ * yCurr_ + a2_ * yPrev_ + b1_ * controlSignal + b2_ * uPrev_;
    yPrev_ = yCurr_;
    yCurr_ = yNext;
    uPrev_ = controlSignal;
    return yNext;
}

double AutoregressivePlant::currentOutput() const noexcept {
    return yCurr_;
}

void AutoregressivePlant::reset() {
    yCurr_ = initialY_;
    yPrev_ = initialY_;
    uPrev_ = 0.0;
}

TanhCubicPlant::TanhCubicPlant(double coeffA, double coeffB, double y0)
    : ControlPlant("Model 2.10 (Non-linear Tanh-Cubic)"),
      coeffA_(coeffA),
      coeffB_(coeffB),
      initialY_(y0),
      yCurr_(y0) {
    requireFinite(coeffA, "a");
    requireFinite(coeffB, "b");
    requireFinite(y0, "y0");
}

double TanhCubicPlant::step(double controlSignal) {
    requireFinite(controlSignal, "controlSignal");
    const double uCubed = controlSignal * controlSignal * controlSignal;
    yCurr_ = coeffA_ * std::tanh(yCurr_) + coeffB_ * uCubed;
    return yCurr_;
}

double TanhCubicPlant::currentOutput() const noexcept {
    return yCurr_;
}

void TanhCubicPlant::reset() {
    yCurr_ = initialY_;
}

IntegratorPlant::IntegratorPlant(double gainB, double stepDt, double y0)
    : ControlPlant("Model 3.2 (Differential Integrator)"),
      gainB_(gainB),
      stepDt_(stepDt),
      initialY_(y0),
      yCurr_(y0) {
    requireFinite(gainB, "b");
    requireFinite(stepDt, "dt");
    requireFinite(y0, "y0");
    if (stepDt <= 0.0) {
        throw std::invalid_argument("dt must be strictly positive.");
    }
}

double IntegratorPlant::step(double controlSignal) {
    requireFinite(controlSignal, "controlSignal");
    yCurr_ += stepDt_ * gainB_ * controlSignal;
    return yCurr_;
}

double IntegratorPlant::currentOutput() const noexcept {
    return yCurr_;
}

void IntegratorPlant::reset() {
    yCurr_ = initialY_;
}