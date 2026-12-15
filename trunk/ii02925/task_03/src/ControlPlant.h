/**
 * @file ControlPlant.h
 * @brief Abstract interface for discrete-time controlled objects (plants).
 */

#ifndef OTIS_II02925_TASK03_CONTROL_PLANT_H
#define OTIS_II02925_TASK03_CONTROL_PLANT_H

#include <string>

/**
 * @class ControlPlant
 * @brief Base abstract class representing a temperature control object.
 */
class ControlPlant {
private:
    std::string plantName_;

protected:
    /**
     * @brief Constructs a plant with a descriptive name.
     * @param name Human-readable plant identifier.
     */
    explicit ControlPlant(std::string name) noexcept : plantName_(std::move(name)) {}

public:
    virtual ~ControlPlant() = default;

    ControlPlant(const ControlPlant&) = delete;
    ControlPlant& operator=(const ControlPlant&) = delete;
    ControlPlant(ControlPlant&&) = delete;
    ControlPlant& operator=(ControlPlant&&) = delete;

    /**
     * @brief Advances the plant state by one discrete step.
     * @param controlSignal Control input u(tau) produced by the regulator.
     * @return Updated output temperature y(tau + 1).
     */
    [[nodiscard]] virtual double step(double controlSignal) = 0;

    /**
     * @brief Returns the current output variable y(tau).
     * @return Current plant temperature.
     */
    [[nodiscard]] virtual double currentOutput() const noexcept = 0;

    /**
     * @brief Resets all internal plant states to initial conditions.
     */
    virtual void reset() = 0;

    /**
     * @brief Returns the plant name.
     * @return Constant reference to the plant name string.
     */
    [[nodiscard]] const std::string& name() const noexcept {
        return plantName_;
    }
};

#endif // OTIS_II02925_TASK03_CONTROL_PLANT_H