#pragma once
#include <cstdint>
#include <functional>

namespace drive {

// Fixed-timestep driver. Physics always advances in exact `1/hz` steps,
// fully decoupled from the render frame rate (determinism + stability).
class Simulation {
public:
    using StepFn = std::function<void(double dt)>;

    Simulation(double hz, StepFn step);

    // Feed real elapsed time; runs as many fixed steps as fit. Returns steps run.
    int advance(double realDt);

    double stepSize() const { return m_dt; }
    double hz() const { return 1.0 / m_dt; }
    std::uint64_t totalSteps() const { return m_totalSteps; }
    double simTime() const { return static_cast<double>(m_totalSteps) * m_dt; }
    // Fraction of a step left in the accumulator, for render interpolation.
    double alpha() const { return m_accumulator / m_dt; }

    double timeScale = 1.0;      // slow motion / fast forward
    bool paused = false;
    int maxStepsPerAdvance = 100; // avoid the "spiral of death" after a hitch

private:
    double m_dt;
    double m_accumulator = 0.0;
    std::uint64_t m_totalSteps = 0;
    StepFn m_step;
};

} // namespace drive
