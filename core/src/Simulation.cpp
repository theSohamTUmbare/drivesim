#include "drive/Simulation.h"

#include <utility>

namespace drive {

Simulation::Simulation(double hz, StepFn step) : m_dt(1.0 / hz), m_step(std::move(step)) {}

int Simulation::advance(double realDt) {
    if (paused) return 0;
    m_accumulator += realDt * timeScale;

    // Small epsilon so accumulated rounding (e.g. 60 x 1/60) doesn't drop a step.
    constexpr double kEps = 1e-9;
    int steps = 0;
    while (m_accumulator + kEps >= m_dt && steps < maxStepsPerAdvance) {
        m_step(m_dt);
        m_accumulator -= m_dt;
        ++m_totalSteps;
        ++steps;
    }
    if (steps == maxStepsPerAdvance) m_accumulator = 0.0; // drop the backlog
    if (m_accumulator < 0.0) m_accumulator = 0.0;
    return steps;
}

} // namespace drive
