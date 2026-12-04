#ifndef POSITION_Y_DOB_H
#define POSITION_Y_DOB_H

#include <stdbool.h>
#include <math.h>

// Position-loop DOB around the closed inner velocity loop:
//   tau * dvY/dt + vY = velocityCommandY + dY
//   dHat = Q(s) * ((tau*s + 1)*vY - velocityCommandY)
//   Q(s) = (omega/(s + omega))^2
// dHat is an equivalent velocity-input disturbance [m/s], NOT a force.
// Use the state estimator's world velocity, without differentiating mocap.
typedef struct {
  bool initialized;
  float velocity1, velocity2, input1, input2;
  float previousCommand;
  float estimate, correction, baseCommand, command;
  float lastHz, lastTau, lastLimit;
} PositionYDob;

static inline float positionYDobClamp(float x, float limit)
{
  return fminf(fmaxf(x, -limit), limit);
}

static inline void positionYDobReset(PositionYDob *dob)
{
  *dob = (PositionYDob){0};
}

static inline float positionYDobUpdate(PositionYDob *dob, bool enabled,
  bool downstreamSaturated, float velocity, float baseCommand,
  float dt, float cutoffHz, float tau, float correctionLimit, float commandLimit)
{
  const bool valid = isfinite(velocity) && isfinite(baseCommand) &&
    isfinite(dt) && dt > 0.0f && isfinite(cutoffHz) && cutoffHz > 0.0f &&
    cutoffHz * dt <= 0.1f && isfinite(tau) && tau >= 0.0f &&
    isfinite(correctionLimit) && correctionLimit > 0.0f &&
    isfinite(commandLimit) && commandLimit > 0.0f;
  if (!enabled || !valid) {
    positionYDobReset(dob);
    // The caller owns the baseline PID's limits. Invalid DOB settings must
    // bypass compensation without changing an otherwise valid PID command.
    return isfinite(baseCommand) ? baseCommand : 0.0f;
  }

  const float base = positionYDobClamp(baseCommand, commandLimit);
  const float limit = fminf(correctionLimit, commandLimit);
  if (!dob->initialized || cutoffHz != dob->lastHz ||
      tau != dob->lastTau || correctionLimit != dob->lastLimit) {
    positionYDobReset(dob);
    dob->initialized = true;
    dob->lastHz = cutoffHz;
    dob->lastTau = tau;
    dob->lastLimit = correctionLimit;
    // Start with zero estimate even when enabling at nonzero velocity.
    dob->velocity1 = dob->velocity2 = velocity;
    dob->input1 = dob->input2 = velocity;
  } else if (downstreamSaturated) {
    // Do not learn missing actuator authority as a growing wind estimate.
    // Rebase the filters while retaining the bounded last estimate.
    dob->velocity1 = dob->velocity2 = velocity;
    dob->input1 = dob->input2 = velocity - dob->estimate;
  } else {
    const float omega = 6.28318530718f * cutoffHz;
    const float alpha = omega * dt / (1.0f + omega * dt);
    dob->velocity1 += alpha * (velocity - dob->velocity1);
    dob->velocity2 += alpha * (dob->velocity1 - dob->velocity2);
    // Input held over the preceding sample, including DOB and speed limits.
    dob->input1 += alpha * (dob->previousCommand - dob->input1);
    dob->input2 += alpha * (dob->input1 - dob->input2);
    const float estimate = dob->velocity2 +
      tau * omega * (dob->velocity1 - dob->velocity2) - dob->input2;
    if (!isfinite(estimate)) {
      positionYDobReset(dob);
      return base;
    }
    dob->estimate = positionYDobClamp(estimate, limit);
    if (fabsf(estimate) > limit) {
      // Project the filter state too: avoid a hidden unbounded estimate that
      // would keep compensation pinned after the disturbance disappears.
      dob->velocity1 = dob->velocity2 = velocity;
      dob->input1 = dob->input2 = velocity - dob->estimate;
    }
  }
  dob->baseCommand = base;
  dob->command = positionYDobClamp(base - dob->estimate, commandLimit);
  dob->correction = dob->command - base;
  dob->previousCommand = dob->command;
  return dob->command;
}

#endif
