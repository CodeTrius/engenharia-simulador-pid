export function pseudoRandomNormal(seed) {
  let s = (seed >>> 0) || 1;
  const nextU = () => {
    s = (1664525 * s + 1013904223) >>> 0;
    return Math.max(1e-7, s / 4294967296);
  };
  return () => {
    const u1 = nextU();
    const u2 = nextU();
    return Math.sqrt(-2 * Math.log(u1)) * Math.cos(2 * Math.PI * u2);
  };
}

export function computeTuning(method, plant) {
  const K = Math.max(0.05, Number(plant.K ?? 1.2));
  const tau = Math.max(0.2, Number(plant.tau ?? 4.0));
  const theta = Math.max(0.15, Number(plant.theta ?? 0.8));

  if (method === "zn") {
    const kp = (1.2 * tau) / (K * theta);
    const ti = 2.0 * theta;
    const td = 0.5 * theta;
    return { kp, ki: kp / ti, kd: kp * td };
  }
  if (method === "cohen") {
    const r = theta / tau;
    const kp = (1 / (K * r)) * (1.35 + 0.25 * r);
    const ti = theta * ((2.5 + 0.4 * r) / (1 + 0.6 * r));
    const td = theta * (0.37 / (1 + 0.2 * r));
    return { kp, ki: kp / ti, kd: kp * td };
  }
  // IMC-Lambda
  const lambda = Math.max(theta, 0.5 * tau);
  const kp = (tau + 0.5 * theta) / (K * (lambda + 0.5 * theta));
  const ti = tau + 0.5 * theta;
  const td = (tau * theta) / (2 * tau + theta);
  return { kp, ki: kp / ti, kd: kp * td };
}

export function simulatePid({
  plantType = "fopdt",
  K = 1.2,
  tau = 4.0,
  theta = 0.8,
  wn = 1.4,
  zeta = 0.45,
  kp = 2.2,
  ki = 0.6,
  kd = 0.4,
  setpoint = 60,
  setpointInitial = 20,
  stepTime = 2.0,
  disturbance = 0,
  disturbanceTime = 16.0,
  noiseStd = 0,
  dt = 0.05,
  horizon = 32,
  antiWindup = true
} = {}) {
  const steps = Math.max(20, Math.round(horizon / dt));
  const delaySteps = Math.max(0, Math.round(theta / dt));
  const uBuffer = new Array(delaySteps + 1).fill(setpointInitial / Math.max(0.05, K));
  const randn = pseudoRandomNormal(42);

  let y = setpointInitial;
  let yDot = 0;
  let integral = plantType === "integrator" ? 0 : setpointInitial / Math.max(0.05, K);
  let prevMeas = setpointInitial;
  let dFiltered = 0;

  const times = [];
  const spSeries = [];
  const pvSeries = [];
  const uSeries = [];
  const errSeries = [];

  let iae = 0;
  let itae = 0;
  let maxY = -Infinity;

  for (let i = 0; i <= steps; i++) {
    const t = Number((i * dt).toFixed(3));
    const sp = t >= stepTime ? setpoint : setpointInitial;
    const dist = t >= disturbanceTime ? disturbance : 0;

    const meas = y + (noiseStd > 0 ? randn() * noiseStd : 0);
    const err = sp - meas;

    // Derivative on measurement with low-pass filter (alpha)
    const dRaw = -(meas - prevMeas) / dt;
    const alpha = 0.25;
    dFiltered = alpha * dRaw + (1 - alpha) * dFiltered;
    prevMeas = meas;

    const pTerm = kp * err;
    const dTerm = kd * dFiltered;
    const iCandidate = integral + err * dt;
    const uUnclamped = pTerm + ki * iCandidate + dTerm;
    const u = Math.max(0, Math.min(100, uUnclamped));

    // Anti-windup clamping
    const saturatedHigh = u >= 100 && err > 0;
    const saturatedLow = u <= 0 && err < 0;
    if (!antiWindup || (!saturatedHigh && !saturatedLow)) {
      integral = iCandidate;
    }

    uBuffer.push(u);
    const uDelayed = uBuffer.shift();
    const uEff = uDelayed + dist;

    if (plantType === "fopdt") {
      const dy = (-y + K * uEff) / Math.max(0.1, tau);
      y += dy * dt;
    } else if (plantType === "second_order") {
      const yDDot = wn * wn * (K * uEff - y) - 2 * zeta * wn * yDot;
      yDot += yDDot * dt;
      y += yDot * dt;
    } else {
      // Integrator + lag: K / (s * (tau*s + 1))
      const yDDot = (-yDot + K * (uEff - 20)) / Math.max(0.2, tau);
      yDot += yDDot * dt;
      y += yDot * dt;
    }

    if (t >= stepTime) {
      const absErr = Math.abs(sp - y);
      iae += absErr * dt;
      itae += (t - stepTime) * absErr * dt;
      if (y > maxY) maxY = y;
    }

    times.push(t);
    spSeries.push(Number(sp.toFixed(3)));
    pvSeries.push(Number(y.toFixed(3)));
    uSeries.push(Number(u.toFixed(3)));
    errSeries.push(Number((sp - y).toFixed(3)));
  }

  const deltaSp = setpoint - setpointInitial;
  let overshootPct = 0;
  if (deltaSp > 1e-6 && maxY > setpoint) {
    overshootPct = ((maxY - setpoint) / deltaSp) * 100;
  }

  let riseTime = null;
  if (deltaSp > 1e-6) {
    const y10 = setpointInitial + 0.1 * deltaSp;
    const y90 = setpointInitial + 0.9 * deltaSp;
    let t10 = null;
    let t90 = null;
    for (let i = 0; i < times.length; i++) {
      if (times[i] < stepTime) continue;
      if (t10 === null && pvSeries[i] >= y10) t10 = times[i];
      if (t90 === null && pvSeries[i] >= y90) {
        t90 = times[i];
        break;
      }
    }
    if (t10 !== null && t90 !== null) riseTime = t90 - t10;
  }

  const tol = Math.max(0.5, Math.abs(deltaSp) * 0.02);
  let settlingTime = null;
  const firstPostStep = times.findIndex(t => t >= stepTime);
  if (firstPostStep !== -1 && Math.abs(pvSeries[pvSeries.length - 1] - setpoint) <= tol) {
    settlingTime = times[firstPostStep] - stepTime;
    for (let i = times.length - 2; i >= firstPostStep; i--) {
      if (Math.abs(pvSeries[i] - setpoint) > tol) {
        settlingTime = times[i + 1] - stepTime;
        break;
      }
    }
  }

  const steadyStateError = setpoint - pvSeries[pvSeries.length - 1];

  return {
    times,
    spSeries,
    pvSeries,
    uSeries,
    errSeries,
    metrics: {
      overshootPct: Number(overshootPct.toFixed(2)),
      riseTime: riseTime !== null ? Number(riseTime.toFixed(2)) : null,
      settlingTime: settlingTime !== null ? Number(settlingTime.toFixed(2)) : null,
      steadyStateError: Number(steadyStateError.toFixed(3)),
      iae: Number(iae.toFixed(2)),
      itae: Number(itae.toFixed(2))
    }
  };
}
