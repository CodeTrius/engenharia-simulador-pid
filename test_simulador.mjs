import test from "node:test";
import assert from "node:assert/strict";
import { computeTuning, simulatePid } from "./simulador.js";

test("FOPDT closed-loop converges to setpoint with IMC tuning", () => {
  const tuning = computeTuning("imc", { K: 1.2, tau: 4.0, theta: 0.8 });
  const res = simulatePid({
    plantType: "fopdt",
    K: 1.2,
    tau: 4.0,
    theta: 0.8,
    kp: tuning.kp,
    ki: tuning.ki,
    kd: tuning.kd,
    setpoint: 60,
    setpointInitial: 20,
    horizon: 40
  });
  assert.ok(Math.abs(res.metrics.steadyStateError) < 0.5, `Expected small error, got ${res.metrics.steadyStateError}`);
  assert.ok(res.metrics.overshootPct < 15, `Expected low overshoot with IMC, got ${res.metrics.overshootPct}%`);
});

test("Load disturbance is rejected by integral action", () => {
  const res = simulatePid({
    plantType: "fopdt",
    K: 1.0,
    tau: 3.0,
    theta: 0.4,
    kp: 2.5,
    ki: 1.1,
    kd: 0.3,
    setpoint: 50,
    setpointInitial: 50,
    stepTime: 0,
    disturbance: -15,
    disturbanceTime: 5,
    horizon: 35
  });
  assert.ok(Math.abs(res.metrics.steadyStateError) < 0.8, `Expected disturbance rejection, got error ${res.metrics.steadyStateError}`);
});

test("Anti-windup reduces overshoot after actuator saturation", () => {
  const base = {
    plantType: "fopdt",
    K: 1.5,
    tau: 6.0,
    theta: 0.5,
    kp: 4.0,
    ki: 3.0,
    kd: 0.0,
    setpoint: 95,
    setpointInitial: 10,
    horizon: 40
  };
  const withAw = simulatePid({ ...base, antiWindup: true });
  const noAw = simulatePid({ ...base, antiWindup: false });
  assert.ok(withAw.metrics.overshootPct <= noAw.metrics.overshootPct);
});

test("response outside tolerance at the end is not settled", () => {
  const res = simulatePid({kp:0, ki:0, kd:0, setpoint:80, setpointInitial:20, horizon:10});
  assert.equal(res.metrics.settlingTime, null);
});
test("step beyond simulation horizon is not settled", () => {
  assert.equal(simulatePid({stepTime:100, horizon:10}).metrics.settlingTime,null);
});
