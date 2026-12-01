/**
 * @brief Both motors. Each wheel uses the speed line measured for the robot's
 * feedforward (ff_offset_pwm, ff_mm_s_per_pwm in lokum.json) and stops below
 * run_min_pwm.
 */
class MotorsModel_c {
  MotorModel_c left;
  MotorModel_c right;

  MotorsModel_c(JSONObject cfg) {
    // dead time and lag while moving, both wheels, from the A1 step tests
    // (bench/1.7_step_response/a1_print): 50 [48-52] ms and 66 [64-68] ms.
    // Not robot settings, so they aren't in lokum.json; batch runs can
    // override them (motor_dead_time_ms=0 is the old model).
    int deadMs = (int) cfg.getFloat("motor_dead_time_ms", 50);
    // batch-run switches for the ideal twin: motor_lag_ms=0 (instant),
    // motor_stall=0 (no stop below run_min_pwm)
    float lagMs = cfg.getFloat("motor_lag_ms", 66);
    boolean stall = cfg.getFloat("motor_stall", 1) > 0;
    left = new MotorModel_c(cfg.getFloat("left_ff_offset_pwm", 0), cfg.getFloat("left_ff_mm_s_per_pwm", 1.25),
      stall ? cfg.getFloat("left_run_min_pwm", 0) : 0, deadMs, lagMs);
    // diagnostic switch: the wheel really runs this many times its ff line
    left.scale = cfg.getFloat("left_motor_scale", 1);
    right = new MotorModel_c(cfg.getFloat("right_ff_offset_pwm", 0), cfg.getFloat("right_ff_mm_s_per_pwm", 1.25),
      stall ? cfg.getFloat("right_run_min_pwm", 0) : 0, deadMs, lagMs);
    right.scale = cfg.getFloat("right_motor_scale", 1);
  }

  void setPWM(float leftPwm, float rightPwm) {
    left.setPWM(leftPwm);
    right.setPWM(rightPwm);
  }

  void update(int dtMs) {
    left.update(dtMs);
    right.update(dtMs);
  }

  void reset() {
    left.reset();
    right.reset();
  }
}

class MotorModel_c {
  // first-order lag: time to get 63 % of the way to a new speed
  float lagMs = 66;

  float offsetPwm, mmPerSecPerPwm, minPwm;
  float scale = 1;   // real speed / ff line
  int pwm = 0;       // PWM the controller last set
  int applied = 0;   // PWM the wheel is responding to, deadMs later
  float speedMmS = 0;
  int deadMs;
  // PWM history, one slot per ms, for the dead time
  int[] history;
  int head = 0;

  MotorModel_c(float offsetPwmIn, float mmPerSecPerPwmIn, float minPwmIn, int deadMsIn, float lagMsIn) {
    lagMs = lagMsIn;
    offsetPwm = offsetPwmIn;
    mmPerSecPerPwm = mmPerSecPerPwmIn;
    minPwm = minPwmIn;
    deadMs = max(0, deadMsIn);
    history = new int[deadMs + 1];
  }

  // the robot truncates PWM to an int
  void setPWM(float value) { pwm = (int) constrain(value, -255, 255); }

  void reset() {
    pwm = 0;
    applied = 0;
    speedMmS = 0;
    java.util.Arrays.fill(history, 0);
  }

  float steadySpeed() {
    if (abs(applied) < minPwm) return 0;
    float v = max(0, (abs(applied) - offsetPwm) * mmPerSecPerPwm * scale);
    return applied > 0 ? v : -v;
  }

  void update(int dtMs) {
    for (int k = 0; k < dtMs; k++) {
      history[head] = pwm;
      head = (head + 1) % history.length;
      applied = history[head];   // the oldest entry: deadMs ago
      speedMmS = lagMs > 0 ? speedMmS + (steadySpeed() - speedMmS) * (1 - exp(-1.0 / lagMs)) : steadySpeed();
    }
  }
}
