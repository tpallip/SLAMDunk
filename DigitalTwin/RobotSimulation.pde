/**
 * @brief The simulated robot body, motors, encoders and surface sensors.
 * @details truth is where the robot really is. The controller never sees it;
 * it gets encoder counts and sensor readings, like on the real robot.
 */
class Robot_c {
  final float bodyRadiusMm = 50.0;
  final float COUNTS_PER_REV = 358.3;
  // DN1 to DN5 from the wheel axle centre, mm forward and left
  // (Pololu 3pi+ 32U4 drawing, item 4973)
  final float[] SENSOR_X = {28.0, 40.0, 41.5, 40.0, 28.0};
  final float[] SENSOR_Y = {30.0, 10.0, 0.0, -10.0, -30.0};

  float leftRadiusMm, rightRadiusMm, separationMm;
  long simulationMillis = 0;
  SurfaceField_c surfaceField;
  final float surfaceOffsetX;
  final float surfaceOffsetY;
  RobotSurface_c surface = new RobotSurface_c();
  MotorsModel_c motors;
  SurfaceSensorModel_c[] sensors = new SurfaceSensorModel_c[5];

  RobotPose_c truth = new RobotPose_c();
  float leftCounts = 0, rightCounts = 0;  // the encoders report the whole part
  // diagnostic switch (sensor_delay_ms, default 0): the sensors read where
  // the robot was this long ago
  float sensorDelayMs = 0;
  java.util.ArrayDeque<float[]> pastPoses = new java.util.ArrayDeque<float[]>();

  // mapLineWidthMm: the line's width on this map, for the sensors' spot model
  Robot_c(JSONObject cfg, PImage surfaceIn, float surfaceOffsetXIn, float surfaceOffsetYIn,
    float mapLineWidthMm) {
    leftRadiusMm = cfg.getFloat("left_wheel_radius_mm", 16.0);
    rightRadiusMm = cfg.getFloat("right_wheel_radius_mm", 16.0);
    separationMm = cfg.getFloat("wheel_separation_mm", 90.0);
    surfaceField = new SurfaceField_c(surfaceIn);
    surfaceOffsetX = surfaceOffsetXIn;
    surfaceOffsetY = surfaceOffsetYIn;
    motors = new MotorsModel_c(cfg);
    sensorDelayMs = cfg.getFloat("sensor_delay_ms", 0);
    // measured sensor levels, the same ones the robot normalises with, and
    // each sensor's measured spot (no _surface section, or sensor_spot=0 in a
    // batch run: point sensors, the original model)
    boolean spots = cfg.hasKey("_surface") && cfg.getFloat("sensor_spot", 1) > 0;
    JSONObject spot = spots ? cfg.getJSONObject("_surface") : null;
    float shift = spot != null ? (mapLineWidthMm - spot.getFloat("line_width_mm", mapLineWidthMm)) / 2 : 0;
    for (int i = 0; i < 5; i++) {
      String dn = "dn" + (i + 1);
      float sigma = spot != null ? spot.getFloat(dn + "_sigma_mm", 0) : 0;
      // a batch run can set one sensor's spot (dn1_sigma_mm=2.75)
      if (spot != null && cfg.hasKey(dn + "_sigma_mm")) sigma = cfg.getFloat(dn + "_sigma_mm");
      // diagnostic switch: true_dn<i>_white/_black are what the sensor really
      // reads, while the controller still normalises with dn<i>_white/_black
      float white = cfg.getFloat("true_" + dn + "_white", cfg.getFloat(dn + "_white", 400));
      float black = cfg.getFloat("true_" + dn + "_black", cfg.getFloat(dn + "_black", 2000));
      sensors[i] = new SurfaceSensorModel_c(dn.toUpperCase(), SENSOR_X[i], SENSOR_Y[i],
        white, black, sigma, shift);
      sensors[i].cap = cfg.getFloat("sensor_cap", 0);
      sensors[i].noise = cfg.getFloat("sensor_noise", 15);
    }
    resetForRun(0, 0, -PI / 2);
  }

  long getMillis() { return simulationMillis; }
  void advanceTime(int dtMs) { simulationMillis += dtMs; }

  void getSurfaceSensors() {
    float x = truth.x, y = truth.y, th = truth.theta;
    if (sensorDelayMs > 0) {
      // the pose sensorDelayMs ago, in a straight line between the two
      // stored poses either side of it (they are 10 ms apart)
      float target = simulationMillis - sensorDelayMs;
      float[] newer = {simulationMillis, truth.x, truth.y, truth.theta};
      for (float[] p : pastPoses) {
        if (p[0] <= target) {
          float f = newer[0] > p[0] ? (target - p[0]) / (newer[0] - p[0]) : 0;
          x = lerp(p[1], newer[1], f);
          y = lerp(p[2], newer[2], f);
          th = lerp(p[3], newer[3], f);
          break;
        }
        newer = p;
        x = p[1]; y = p[2]; th = p[3];   // not far enough back yet: the oldest so far
      }
    }
    for (int i = 0; i < sensors.length; i++) {
      surface.reading[i] = sensors[i].sample(surfaceField, surfaceOffsetX, surfaceOffsetY, x, y, th);
    }
  }

  int getLeftEncoderCount() { return floor(leftCounts); }
  int getRightEncoderCount() { return floor(rightCounts); }

  void setMotorPWM(float leftPwm, float rightPwm) {
    motors.setPWM(leftPwm, rightPwm);
  }

  // Put the robot down at a pose, stopped. The encoders keep their counts.
  void resetForRun(float x, float y, float theta) {
    truth.set(x, y, theta);
    motors.reset();
    pastPoses.clear();
  }

  void updatePhysics(int dtMs) {
    motors.update(dtMs);
    float left = motors.left.speedMmS * dtMs / 1000.0;
    float right = motors.right.speedMmS * dtMs / 1000.0;
    leftCounts += left / (TWO_PI * leftRadiusMm) * COUNTS_PER_REV;
    rightCounts += right / (TWO_PI * rightRadiusMm) * COUNTS_PER_REV;

    float distance = (left + right) / 2.0;
    truth.x += distance * cos(truth.theta);
    truth.y += distance * sin(truth.theta);
    truth.theta += (right - left) / separationMm;
    if (sensorDelayMs > 0) {
      // this step moves the robot to where it is dtMs later
      pastPoses.addFirst(new float[] {simulationMillis + dtMs, truth.x, truth.y, truth.theta});
      while (pastPoses.size() > sensorDelayMs / max(dtMs, 1) + 3) pastPoses.removeLast();
    }
  }

  float[] sensorReadings() {
    float[] r = new float[5];
    for (int i = 0; i < 5; i++) r[i] = surface.reading[i];
    return r;
  }

  void draw() {
    pushMatrix();
    translate(truth.x, truth.y);
    rotate(truth.theta);
    fill(190, 205, 220);
    stroke(40);
    strokeWeight(2);
    ellipse(0, 0, bodyRadiusMm, bodyRadiusMm);
    stroke(40, 100, 220);
    strokeWeight(3);
    line(0, 0, bodyRadiusMm * .72, 0);
    fill(40, 100, 220);
    noStroke();
    triangle(bodyRadiusMm * .92, 0, bodyRadiusMm * .62, bodyRadiusMm * .14,
      bodyRadiusMm * .62, -bodyRadiusMm * .14);
    for (int i = 0; i < sensors.length; i++) sensors[i].draw(surface.reading[i]);
    popMatrix();
  }
}
