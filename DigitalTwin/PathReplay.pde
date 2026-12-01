/**
 * @brief The laptop side of tools/trajectory_controller.py, so the twin can
 * replay a recorded robot run with the same pure pursuit.
 * @details Each telemetry record the pose is compared with the recorded
 * path and a "cmd <v> <omega>" is queued for the controller, arriving
 * cmdDelayMs later (the WiFi round trip). The constants match the Python.
 */
class PathReplay_c {
  final float STEP = 2.0;     // path resampled every STEP mm
  final int SEARCH = 100;     // closest point searched this many points ahead
  final float MAX_OFF = 50;   // stop if this far from the path, mm

  float[][] path;             // placed at the start pose, odometry frame
  float[][] local;            // in the recording's start frame
  float speedMmS, lookaheadMm, separationMm, minWheelMmS, rampMs;
  int cmdDelayMs;

  boolean started = false, finished = false;
  long tStartMs = 0;
  int i = 0;
  String values = ",0,,,,,,";  // the replay columns for the current telemetry row
  int stopRows = 0;

  PathReplay_c(String recording, JSONObject cfg) {
    local = loadPath(recording);
    speedMmS = cfg.getFloat("replay_speed_mm_s", cfg.getFloat("line_speed_mm_s", 120));
    lookaheadMm = cfg.getFloat("replay_lookahead_mm", 50);
    cmdDelayMs = (int) cfg.getFloat("replay_cmd_delay_ms", 10);
    separationMm = cfg.getFloat("wheel_separation_mm", 84.43);
    minWheelMmS = cfg.getFloat("line_min_mm_s", 40);
    rampMs = cfg.getFloat("line_start_ramp_ms", 0);
    println("replay " + recording + ": path " + round(local.length * STEP) + " mm, "
      + speedMmS + " mm/s, lookahead " + lookaheadMm + " mm, command delay " + cmdDelayMs + " ms");
  }

  // The first signal = 1 stretch of a logger CSV, in the frame of its first
  // pose, every STEP mm (load_path in the Python).
  float[][] loadPath(String file) {
    Table t = loadTable(file, "header");
    int a = -1, b = -1;
    for (int r = 0; r < t.getRowCount(); r++) {
      boolean on = t.getFloat(r, "signal") == 1;
      if (on && a < 0) a = r;
      if (!on && a >= 0) { b = r; break; }
    }
    if (a < 0) throw new RuntimeException(file + " has no run with signal 1");
    if (b < 0) b = t.getRowCount();
    float x0 = t.getFloat(a, "x_mm"), y0 = t.getFloat(a, "y_mm"), th0 = t.getFloat(a, "theta_rad");
    float c = cos(th0), s = sin(th0);
    FloatList lx = new FloatList(), ly = new FloatList(), along = new FloatList();
    for (int r = a; r < b; r++) {
      float dx = t.getFloat(r, "x_mm") - x0, dy = t.getFloat(r, "y_mm") - y0;
      float px = c * dx + s * dy, py = -s * dx + c * dy;
      float d = along.size() == 0 ? 0 : along.get(along.size() - 1)
        + dist(lx.get(lx.size() - 1), ly.get(ly.size() - 1), px, py);
      // the robot stands still for a moment at the start
      if (along.size() > 0 && d <= along.get(along.size() - 1)) continue;
      lx.append(px);
      ly.append(py);
      along.append(d);
    }
    int n = (int) ceil(along.get(along.size() - 1) / STEP);
    float[][] out = new float[n][2];
    int k = 0;
    for (int j = 0; j < n; j++) {
      float at = j * STEP;
      while (k < along.size() - 2 && along.get(k + 1) < at) k++;
      float f = (at - along.get(k)) / (along.get(k + 1) - along.get(k));
      f = constrain(f, 0, 1);
      out[j][0] = lerp(lx.get(k), lx.get(k + 1), f);
      out[j][1] = lerp(ly.get(k), ly.get(k + 1), f);
    }
    return out;
  }

  void place(float x, float y, float th) {
    float c = cos(th), s = sin(th);
    path = new float[local.length][2];
    for (int j = 0; j < local.length; j++) {
      path[j][0] = x + c * local[j][0] - s * local[j][1];
      path[j][1] = y + s * local[j][0] + c * local[j][1];
    }
  }

  // After the controller has published a telemetry row: what the laptop does
  // with it. Commands reach the controller cmdDelayMs later.
  void onTelemetry(Controller_c ctl, long now) {
    float x = ctl.odometry.pose.x, y = ctl.odometry.pose.y, th = ctl.odometry.pose.theta;
    if (!started) {
      // the first record gives the start pose; driving starts from the next
      place(x, y, th);
      tStartMs = now;
      started = true;
      values = ",0,,,,,,";
      return;
    }
    if (finished) {
      values = ",0,,,,,,";
      return;
    }
    float v = speedMmS;
    if (rampMs > 0 && now - tStartMs < rampMs) {
      float k = (now - tStartMs) / rampMs;
      v *= k * k * (3 - 2 * k);
    }

    // closest point, searched forwards only
    int best = 0;
    float bestD = Float.MAX_VALUE;
    for (int j = i; j < min(i + SEARCH, path.length); j++) {
      float d = dist(path[j][0], path[j][1], x, y);
      if (d < bestD) { bestD = d; best = j - i; }
    }
    i += best;
    // sideways distance to the path, + = robot left of it
    int j = min(i + 1, path.length - 1);
    float tx = path[j][0] - path[j - 1][0], ty = path[j][1] - path[j - 1][1];
    float norm = sqrt(tx * tx + ty * ty);
    float off = ((x - path[j - 1][0]) * -ty + (y - path[j - 1][1]) * tx) / norm;
    // past the end: along the last segment beyond the last point
    int last = path.length - 1;
    float ex = path[last][0] - path[last - 1][0], ey = path[last][1] - path[last - 1][1];
    if (i >= path.length - 2 && (x - path[last][0]) * ex + (y - path[last][1]) * ey >= 0) {
      ctl.queueCommand(now + cmdDelayMs, true, 0, 0);
      finished = true;
      values = ",0,,,,,,";
      println("replay: end of the path, stopped");
      return;
    }
    if (abs(off) > MAX_OFF) {
      ctl.queueCommand(now + cmdDelayMs, true, 0, 0);
      finished = true;
      values = ",0,,,,,,";
      println("replay: " + round(off) + " mm off the path at " + round(i * STEP) + " mm, stopped");
      return;
    }
    int k = last;
    for (int m = i; m < path.length; m++) {
      if (dist(path[m][0], path[m][1], x, y) >= lookaheadMm) { k = m; break; }
    }
    float dx = path[k][0] - x, dy = path[k][1] - y;
    float c = cos(th), s = sin(th);
    float lx = c * dx + s * dy, ly = -s * dx + c * dy;
    float omega = v * 2 * ly / max(lx * lx + ly * ly, 1e-6);
    // as the follower: the inner wheel never below line_min_mm_s
    float maxOmega = max(v - minWheelMmS, 0) / (separationMm / 2);
    omega = constrain(omega, -maxOmega, maxOmega);
    // the Python sends v to 1 decimal and omega in deg/s to 2
    float vCmd = round(v * 10) / 10.0;
    float omegaDeg = round(degrees(omega) * 100) / 100.0;
    ctl.queueCommand(now + cmdDelayMs, false, vCmd, omegaDeg);
    values = String.format(java.util.Locale.ROOT, ",1,%d,%.1f,%.2f,%d,%.1f,%.2f",
      i, i * STEP, off, k, vCmd, omegaDeg);
  }
}
