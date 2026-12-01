import processing.net.*;
import processing.core.PApplet;
import java.net.*;

/** @brief Initial application-window width in screen pixels. */
final int WINDOW_WIDTH = 1000;
/** @brief Initial application-window height in screen pixels. */
final int WINDOW_HEIGHT = 800;
/** @brief Initial surface-image x offset from the world origin, in mm. */
final float SURFACE_OFFSET_X_MM = 135.0;
/** @brief Initial surface-image y offset from the world origin, in mm. */
final float SURFACE_OFFSET_Y_MM = 0.0;

/** @brief Application-level owner of the simulated robot and UI. */
Simulator simulator;

/** @brief Configures Processing's initial drawing surface. */
void settings() {
  size(WINDOW_WIDTH, WINDOW_HEIGHT);
}

/** @brief Creates the resizable simulator window and its application state. */
void setup() {
  
  // Keep a normal window (rather than fullscreen) so students can resize it
  // or place it beside their controller code. Starting at the display size
  // gives the same practical benefit as maximising it at launch.
  surface.setResizable(true);
  
  //surface.setSize(displayWidth, displayHeight);
  //surface.setLocation(0, 0);
  surface.setTitle("CW2026 Digital Twin");
  simulator = new Simulator(this, SURFACE_OFFSET_X_MM, SURFACE_OFFSET_Y_MM);

  // Batch runs with no window updates, then quit:
  // Processing cli --sketch=<path>/DigitalTwin --run batch <runs> <seconds> [cw|path] [key=value ...]
  // cw starts facing the other way round the course (clockwise).
  // path runs on the path reproduction course from its start pad.
  // key=value overrides a lokum.json setting for these runs only.
  // replay=<csv> replays a recorded robot run instead of following the line.
  if (args != null && args.length >= 3 && args[0].equals("batch")) {
    JSONObject cfg = simulator.loadConfig();
    boolean cw = false;
    String course = "a3";
    for (int i = 3; i < args.length; i++) {
      if (args[i].equals("cw")) {
        cw = true;
      } else if (args[i].equals("path")) {
        course = "path";
      } else if (args[i].startsWith("replay=")) {
        // replay=<logger CSV>: replay that recorded run with pure pursuit
        simulator.replayFile = args[i].substring(7);
      } else if (args[i].contains("=")) {
        String[] kv = split(args[i], '=');
        cfg.setFloat(kv[0], float(kv[1]));
        println("override " + kv[0] + " = " + kv[1]);
      }
    }
    simulator.useCourse(course, cfg);
    if (cw && course.equals("a3")) simulator.homeTheta += PI;
    // start_x_mm, start_y_mm, start_theta_deg move the start off the course's mark
    simulator.homeX += cfg.getFloat("start_x_mm", 0);
    simulator.homeY += cfg.getFloat("start_y_mm", 0);
    simulator.homeTheta += radians(cfg.getFloat("start_theta_deg", 0));
    // drop the empty sandbox log the constructor started
    simulator.closeRunLog();
    new java.io.File(sketchPath(simulator.logDir + "/" + simulator.runLogName)).delete();
    simulator.runBatch(int(args[1]), int(args[2]));
    exit();
  }
}

/** @brief Advances the application state and renders one frame. */
void draw() {
  simulator.update();
  simulator.draw();
}

/** @brief Forwards keyboard input to the simulator controls.
 * @see Simulator#handleKey(char, int)
 */
void keyPressed() {
  simulator.handleKey(key, keyCode);
}
