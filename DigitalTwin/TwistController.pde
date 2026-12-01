/**
 * @brief The "cmd <v> <omega>" controller, line for line the same as
 * StampC3_Template/TwistController.cpp: wheel targets v -/+ omega*B/2, and a
 * P term on the right - left distance so the heading follows the command.
 * @note The slow-down-and-trim stop isn't here: the path replay ends with
 * "stop", which cuts the motors without it.
 */
class TwistController_c {
  float kp = 4.0;
  float maxErrorMm = 20.0;
  float maxSpeedMmS = 250.0;
  float accelMmS2 = 0.0;

  boolean active = false;
  float leftCommandMmS = 0, rightCommandMmS = 0;
  float leftTargetMmS = 0, rightTargetMmS = 0;
  int leftStart = 0, rightStart = 0;
  float leftMmPerCount = 1, rightMmPerCount = 1;
  float wantedDiffMm = 0, errorMm = 0;

  void set(float vMmS, float omegaDegS, float separationMm, int leftCount, int rightCount,
           float leftMmPerCountIn, float rightMmPerCountIn) {
    float halfDiff = radians(omegaDegS) * separationMm / 2.0;
    leftCommandMmS = vMmS - halfDiff;
    rightCommandMmS = vMmS + halfDiff;
    leftMmPerCount = leftMmPerCountIn;
    rightMmPerCount = rightMmPerCountIn;
    if (!active) {
      leftStart = leftCount;
      rightStart = rightCount;
      leftTargetMmS = 0;
      rightTargetMmS = 0;
      wantedDiffMm = 0;
      errorMm = 0;
      active = true;
    }
  }

  void stop() {
    active = false;
    leftTargetMmS = 0;
    rightTargetMmS = 0;
    errorMm = 0;
  }

  // wheel speed targets {left, right}, mm/s
  float[] update(int leftCount, int rightCount, float dtS) {
    if (!active) return new float[] {0, 0};

    // targets move towards the command at accel_mm_s2, keeping the curvature
    float leftChange = leftCommandMmS - leftTargetMmS;
    float rightChange = rightCommandMmS - rightTargetMmS;
    float largest = max(abs(leftChange), abs(rightChange));
    float allowed = accelMmS2 * dtS;
    if (accelMmS2 > 0 && largest > allowed) {
      leftTargetMmS += leftChange * allowed / largest;
      rightTargetMmS += rightChange * allowed / largest;
    } else {
      leftTargetMmS = leftCommandMmS;
      rightTargetMmS = rightCommandMmS;
    }
    float leftMm = (leftCount - leftStart) * leftMmPerCount;
    float rightMm = (rightCount - rightStart) * rightMmPerCount;
    float diffMm = rightMm - leftMm;

    wantedDiffMm += (rightTargetMmS - leftTargetMmS) * dtS;

    // the error is held within maxErrorMm so a stuck wheel can't build up a debt
    errorMm = wantedDiffMm - diffMm;
    if (errorMm > maxErrorMm) {
      errorMm = maxErrorMm;
      wantedDiffMm = diffMm + maxErrorMm;
    } else if (errorMm < -maxErrorMm) {
      errorMm = -maxErrorMm;
      wantedDiffMm = diffMm - maxErrorMm;
    }

    float correction = kp * errorMm;
    float left = leftTargetMmS - correction / 2.0;
    float right = rightTargetMmS + correction / 2.0;

    // both scaled down together if either is too fast
    float fastest = max(abs(left), abs(right));
    if (fastest > maxSpeedMmS) {
      left *= maxSpeedMmS / fastest;
      right *= maxSpeedMmS / fastest;
    }
    return new float[] {left, right};
  }
}
