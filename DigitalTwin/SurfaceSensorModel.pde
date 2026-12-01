class RobotSurface_c {
  int[] reading = new int[5];
}

/**
 * @brief Signed distance to the nearest black/white edge of the map, per
 * pixel: + inside black, - on white, in mm (1 px = 1 mm).
 * @details Exact Euclidean distance transform (Felzenszwalb and Huttenlocher),
 * worked out once per map. A pixel is black when it's under half brightness.
 */
class SurfaceField_c {
  int w, h;
  float[] d;

  SurfaceField_c(PImage image) {
    w = image.width;
    h = image.height;
    image.loadPixels();
    boolean[] dark = new boolean[w * h];
    for (int i = 0; i < w * h; i++) dark[i] = brightness(image.pixels[i]) < 127.5;
    float[] toWhite = distanceTo(dark, false);
    float[] toBlack = distanceTo(dark, true);
    d = new float[w * h];
    // the edge is half a pixel from the nearest pixel of the other colour
    for (int i = 0; i < w * h; i++) d[i] = dark[i] ? toWhite[i] - 0.5 : -(toBlack[i] - 0.5);
  }

  // distance from every pixel to the nearest pixel with dark == target
  float[] distanceTo(boolean[] dark, boolean target) {
    final float INF = 1e10;
    float[] f = new float[w * h];
    for (int i = 0; i < w * h; i++) f[i] = dark[i] == target ? 0 : INF;
    float[] col = new float[h], colOut = new float[h];
    for (int x = 0; x < w; x++) {
      for (int y = 0; y < h; y++) col[y] = f[y * w + x];
      edt1d(col, colOut, h);
      for (int y = 0; y < h; y++) f[y * w + x] = colOut[y];
    }
    float[] row = new float[w], rowOut = new float[w];
    for (int y = 0; y < h; y++) {
      for (int x = 0; x < w; x++) row[x] = f[y * w + x];
      edt1d(row, rowOut, w);
      for (int x = 0; x < w; x++) f[y * w + x] = sqrt(rowOut[x]);
    }
    return f;
  }

  // squared distance transform of a sampled function, along one line
  void edt1d(float[] f, float[] out, int n) {
    int[] v = new int[n];
    float[] z = new float[n + 1];
    int k = 0;
    v[0] = 0;
    z[0] = -Float.MAX_VALUE;
    z[1] = Float.MAX_VALUE;
    for (int q = 1; q < n; q++) {
      float s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2.0 * q - 2.0 * v[k]);
      while (s <= z[k]) {
        k--;
        s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2.0 * q - 2.0 * v[k]);
      }
      k++;
      v[k] = q;
      z[k] = s;
      z[k + 1] = Float.MAX_VALUE;
    }
    k = 0;
    for (int q = 0; q < n; q++) {
      while (z[k + 1] < q) k++;
      out[q] = (q - v[k]) * (q - v[k]) + f[v[k]];
    }
  }

  // distance at a point in pixel coordinates (pixel centres at i + 0.5);
  // off the map is far onto white
  float at(float u, float v) {
    float x = u - 0.5, y = v - 0.5;
    int x0 = floor(x), y0 = floor(y);
    if (x0 < 0 || y0 < 0 || x0 + 1 >= w || y0 + 1 >= h) return -100;
    float fx = x - x0, fy = y - y0;
    int i = y0 * w + x0;
    return lerp(lerp(d[i], d[i + 1], fx), lerp(d[i + w], d[i + w + 1], fx), fy);
  }
}

/**
 * @brief One surface sensor: sees the map through its measured spot and
 * scales from its own white level to its own black level (dnN_white/dnN_black
 * in lokum.json), plus a little noise.
 * @details Measured on the robot (bench/3.4_spatial_response/spread_cmd70_01_r41):
 * across a line edge each sensor's reading follows a Gaussian edge with its
 * own sigma (dnN_sigma_mm), and a printed 18-19 mm line reads as 15 mm
 * between the half-way points (line_width_mm). So the reading is
 * Phi((d - shift) / sigma), d the distance into the black from the nearest
 * edge and shift = (map line width - 15) / 2.
 */
class SurfaceSensorModel_c {
  // about 14-22 counts on the robot (bench/3.1_static_noise)
  float noise = 15;   // sensor_noise in a batch run (0 for the ideal twin)
  float cap = 0;      // sensor_cap in a batch run: readings stop here (0: no cap)

  String name;
  float localX;
  float localY;
  float white, black;
  float sigmaMm;   // 0: a point sensor
  float shiftMm;

  SurfaceSensorModel_c(String nameIn, float xMm, float yMm, float whiteIn, float blackIn,
    float sigmaIn, float shiftIn) {
    name = nameIn;
    localX = xMm;
    localY = yMm;
    white = whiteIn;
    black = blackIn;
    sigmaMm = sigmaIn;
    shiftMm = shiftIn;
  }

  int sample(SurfaceField_c field, float surfaceOffsetX, float surfaceOffsetY,
    float robotX, float robotY, float robotTheta) {
    float worldX = robotX + localX * cos(robotTheta) - localY * sin(robotTheta);
    float worldY = robotY + localX * sin(robotTheta) + localY * cos(robotTheta);
    float u = field.w / 2.0 + worldX - surfaceOffsetX;
    float v = field.h / 2.0 - worldY + surfaceOffsetY;
    float d = field.at(u, v) - shiftMm;
    float darkness = sigmaMm > 0 ? normalCdf(d / sigmaMm) : (d > 0 ? 1 : 0);
    float r = white + darkness * (black - white) + randomGaussian() * noise;
    return round(cap > 0 ? min(r, cap) : r);
  }

  // Abramowitz and Stegun 7.1.26, error under 2e-7
  float normalCdf(float z) {
    float x = abs(z) / sqrt(2);
    float t = 1 / (1 + 0.3275911 * x);
    float erf = 1 - (((((1.061405429 * t - 1.453152027) * t) + 1.421413741) * t - 0.284496736) * t
      + 0.254829592) * t * exp(-x * x);
    return z >= 0 ? 0.5 * (1 + erf) : 0.5 * (1 - erf);
  }

  void draw(float reading) {
    pushStyle();
    fill(map(reading, white, black, 220, 20));
    stroke(20);
    rectMode(CENTER);
    rect(localX, localY, 3, 3);
    popStyle();
  }
}
