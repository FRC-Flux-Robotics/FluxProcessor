package frc.flux.processor.analysis;

/**
 * Pure-Java 17 deterministic SE(3) / SO(3) rigid-body kinematics, WPILib NWU Euler conversions,
 * exact Kabsch/SVD {@code SO(3)} projection, and Cholesky linear algebra for offline camera
 * extrinsic calibration and AprilTag field-map SLAM.
 *
 * <p>Coordinate convention: WPILib NWU right-handed frame ({@code +X} forward, {@code +Y} left,
 * {@code +Z} up) with intrinsic Z-Y-X Euler angles {@code R = Rz(yaw) * Ry(pitch) * Rx(roll)},
 * where negative pitch tilts upward ({@code +Z}) and positive yaw rotates counter-clockwise.
 */
public final class Se3Math {

  /** Immutable rigid transform in {@code SE(3)} represented by translation and 3x3 rotation. */
  public record Se3(double x, double y, double z, double[][] r) {

    public static final Se3 IDENTITY = new Se3(0.0, 0.0, 0.0, identity3());

    public Se3 {
      r = copy3(r);
    }

    public static Se3 fromTranslationEuler(
        double x, double y, double z, double rollRad, double pitchRad, double yawRad) {
      return new Se3(x, y, z, fromEulerZyx(rollRad, pitchRad, yawRad));
    }

    public static Se3 fromTranslationQuaternion(
        double x, double y, double z, double qw, double qx, double qy, double qz) {
      return new Se3(x, y, z, fromQuaternion(qw, qx, qy, qz));
    }

    public static Se3 fromPlanar(double x, double y, double yawRad) {
      return new Se3(x, y, 0.0, fromEulerZyx(0.0, 0.0, yawRad));
    }

    public Se3 compose(Se3 other) {
      double[][] rNew = matMul(this.r, other.r);
      double[] tRot = matVec(this.r, other.x, other.y, other.z);
      return new Se3(this.x + tRot[0], this.y + tRot[1], this.z + tRot[2], rNew);
    }

    public Se3 inverse() {
      double[][] rt = transpose(this.r);
      double[] tInv = matVec(rt, -this.x, -this.y, -this.z);
      return new Se3(tInv[0], tInv[1], tInv[2], rt);
    }

    public double[] transformPoint(double px, double py, double pz) {
      double[] rot = matVec(this.r, px, py, pz);
      return new double[] {this.x + rot[0], this.y + rot[1], this.z + rot[2]};
    }

    public double[] eulerZyxRad() {
      return toEulerZyx(this.r);
    }

    public Se3 withPerturbation(double dx, double dy, double dz, double rx, double ry, double rz) {
      double[][] rUpdated = projectToSo3(matMul(this.r, so3Exp(rx, ry, rz)));
      return new Se3(this.x + dx, this.y + dy, this.z + dz, rUpdated);
    }
  }

  private Se3Math() {}

  public static double[][] identity3() {
    return new double[][] {
      {1.0, 0.0, 0.0},
      {0.0, 1.0, 0.0},
      {0.0, 0.0, 1.0}
    };
  }

  public static double[][] copy3(double[][] m) {
    return new double[][] {
      {m[0][0], m[0][1], m[0][2]},
      {m[1][0], m[1][1], m[1][2]},
      {m[2][0], m[2][1], m[2][2]}
    };
  }

  public static double[][] transpose(double[][] a) {
    return new double[][] {
      {a[0][0], a[1][0], a[2][0]},
      {a[0][1], a[1][1], a[2][1]},
      {a[0][2], a[1][2], a[2][2]}
    };
  }

  public static double[][] matMul(double[][] a, double[][] b) {
    double[][] c = new double[3][3];
    for (int i = 0; i < 3; i++) {
      for (int j = 0; j < 3; j++) {
        c[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
      }
    }
    return c;
  }

  public static double[] matVec(double[][] a, double vx, double vy, double vz) {
    return new double[] {
      a[0][0] * vx + a[0][1] * vy + a[0][2] * vz,
      a[1][0] * vx + a[1][1] * vy + a[1][2] * vz,
      a[2][0] * vx + a[2][1] * vy + a[2][2] * vz
    };
  }

  public static double[][] fromEulerZyx(double rollRad, double pitchRad, double yawRad) {
    double cr = Math.cos(rollRad);
    double sr = Math.sin(rollRad);
    double cp = Math.cos(pitchRad);
    double sp = Math.sin(pitchRad);
    double cy = Math.cos(yawRad);
    double sy = Math.sin(yawRad);
    return new double[][] {
      {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr},
      {sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr},
      {-sp, cp * sr, cp * cr}
    };
  }

  public static double[] toEulerZyx(double[][] r) {
    double sinPitch = clamp(-r[2][0], -1.0, 1.0);
    double pitch = Math.asin(sinPitch);
    double roll;
    double yaw;
    if (Math.abs(Math.cos(pitch)) > 1e-6) {
      roll = Math.atan2(r[2][1], r[2][2]);
      yaw = Math.atan2(r[1][0], r[0][0]);
    } else {
      roll = 0.0;
      yaw = Math.atan2(-r[0][1], r[1][1]);
    }
    return new double[] {roll, pitch, yaw};
  }

  public static double[][] fromQuaternion(double qw, double qx, double qy, double qz) {
    double norm = Math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
    if (norm < 1e-12) {
      return identity3();
    }
    double w = qw / norm;
    double x = qx / norm;
    double y = qy / norm;
    double z = qz / norm;
    return new double[][] {
      {1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)},
      {2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)},
      {2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)}
    };
  }

  public static double[][] so3Exp(double wx, double wy, double wz) {
    double theta2 = wx * wx + wy * wy + wz * wz;
    double theta = Math.sqrt(theta2);
    double a;
    double b;
    if (theta < 1e-6) {
      a = 1.0 - theta2 / 6.0;
      b = 0.5 - theta2 / 24.0;
    } else {
      a = Math.sin(theta) / theta;
      b = (1.0 - Math.cos(theta)) / theta2;
    }
    double[][] k = {
      {0.0, -wz, wy},
      {wz, 0.0, -wx},
      {-wy, wx, 0.0}
    };
    double[][] k2 = matMul(k, k);
    double[][] r = identity3();
    for (int i = 0; i < 3; i++) {
      for (int j = 0; j < 3; j++) {
        r[i][j] += a * k[i][j] + b * k2[i][j];
      }
    }
    return r;
  }

  public static double[] so3Log(double[][] r) {
    double trace = r[0][0] + r[1][1] + r[2][2];
    double cosTheta = clamp(0.5 * (trace - 1.0), -1.0, 1.0);
    double theta = Math.acos(cosTheta);
    double sx = r[2][1] - r[1][2];
    double sy = r[0][2] - r[2][0];
    double sz = r[1][0] - r[0][1];
    if (theta < 1e-6) {
      double scale = 0.5 * (1.0 + theta * theta / 6.0);
      return new double[] {scale * sx, scale * sy, scale * sz};
    }
    if (Math.PI - theta < 1e-4) {
      double[] bestCol = {r[0][0] + 1.0, r[1][0], r[2][0]};
      double bestNorm = norm3(bestCol);
      for (int col = 1; col < 3; col++) {
        double[] candidate = {
          r[0][col] + (col == 0 ? 1.0 : 0.0),
          r[1][col] + (col == 1 ? 1.0 : 0.0),
          r[2][col] + (col == 2 ? 1.0 : 0.0)
        };
        double n = norm3(candidate);
        if (n > bestNorm) {
          bestNorm = n;
          bestCol = candidate;
        }
      }
      if (bestNorm < 1e-12) {
        return new double[] {theta, 0.0, 0.0};
      }
      double ux = bestCol[0] / bestNorm;
      double uy = bestCol[1] / bestNorm;
      double uz = bestCol[2] / bestNorm;
      double dotSkew = ux * sx + uy * sy + uz * sz;
      if (dotSkew < -1e-9) {
        ux = -ux;
        uy = -uy;
        uz = -uz;
      }
      return new double[] {theta * ux, theta * uy, theta * uz};
    }
    double scale = theta / (2.0 * Math.sin(theta));
    return new double[] {scale * sx, scale * sy, scale * sz};
  }

  public static double rotationErrorRad(double[][] r1, double[][] r2) {
    double[] w = so3Log(matMul(transpose(r1), r2));
    return norm3(w);
  }

  /**
   * Projects an arbitrary 3x3 matrix {@code m} onto the nearest proper rotation matrix in {@code
   * SO(3)} maximizing {@code trace(R^T * M)} via symmetric Jacobi eigendecomposition of {@code M^T
   * M}.
   */
  public static double[][] projectToSo3(double[][] m) {
    double[][] s = matMul(transpose(m), m);
    double[][] v = identity3();
    for (int iter = 0; iter < 30; iter++) {
      int p = 0;
      int q = 1;
      double maxOff = Math.abs(s[0][1]);
      if (Math.abs(s[0][2]) > maxOff) {
        maxOff = Math.abs(s[0][2]);
        p = 0;
        q = 2;
      }
      if (Math.abs(s[1][2]) > maxOff) {
        maxOff = Math.abs(s[1][2]);
        p = 1;
        q = 2;
      }
      if (maxOff < 1e-15) {
        break;
      }
      double tau = (s[q][q] - s[p][p]) / (2.0 * s[p][q]);
      double t =
          tau >= 0.0
              ? 1.0 / (tau + Math.sqrt(1.0 + tau * tau))
              : -1.0 / (-tau + Math.sqrt(1.0 + tau * tau));
      double c = 1.0 / Math.sqrt(1.0 + t * t);
      double sn = t * c;
      double spp = s[p][p];
      double sqq = s[q][q];
      double spq = s[p][q];
      s[p][p] = c * c * spp - 2.0 * sn * c * spq + sn * sn * sqq;
      s[q][q] = sn * sn * spp + 2.0 * sn * c * spq + c * c * sqq;
      s[p][q] = 0.0;
      s[q][p] = 0.0;
      for (int r = 0; r < 3; r++) {
        if (r != p && r != q) {
          double srp = s[r][p];
          double srq = s[r][q];
          s[r][p] = c * srp - sn * srq;
          s[p][r] = s[r][p];
          s[r][q] = sn * srp + c * srq;
          s[q][r] = s[r][q];
        }
        double vrp = v[r][p];
        double vrq = v[r][q];
        v[r][p] = c * vrp - sn * vrq;
        v[r][q] = sn * vrp + c * vrq;
      }
    }

    int[] order = {0, 1, 2};
    double[] eig = {s[0][0], s[1][1], s[2][2]};
    for (int i = 0; i < 2; i++) {
      for (int j = i + 1; j < 3; j++) {
        if (eig[order[j]] > eig[order[i]]) {
          int tmp = order[i];
          order[i] = order[j];
          order[j] = tmp;
        }
      }
    }

    double[] v0 = {v[0][order[0]], v[1][order[0]], v[2][order[0]]};
    double[] v1 = {v[0][order[1]], v[1][order[1]], v[2][order[1]]};
    double[] v2 = cross(v0, v1);
    double lam0 = Math.max(0.0, eig[order[0]]);
    double lam1 = Math.max(0.0, eig[order[1]]);
    if (lam0 < 1e-18) {
      return identity3();
    }

    double[] u0 = scale(matVec(m, v0[0], v0[1], v0[2]), 1.0 / Math.sqrt(lam0));
    double[] u1;
    if (lam1 > 1e-12) {
      u1 = scale(matVec(m, v1[0], v1[1], v1[2]), 1.0 / Math.sqrt(lam1));
      double proj = dot(u0, u1);
      u1 =
          normalize(
              new double[] {u1[0] - proj * u0[0], u1[1] - proj * u0[1], u1[2] - proj * u0[2]});
    } else {
      double[] basis = Math.abs(u0[0]) < 0.9 ? new double[] {1, 0, 0} : new double[] {0, 1, 0};
      u1 = normalize(cross(u0, basis));
    }
    double[] u2 = cross(u0, u1);

    double[][] r = new double[3][3];
    for (int i = 0; i < 3; i++) {
      for (int j = 0; j < 3; j++) {
        r[i][j] = u0[i] * v0[j] + u1[i] * v1[j] + u2[i] * v2[j];
      }
    }
    return r;
  }

  /**
   * Solves symmetric positive-definite linear system {@code A * x = b} using Cholesky
   * factorization. Returns {@code null} if {@code A} is not numerically positive definite.
   */
  public static double[] solveSpdCholesky(double[][] a, double[] b) {
    int n = b.length;
    double[][] l = new double[n][n];
    for (int i = 0; i < n; i++) {
      for (int j = 0; j <= i; j++) {
        double sum = a[i][j];
        for (int k = 0; k < j; k++) {
          sum -= l[i][k] * l[j][k];
        }
        if (i == j) {
          if (!Double.isFinite(sum) || sum <= 1e-12) {
            return null;
          }
          l[i][j] = Math.sqrt(sum);
        } else {
          l[i][j] = sum / l[j][j];
        }
      }
    }
    double[] y = new double[n];
    for (int i = 0; i < n; i++) {
      double sum = b[i];
      for (int k = 0; k < i; k++) {
        sum -= l[i][k] * y[k];
      }
      y[i] = sum / l[i][i];
    }
    double[] x = new double[n];
    for (int i = n - 1; i >= 0; i--) {
      double sum = y[i];
      for (int k = i + 1; k < n; k++) {
        sum -= l[k][i] * x[k];
      }
      x[i] = sum / l[i][i];
      if (!Double.isFinite(x[i])) {
        return null;
      }
    }
    return x;
  }

  public static double wrapAngleRad(double rad) {
    double a = rad % (2.0 * Math.PI);
    if (a > Math.PI) {
      a -= 2.0 * Math.PI;
    } else if (a <= -Math.PI) {
      a += 2.0 * Math.PI;
    }
    return a;
  }

  public static double wrapAngleDeg(double deg) {
    return Math.toDegrees(wrapAngleRad(Math.toRadians(deg)));
  }

  public static double clamp(double v, double lo, double hi) {
    return Math.max(lo, Math.min(hi, v));
  }

  public static double norm3(double[] v) {
    return Math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
  }

  public static double dot(double[] a, double[] b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  }

  public static double[] cross(double[] a, double[] b) {
    return new double[] {
      a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]
    };
  }

  public static double[] scale(double[] a, double s) {
    return new double[] {a[0] * s, a[1] * s, a[2] * s};
  }

  public static double[] normalize(double[] a) {
    double n = norm3(a);
    return n < 1e-12 ? new double[] {1.0, 0.0, 0.0} : scale(a, 1.0 / n);
  }
}
