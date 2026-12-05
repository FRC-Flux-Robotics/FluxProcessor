package frc.flux.processor.analysis;

import frc.flux.processor.analysis.DigitalTwinCalibrator.MechanismFeedforwardFit;
import frc.lib.fluxfig.FluxWpiLogCodec.DoubleSample;
import java.util.ArrayList;
import java.util.List;

/**
 * Pure OLS regression helper for gated mechanism feedforward identification ({@code V = kG +
 * kS*sign(v) + kV*v + kA*a}).
 */
public final class OlsRegressionHelper {

  public static final double MIN_MECHANISM_R_SQUARED = 0.50;
  public static final int MIN_MECHANISM_SAMPLES = 10;
  public static final double MIN_VELOCITY_SPREAD_RPS = 3.0;

  private OlsRegressionHelper() {}

  /**
   * Fits mechanism feedforward constants {@code (kS, kV, kA, kG)} from voltage, velocity, and
   * position time series, returning {@code null} when excitation or {@code R^2 >= 0.50} gates fail.
   */
  public static MechanismFeedforwardFit fitFeedforwardSeries(
      String name,
      List<DoubleSample> volts,
      List<DoubleSample> vel,
      List<DoubleSample> pos,
      String gravityType,
      double gearRatio,
      double defaultKa,
      double defaultKg) {
    if (volts.size() < MIN_MECHANISM_SAMPLES || vel.size() < MIN_MECHANISM_SAMPLES) {
      return null;
    }

    boolean isElevator = "Elevator_Static".equalsIgnoreCase(gravityType);
    boolean isArm = "Arm_Cosine".equalsIgnoreCase(gravityType);
    double effGearRatio = (Double.isFinite(gearRatio) && gearRatio > 0.0) ? gearRatio : 1.0;

    double sumHoldG = 0.0;
    int holdCount = 0;
    if (isElevator || isArm) {
      for (DoubleSample vs : volts) {
        long ts = vs.timestampUs();
        double v = LogSeries.sampleDoubleAt(vel, ts, 0.0);
        if (Math.abs(v) < 0.25 && Math.abs(vs.value()) > 0.05 && Math.abs(vs.value()) < 3.5) {
          if (isElevator) {
            sumHoldG += vs.value();
            holdCount++;
          } else {
            double pRot = LogSeries.sampleDoubleAt(pos, ts, 0.0);
            double jointAngleRad = (pRot / effGearRatio) * 2.0 * Math.PI;
            double cosVal = Math.cos(jointAngleRad);
            if (Math.abs(cosVal) > 0.3) {
              sumHoldG += vs.value() / cosVal;
              holdCount++;
            }
          }
        }
      }
    }
    double kG =
        holdCount >= 3
            ? Math.max(0.0, Math.min(2.5, sumHoldG / holdCount))
            : ((isElevator || isArm) ? defaultKg : 0.0);

    List<double[]> rows = new ArrayList<>();
    double minAbsV = Double.POSITIVE_INFINITY;
    double maxAbsV = Double.NEGATIVE_INFINITY;
    for (int i = 1; i < vel.size(); i++) {
      DoubleSample curVel = vel.get(i);
      DoubleSample prevVel = vel.get(i - 1);
      double dt = (curVel.timestampUs() - prevVel.timestampUs()) / 1_000_000.0;
      if (dt <= 0.001 || dt > 0.5) {
        continue;
      }
      double v = curVel.value();
      if (!Double.isFinite(v) || Math.abs(v) < 1.0) {
        continue;
      }
      double appliedV = LogSeries.sampleDoubleAt(volts, curVel.timestampUs(), Double.NaN);
      if (!Double.isFinite(appliedV) || Math.abs(appliedV) < 0.3) {
        continue;
      }
      double gravTerm = 0.0;
      if (isElevator) {
        gravTerm = kG;
      } else if (isArm) {
        double pRot = LogSeries.sampleDoubleAt(pos, curVel.timestampUs(), 0.0);
        double jointAngleRad = (pRot / effGearRatio) * 2.0 * Math.PI;
        gravTerm = kG * Math.cos(jointAngleRad);
      }
      double netV = appliedV - gravTerm;
      double sign = Math.signum(v);
      if (netV * sign <= 0.0) {
        continue;
      }
      double a = (v - prevVel.value()) / dt;
      double absV = Math.abs(v);
      minAbsV = Math.min(minAbsV, absV);
      maxAbsV = Math.max(maxAbsV, absV);
      rows.add(new double[] {sign, v, a, netV});
    }

    int n = rows.size();
    if (n < MIN_MECHANISM_SAMPLES || (maxAbsV - minAbsV) < MIN_VELOCITY_SPREAD_RPS) {
      return null;
    }

    double[] ols3 = solve3x3Ols(rows);
    double kS;
    double kV;
    double kA;
    double rSquared;

    if (ols3 != null
        && Double.isFinite(ols3[0])
        && Double.isFinite(ols3[1])
        && Double.isFinite(ols3[2])
        && ols3[0] >= 0.0
        && ols3[1] > 0.0
        && ols3[2] >= 0.0
        && ols3[2] <= 0.5) {
      kS = ols3[0];
      kV = ols3[1];
      kA = ols3[2];
      rSquared = computeRSquared(rows, kS, kV, kA);
    } else {
      double sumV = 0.0;
      double sumY = 0.0;
      double sumVV = 0.0;
      double sumVY = 0.0;
      double sumYY = 0.0;
      for (double[] r : rows) {
        double x = Math.abs(r[1]);
        double y = r[3] * r[0];
        sumV += x;
        sumY += y;
        sumVV += x * x;
        sumVY += x * y;
        sumYY += y * y;
      }
      double denom = n * sumVV - sumV * sumV;
      double varY = n * sumYY - sumY * sumY;
      if (denom <= 1e-6 || varY <= 1e-9) {
        return null;
      }
      kV = (n * sumVY - sumV * sumY) / denom;
      kS = (sumY - kV * sumV) / n;
      double rNum = n * sumVY - sumV * sumY;
      rSquared = (rNum * rNum) / (denom * varY);

      double sumAccelRatio = 0.0;
      int accelCount = 0;
      for (double[] r : rows) {
        if (Math.abs(r[2]) >= 8.0) {
          double residual = r[3] - kS * r[0] - kV * r[1];
          double kaSample = residual / r[2];
          if (Double.isFinite(kaSample) && kaSample > 0.001 && kaSample < 0.25) {
            sumAccelRatio += kaSample;
            accelCount++;
          }
        }
      }
      kA = accelCount >= 3 ? (sumAccelRatio / accelCount) : defaultKa;
    }

    if (!Double.isFinite(rSquared)
        || rSquared < MIN_MECHANISM_R_SQUARED
        || !Double.isFinite(kV)
        || kV <= 0.0
        || !Double.isFinite(kS)
        || kS < -0.1) {
      return null;
    }

    kS = Math.max(0.01, Math.min(1.5, kS));
    kV = Math.max(0.01, Math.min(2.5, kV));
    kA = Math.max(0.001, Math.min(0.25, kA));
    rSquared = Math.max(0.0, Math.min(1.0, rSquared));

    return new MechanismFeedforwardFit(
        name, n, round4(kS), round4(kV), round4(kA), round4(kG), rSquared);
  }

  /** Solves 3x3 normal equations for {@code y = b0*x0 + b1*x1 + b2*x2} via partial pivoting. */
  public static double[] solve3x3Ols(List<double[]> rows) {
    double[][] a = new double[3][3];
    double[] b = new double[3];
    for (double[] r : rows) {
      double[] x = {r[0], r[1], r[2]};
      double y = r[3];
      for (int i = 0; i < 3; i++) {
        b[i] += x[i] * y;
        for (int j = 0; j < 3; j++) {
          a[i][j] += x[i] * x[j];
        }
      }
    }
    double det =
        a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
            - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
            + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
    if (!Double.isFinite(det) || Math.abs(det) < 1e-5) {
      return null;
    }
    double[][] aug = new double[3][4];
    for (int i = 0; i < 3; i++) {
      System.arraycopy(a[i], 0, aug[i], 0, 3);
      aug[i][3] = b[i];
    }
    for (int col = 0; col < 3; col++) {
      int pivot = col;
      for (int row = col + 1; row < 3; row++) {
        if (Math.abs(aug[row][col]) > Math.abs(aug[pivot][col])) {
          pivot = row;
        }
      }
      if (Math.abs(aug[pivot][col]) < 1e-9) {
        return null;
      }
      double[] tmp = aug[col];
      aug[col] = aug[pivot];
      aug[pivot] = tmp;
      double div = aug[col][col];
      for (int j = col; j < 4; j++) {
        aug[col][j] /= div;
      }
      for (int row = 0; row < 3; row++) {
        if (row != col) {
          double factor = aug[row][col];
          for (int j = col; j < 4; j++) {
            aug[row][j] -= factor * aug[col][j];
          }
        }
      }
    }
    return new double[] {aug[0][3], aug[1][3], aug[2][3]};
  }

  /** Computes coefficient of determination {@code R^2} for {@code y = kS*x0 + kV*x1 + kA*x2}. */
  public static double computeRSquared(List<double[]> rows, double kS, double kV, double kA) {
    double sumY = 0.0;
    for (double[] r : rows) {
      sumY += r[3];
    }
    double meanY = sumY / rows.size();
    double ssTot = 0.0;
    double ssRes = 0.0;
    for (double[] r : rows) {
      double pred = kS * r[0] + kV * r[1] + kA * r[2];
      double err = r[3] - pred;
      double dev = r[3] - meanY;
      ssRes += err * err;
      ssTot += dev * dev;
    }
    if (ssTot <= 1e-9) {
      return 0.0;
    }
    return 1.0 - (ssRes / ssTot);
  }

  private static double round4(double v) {
    return Math.round(v * 10000.0) / 10000.0;
  }
}
