package frc.flux.processor.analysis;

import frc.flux.processor.analysis.CameraExtrinsicSolver.CameraEstimate;
import frc.flux.processor.analysis.CameraExtrinsicSolver.HypothesisFit;
import frc.flux.processor.analysis.CameraExtrinsicSolver.SpinObs;
import frc.flux.processor.analysis.Se3Math.Se3;
import frc.flux.processor.analysis.VisionObservationExtractor.RawTagObservation;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * Package-private damped Gauss-Newton SE(3) refinement helper for {@link CameraExtrinsicSolver}.
 */
final class CameraExtrinsicRefiner {

  private CameraExtrinsicRefiner() {}

  static HypothesisFit refineWithGaussNewton(
      Map<String, List<SpinObs>> obsByCamera,
      HypothesisFit initial,
      double lensZMeters,
      double tagDistMeters) {
    List<String> camKeys = new ArrayList<>(initial.perCamera().keySet());
    int numCams = camKeys.size();
    int dim = numCams * 5 + 1;
    double[] x = new double[numCams];
    double[] y = new double[numCams];
    double[][][] r = new double[numCams][][];
    for (int c = 0; c < numCams; c++) {
      CameraEstimate est = initial.perCamera().get(camKeys.get(c));
      x[c] = est.x();
      y[c] = est.y();
      r[c] = Se3Math.copy3(est.r());
    }
    double tagZ = initial.estimatedTagZ();
    double lambda = 1e-3;
    double currentCost =
        evaluateCost(
            obsByCamera,
            camKeys,
            x,
            y,
            lensZMeters,
            r,
            tagDistMeters,
            tagZ,
            initial.sPitch(),
            initial.sYaw());

    for (int iter = 0; iter < 10; iter++) {
      double[][] h = new double[dim][dim];
      double[] g = new double[dim];
      double eps = 1e-6;
      for (int c = 0; c < numCams; c++) {
        int base = c * 5;
        int[] idx = {base, base + 1, base + 2, base + 3, base + 4, dim - 1};
        for (SpinObs obs : obsByCamera.get(camKeys.get(c))) {
          double[] r0 =
              residual6(
                  obs,
                  x[c],
                  y[c],
                  lensZMeters,
                  r[c],
                  tagDistMeters,
                  tagZ,
                  initial.sPitch(),
                  initial.sYaw());
          double[][] jac = new double[6][6];
          for (int k = 0; k < 6; k++) {
            double[][] rc2 =
                (k >= 2 && k <= 4)
                    ? Se3Math.matMul(
                        r[c],
                        Se3Math.so3Exp(k == 2 ? eps : 0.0, k == 3 ? eps : 0.0, k == 4 ? eps : 0.0))
                    : r[c];
            double[] rk =
                residual6(
                    obs,
                    x[c] + (k == 0 ? eps : 0.0),
                    y[c] + (k == 1 ? eps : 0.0),
                    lensZMeters,
                    rc2,
                    tagDistMeters,
                    tagZ + (k == 5 ? eps : 0.0),
                    initial.sPitch(),
                    initial.sYaw());
            for (int row = 0; row < 6; row++) {
              jac[row][k] = (rk[row] - r0[row]) / eps;
            }
          }
          double w = obs.raw().weight();
          for (int row = 0; row < 6; row++) {
            double rw = (row < 3 ? 100.0 : 10.0) * w;
            for (int a = 0; a < 6; a++) {
              g[idx[a]] -= rw * jac[row][a] * r0[row];
              for (int b = a; b < 6; b++) {
                h[idx[a]][idx[b]] += rw * jac[row][a] * jac[row][b];
              }
            }
          }
        }
      }
      for (int i = 0; i < dim; i++) {
        for (int j = 0; j < i; j++) {
          h[i][j] = h[j][i];
        }
        h[i][i] += lambda * Math.max(1.0, h[i][i]);
      }

      double[] delta = Se3Math.solveSpdCholesky(h, g);
      if (delta == null) {
        lambda *= 10.0;
        continue;
      }
      double[] xCand = x.clone();
      double[] yCand = y.clone();
      double[][][] rCand = new double[numCams][][];
      for (int c = 0; c < numCams; c++) {
        int b = c * 5;
        xCand[c] += delta[b];
        yCand[c] += delta[b + 1];
        rCand[c] =
            Se3Math.projectToSo3(
                Se3Math.matMul(r[c], Se3Math.so3Exp(delta[b + 2], delta[b + 3], delta[b + 4])));
      }
      double tagZCand = tagZ + delta[dim - 1];
      double candCost =
          evaluateCost(
              obsByCamera,
              camKeys,
              xCand,
              yCand,
              lensZMeters,
              rCand,
              tagDistMeters,
              tagZCand,
              initial.sPitch(),
              initial.sYaw());
      if (candCost < currentCost) {
        x = xCand;
        y = yCand;
        r = rCand;
        tagZ = tagZCand;
        double drop = currentCost - candCost;
        currentCost = candCost;
        lambda = Math.max(1e-6, lambda * 0.3);
        if (drop < 1e-10) {
          break;
        }
      } else {
        lambda *= 5.0;
      }
    }

    Map<String, CameraEstimate> refinedMap = new LinkedHashMap<>();
    for (int c = 0; c < numCams; c++) {
      String camKey = camKeys.get(c);
      List<SpinObs> obsList = obsByCamera.get(camKey);
      double wSum = 0.0;
      double transSq = 0.0;
      double rotSq = 0.0;
      for (SpinObs obs : obsList) {
        double[] res =
            residual6(
                obs,
                x[c],
                y[c],
                lensZMeters,
                r[c],
                tagDistMeters,
                tagZ,
                initial.sPitch(),
                initial.sYaw());
        double w = obs.raw().weight();
        wSum += w;
        transSq += w * (res[0] * res[0] + res[1] * res[1] + res[2] * res[2]);
        rotSq += w * (res[3] * res[3] + res[4] * res[4] + res[5] * res[5]);
      }
      refinedMap.put(
          camKey,
          new CameraEstimate(
              camKey,
              x[c],
              y[c],
              lensZMeters,
              r[c],
              tagZ,
              Math.sqrt(transSq / wSum),
              Math.sqrt(rotSq / wSum),
              obsList.size()));
    }
    return new HypothesisFit(initial.sPitch(), initial.sYaw(), currentCost, tagZ, refinedMap);
  }

  private static double evaluateCost(
      Map<String, List<SpinObs>> obsByCamera,
      List<String> camKeys,
      double[] x,
      double[] y,
      double lensZ,
      double[][][] r,
      double tagDist,
      double tagZ,
      int sPitch,
      int sYaw) {
    double cost = 0.0;
    for (int c = 0; c < camKeys.size(); c++) {
      for (SpinObs obs : obsByCamera.get(camKeys.get(c))) {
        double[] res = residual6(obs, x[c], y[c], lensZ, r[c], tagDist, tagZ, sPitch, sYaw);
        double w = obs.raw().weight();
        cost += 100.0 * w * (res[0] * res[0] + res[1] * res[1] + res[2] * res[2]);
        cost += 10.0 * w * (res[3] * res[3] + res[4] * res[4] + res[5] * res[5]);
      }
    }
    return cost;
  }

  private static double[] residual6(
      SpinObs s,
      double xc,
      double yc,
      double zc,
      double[][] rc,
      double tagDist,
      double tagZ,
      int sPitch,
      int sYaw) {
    RawTagObservation obs = s.raw();
    Se3 camInWorld = Se3.fromPlanar(0.0, 0.0, s.gyroYawRad()).compose(new Se3(xc, yc, zc, rc));
    Se3 tagInWorld = Se3.fromTranslationEuler(tagDist, 0.0, tagZ, 0.0, 0.0, Math.PI);
    Se3 pred = camInWorld.inverse().compose(tagInWorld);
    double[][] rMeas =
        Se3Math.fromEulerZyx(obs.rollRad(), sPitch * obs.pitchRad(), sYaw * obs.yawRad());
    double[] rErr = Se3Math.so3Log(Se3Math.matMul(Se3Math.transpose(pred.r()), rMeas));
    return new double[] {
      pred.x() - obs.tx(), pred.y() - obs.ty(), pred.z() - obs.tz(), rErr[0], rErr[1], rErr[2]
    };
  }
}
