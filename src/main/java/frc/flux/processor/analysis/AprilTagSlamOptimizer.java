package frc.flux.processor.analysis;

import frc.flux.processor.analysis.AprilTagFieldSlamSolver.Keyframe;
import frc.flux.processor.analysis.AprilTagFieldSlamSolver.OdomEdge;
import frc.flux.processor.analysis.AprilTagFieldSlamSolver.PlanarPose;
import frc.flux.processor.analysis.AprilTagFieldSlamSolver.RobotToTagObs;
import frc.flux.processor.analysis.Se3Math.Se3;
import java.util.List;
import java.util.Map;

/**
 * Package-private deterministic Levenberg-Marquardt SE(3) pose-graph optimizer for {@link
 * AprilTagFieldSlamSolver}.
 */
final class AprilTagSlamOptimizer {

  private AprilTagSlamOptimizer() {}

  static void optimizeLevenbergMarquardt(
      List<Keyframe> keyframes,
      List<OdomEdge> edges,
      Map<Integer, Integer> tagIndexById,
      int anchorIdx,
      PlanarPose[] robotPoses,
      Se3[] tagPoses) {
    int numKf = keyframes.size();
    int numTags = tagPoses.length;
    int dim = numKf * 3 + numTags * 6;
    double lambda = 1e-2;
    double currentCost =
        evaluateGraphCost(keyframes, edges, tagIndexById, anchorIdx, robotPoses, tagPoses);

    for (int iter = 0; iter < 25; iter++) {
      double[][] h = new double[dim][dim];
      double[] g = new double[dim];
      accumulateObservationFactors(keyframes, tagIndexById, robotPoses, tagPoses, numKf, h, g);
      accumulateOdomFactors(edges, robotPoses, h, g);
      accumulateTagPriors(tagPoses, anchorIdx, numKf, h, g);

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

      PlanarPose[] candRobot = new PlanarPose[numKf];
      for (int k = 0; k < numKf; k++) {
        int b = k * 3;
        candRobot[k] =
            new PlanarPose(
                robotPoses[k].x() + delta[b],
                robotPoses[k].y() + delta[b + 1],
                Se3Math.wrapAngleRad(robotPoses[k].yaw() + delta[b + 2]));
      }
      Se3[] candTags = new Se3[numTags];
      for (int j = 0; j < numTags; j++) {
        int b = numKf * 3 + j * 6;
        candTags[j] =
            tagPoses[j].withPerturbation(
                delta[b], delta[b + 1], delta[b + 2], delta[b + 3], delta[b + 4], delta[b + 5]);
      }

      double candCost =
          evaluateGraphCost(keyframes, edges, tagIndexById, anchorIdx, candRobot, candTags);
      if (candCost < currentCost) {
        System.arraycopy(candRobot, 0, robotPoses, 0, numKf);
        System.arraycopy(candTags, 0, tagPoses, 0, numTags);
        double relDrop = (currentCost - candCost) / Math.max(1.0, currentCost);
        currentCost = candCost;
        lambda = Math.max(1e-6, lambda * 0.3);
        if (relDrop < 1e-8) {
          break;
        }
      } else {
        lambda *= 5.0;
      }
    }
  }

  static double[] computeObservationRms(
      List<Keyframe> keyframes,
      Map<Integer, Integer> tagIndexById,
      PlanarPose[] robotPoses,
      Se3[] tagPoses) {
    double transSq = 0.0;
    double rotSq = 0.0;
    int count = 0;
    for (int k = 0; k < keyframes.size(); k++) {
      for (RobotToTagObs obs : keyframes.get(k).observations()) {
        double[] r = obsResidual6(robotPoses[k], tagPoses[tagIndexById.get(obs.tagId())], obs);
        transSq += r[0] * r[0] + r[1] * r[1] + r[2] * r[2];
        rotSq += r[3] * r[3] + r[4] * r[4] + r[5] * r[5];
        count++;
      }
    }
    return count == 0
        ? new double[] {0.0, 0.0}
        : new double[] {Math.sqrt(transSq / count), Math.sqrt(rotSq / count)};
  }

  private static void accumulateObservationFactors(
      List<Keyframe> keyframes,
      Map<Integer, Integer> tagIndexById,
      PlanarPose[] robotPoses,
      Se3[] tagPoses,
      int numKf,
      double[][] h,
      double[] g) {
    double eps = 1e-6;
    for (int k = 0; k < numKf; k++) {
      PlanarPose rp = robotPoses[k];
      int kfBase = k * 3;
      for (RobotToTagObs obs : keyframes.get(k).observations()) {
        int j = tagIndexById.get(obs.tagId());
        Se3 tp = tagPoses[j];
        int tagBase = numKf * 3 + j * 6;
        double[] r0 = obsResidual6(rp, tp, obs);
        double sigmaT = 0.015 * (1.0 + 0.12 * obs.distanceMeters());
        double invVarT = obs.weight() / (sigmaT * sigmaT);
        double invVarR = obs.weight() / (0.025 * 0.025);
        double mah2 =
            invVarT * (r0[0] * r0[0] + r0[1] * r0[1] + r0[2] * r0[2])
                + invVarR * (r0[3] * r0[3] + r0[4] * r0[4] + r0[5] * r0[5]);
        double huber = mah2 > 9.0 ? 3.0 / Math.sqrt(mah2) : 1.0;

        double[][] jac = new double[6][9];
        for (int c = 0; c < 3; c++) {
          double[] rk =
              obsResidual6(
                  new PlanarPose(
                      rp.x() + (c == 0 ? eps : 0.0),
                      rp.y() + (c == 1 ? eps : 0.0),
                      rp.yaw() + (c == 2 ? eps : 0.0)),
                  tp,
                  obs);
          for (int row = 0; row < 6; row++) {
            jac[row][c] = (rk[row] - r0[row]) / eps;
          }
        }
        for (int c = 0; c < 6; c++) {
          double[] rk =
              obsResidual6(
                  rp,
                  tp.withPerturbation(
                      c == 0 ? eps : 0.0,
                      c == 1 ? eps : 0.0,
                      c == 2 ? eps : 0.0,
                      c == 3 ? eps : 0.0,
                      c == 4 ? eps : 0.0,
                      c == 5 ? eps : 0.0),
                  obs);
          for (int row = 0; row < 6; row++) {
            jac[row][3 + c] = (rk[row] - r0[row]) / eps;
          }
        }

        int[] idx = {
          kfBase,
          kfBase + 1,
          kfBase + 2,
          tagBase,
          tagBase + 1,
          tagBase + 2,
          tagBase + 3,
          tagBase + 4,
          tagBase + 5
        };
        for (int row = 0; row < 6; row++) {
          double w = huber * (row < 3 ? invVarT : invVarR);
          for (int a = 0; a < 9; a++) {
            g[idx[a]] -= w * jac[row][a] * r0[row];
            for (int b = a; b < 9; b++) {
              h[idx[a]][idx[b]] += w * jac[row][a] * jac[row][b];
            }
          }
        }
      }
    }
  }

  private static void accumulateOdomFactors(
      List<OdomEdge> edges, PlanarPose[] robotPoses, double[][] h, double[] g) {
    double eps = 1e-6;
    for (OdomEdge e : edges) {
      PlanarPose p0 = robotPoses[e.fromIdx()];
      PlanarPose p1 = robotPoses[e.toIdx()];
      double[] r0 = odomResidual3(p0, p1, e);
      double[][] jac = new double[3][6];
      for (int c = 0; c < 6; c++) {
        PlanarPose a =
            c < 3
                ? new PlanarPose(
                    p0.x() + (c == 0 ? eps : 0.0),
                    p0.y() + (c == 1 ? eps : 0.0),
                    p0.yaw() + (c == 2 ? eps : 0.0))
                : p0;
        PlanarPose b =
            c >= 3
                ? new PlanarPose(
                    p1.x() + (c == 3 ? eps : 0.0),
                    p1.y() + (c == 4 ? eps : 0.0),
                    p1.yaw() + (c == 5 ? eps : 0.0))
                : p1;
        double[] rk = odomResidual3(a, b, e);
        for (int row = 0; row < 3; row++) {
          jac[row][c] = (rk[row] - r0[row]) / eps;
        }
      }
      int b0 = e.fromIdx() * 3;
      int b1 = e.toIdx() * 3;
      int[] idx = {b0, b0 + 1, b0 + 2, b1, b1 + 1, b1 + 2};
      double[] invVar = {
        1.0 / (e.sigmaXy() * e.sigmaXy()),
        1.0 / (e.sigmaXy() * e.sigmaXy()),
        1.0 / (e.sigmaYaw() * e.sigmaYaw())
      };
      for (int row = 0; row < 3; row++) {
        for (int a = 0; a < 6; a++) {
          g[idx[a]] -= invVar[row] * jac[row][a] * r0[row];
          for (int b = a; b < 6; b++) {
            h[idx[a]][idx[b]] += invVar[row] * jac[row][a] * jac[row][b];
          }
        }
      }
    }
  }

  private static void accumulateTagPriors(
      Se3[] tagPoses, int anchorIdx, int numKf, double[][] h, double[] g) {
    double eps = 1e-6;
    double rollInvVar = 1.0 / (0.005 * 0.005);
    for (int j = 0; j < tagPoses.length; j++) {
      Se3 tp = tagPoses[j];
      int base = numKf * 3 + j * 6;
      addEulerAnglePrior(tp, 0, rollInvVar, base, eps, h, g);
      if (j == anchorIdx) {
        g[base] -= 1e6 * tp.x();
        h[base][base] += 1e6;
        g[base + 1] -= 1e6 * tp.y();
        h[base + 1][base + 1] += 1e6;
        addEulerAnglePrior(tp, 2, 1e6, base, eps, h, g);
      }
    }
  }

  private static void addEulerAnglePrior(
      Se3 tp, int eulerIdx, double invVar, int base, double eps, double[][] h, double[] g) {
    double angle0 = tp.eulerZyxRad()[eulerIdx];
    double[] jac = new double[3];
    for (int c = 0; c < 3; c++) {
      Se3 pert =
          tp.withPerturbation(
              0.0, 0.0, 0.0, c == 0 ? eps : 0.0, c == 1 ? eps : 0.0, c == 2 ? eps : 0.0);
      jac[c] = Se3Math.wrapAngleRad(pert.eulerZyxRad()[eulerIdx] - angle0) / eps;
    }
    for (int a = 0; a < 3; a++) {
      g[base + 3 + a] -= invVar * jac[a] * angle0;
      for (int b = a; b < 3; b++) {
        h[base + 3 + a][base + 3 + b] += invVar * jac[a] * jac[b];
      }
    }
  }

  private static double evaluateGraphCost(
      List<Keyframe> keyframes,
      List<OdomEdge> edges,
      Map<Integer, Integer> tagIndexById,
      int anchorIdx,
      PlanarPose[] robotPoses,
      Se3[] tagPoses) {
    double cost = 0.0;
    for (int k = 0; k < keyframes.size(); k++) {
      for (RobotToTagObs obs : keyframes.get(k).observations()) {
        double[] r = obsResidual6(robotPoses[k], tagPoses[tagIndexById.get(obs.tagId())], obs);
        double sigmaT = 0.015 * (1.0 + 0.12 * obs.distanceMeters());
        double invVarT = obs.weight() / (sigmaT * sigmaT);
        double invVarR = obs.weight() / (0.025 * 0.025);
        double mah2 =
            invVarT * (r[0] * r[0] + r[1] * r[1] + r[2] * r[2])
                + invVarR * (r[3] * r[3] + r[4] * r[4] + r[5] * r[5]);
        cost += mah2 > 9.0 ? (6.0 * Math.sqrt(mah2) - 9.0) : mah2;
      }
    }
    for (OdomEdge e : edges) {
      double[] r = odomResidual3(robotPoses[e.fromIdx()], robotPoses[e.toIdx()], e);
      cost += (r[0] * r[0] + r[1] * r[1]) / (e.sigmaXy() * e.sigmaXy());
      cost += (r[2] * r[2]) / (e.sigmaYaw() * e.sigmaYaw());
    }
    double rollInvVar = 1.0 / (0.005 * 0.005);
    for (int j = 0; j < tagPoses.length; j++) {
      double[] rpy = tagPoses[j].eulerZyxRad();
      cost += rollInvVar * rpy[0] * rpy[0];
      if (j == anchorIdx) {
        cost += 1e6 * (tagPoses[j].x() * tagPoses[j].x() + tagPoses[j].y() * tagPoses[j].y());
        cost += 1e6 * rpy[2] * rpy[2];
      }
    }
    return cost;
  }

  private static double[] obsResidual6(PlanarPose robotPose, Se3 tagPose, RobotToTagObs obs) {
    Se3 pred =
        Se3.fromPlanar(robotPose.x(), robotPose.y(), robotPose.yaw()).inverse().compose(tagPose);
    double[] rotErr =
        Se3Math.so3Log(Se3Math.matMul(Se3Math.transpose(pred.r()), obs.robotToTag().r()));
    return new double[] {
      pred.x() - obs.robotToTag().x(),
      pred.y() - obs.robotToTag().y(),
      pred.z() - obs.robotToTag().z(),
      rotErr[0],
      rotErr[1],
      rotErr[2]
    };
  }

  private static double[] odomResidual3(PlanarPose p0, PlanarPose p1, OdomEdge e) {
    double c = Math.cos(p0.yaw());
    double s = Math.sin(p0.yaw());
    double gx = p1.x() - p0.x();
    double gy = p1.y() - p0.y();
    return new double[] {
      c * gx + s * gy - e.dx(),
      -s * gx + c * gy - e.dy(),
      Se3Math.wrapAngleRad(Se3Math.wrapAngleRad(p1.yaw() - p0.yaw()) - e.dYaw())
    };
  }
}
