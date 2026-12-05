package frc.flux.processor.analysis;

import frc.flux.processor.model.RobotProfile;
import frc.flux.processor.model.RunAnalysisReport.CornerMetrics;
import frc.lib.fluxfig.FluxWpiLogCodec.DoubleSample;
import frc.lib.fluxfig.FluxWpiLogCodec.ParsedLog;
import java.util.ArrayList;
import java.util.List;

/** 4-Corner Swerve drive and steer current symmetry analyzer. */
public final class SwerveSymmetryAnalyzer {

  /** 2027 per-module drive stator current safety ceiling (amps). */
  public static final double DRIVE_STATOR_LIMIT_AMPS = 60.0;

  private SwerveSymmetryAnalyzer() {}

  public static List<CornerMetrics> analyze(
      RobotProfile profile,
      List<ParsedLog> allLogs,
      ParsedLog driveLog,
      long minTsUs,
      long maxTsUs) {
    List<CornerMetrics> rawCorners = new ArrayList<>();
    String[] order = {"FL", "FR", "BL", "BR"};

    for (String key : order) {
      RobotProfile.CornerConfig cfg = profile.corners().get(key);
      if (cfg == null) {
        continue;
      }
      List<DoubleSample> dStator =
          LogSeries.findDoubleSeriesByTopic(allLogs, driveLog, cfg.driveStatorTopic());
      List<DoubleSample> dSupply =
          LogSeries.findDoubleSeriesByTopic(allLogs, driveLog, cfg.driveSupplyTopic());
      List<DoubleSample> dVel =
          LogSeries.findDoubleSeriesByTopic(allLogs, driveLog, cfg.driveVelocityTopic());
      List<DoubleSample> sStator =
          LogSeries.findDoubleSeriesByTopic(allLogs, driveLog, cfg.steerStatorTopic());

      if (!LogSeries.hasInWindowSample(dStator, minTsUs, maxTsUs)
          && !LogSeries.hasInWindowSample(dSupply, minTsUs, maxTsUs)
          && !LogSeries.hasInWindowSample(dVel, minTsUs, maxTsUs)
          && !LogSeries.hasInWindowSample(sStator, minTsUs, maxTsUs)) {
        continue;
      }

      double meanDStator = LogSeries.meanAbsActive(dStator, 2.0, minTsUs, maxTsUs);
      double peakDStator = LogSeries.maxAbs(dStator, minTsUs, maxTsUs);
      double meanDSupply = LogSeries.meanAbsActive(dSupply, 1.0, minTsUs, maxTsUs);
      double peakDVel = LogSeries.maxAbs(dVel, minTsUs, maxTsUs);
      double meanSStator = LogSeries.meanAbsActive(sStator, 1.0, minTsUs, maxTsUs);
      double peakSStator = LogSeries.maxAbs(sStator, minTsUs, maxTsUs);

      rawCorners.add(
          new CornerMetrics(
              key,
              cfg.driveMotorId(),
              cfg.steerMotorId(),
              meanDStator,
              peakDStator,
              meanDSupply,
              peakDVel,
              meanSStator,
              peakSStator,
              0.0,
              "PASS"));
    }

    List<Double> means =
        rawCorners.stream().map(CornerMetrics::meanDriveStatorAmps).sorted().toList();
    double rawMedian =
        means.size() == 4
            ? 0.5 * (means.get(1) + means.get(2))
            : (means.isEmpty() ? 0.0 : means.get(0));
    double medianMean = Math.max(1.0, rawMedian);

    List<CornerMetrics> result = new ArrayList<>(rawCorners.size());
    for (CornerMetrics c : rawCorners) {
      double asymPct =
          (rawMedian < 1.0 && c.meanDriveStatorAmps() < 1.0)
              ? 0.0
              : ((c.meanDriveStatorAmps() - medianMean) / medianMean) * 100.0;
      String status = "PASS";
      if (Math.abs(asymPct) > 35.0) {
        status = "FAIL";
      } else if (Math.abs(asymPct) > 22.0 || c.peakDriveStatorAmps() > DRIVE_STATOR_LIMIT_AMPS) {
        status = "WARN";
      }
      result.add(
          new CornerMetrics(
              c.corner(),
              c.driveId(),
              c.steerId(),
              c.meanDriveStatorAmps(),
              c.peakDriveStatorAmps(),
              c.meanDriveSupplyAmps(),
              c.peakDriveVelocityRps(),
              c.meanSteerStatorAmps(),
              c.peakSteerStatorAmps(),
              asymPct,
              status));
    }
    return result;
  }
}
