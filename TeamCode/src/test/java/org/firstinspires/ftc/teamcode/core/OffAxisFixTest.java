package org.firstinspires.ftc.teamcode.core;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

import java.util.Collections;

/** Auto, Nov 21: parked red robot saw BLUE_SCORING 75 deg off its opening; the fixes wandered 10 in. */
public class OffAxisFixTest {
    @Test
    public void steepSideViewsAreIgnored() {
        Pose2d truth = new Pose2d(-35, -50, Math.toRadians(-92));
        Pose2d claimed = new Pose2d(-30, -40, truth.heading); // Where the steep view put it.
        assertEquals(75, TagLocalizer.offAxisDegrees(claimed, Cell.BLUE_SCORING), 2);

        PoseEstimator estimator = new PoseEstimator();
        estimator.update(0, 0, 0);
        estimator.setPose(truth, true);
        for (int i = 1; i <= 10; i++) {
            estimator.update(i * 0.05, 0, 0);
            TagLocalizer.apply(Collections.singletonList(
                    TagLocalizerTest.sightingFrom(claimed, Cell.BLUE_SCORING, i * 0.05)), estimator, new HiveTracker());
        }
        assertEquals(truth.x, estimator.pose().x, 1e-6);
        assertEquals(truth.y, estimator.pose().y, 1e-6);
    }

    @Test
    public void shotSpotViewsStillCount() {
        // The widest shot spots are 30 deg off; the robot must still fix from them.
        Pose2d truth = new Pose2d(16.45 + 41.5 * Math.cos(Math.toRadians(30)), 12.75 + 41.5 * Math.sin(Math.toRadians(30)), Math.PI);
        PoseEstimator estimator = new PoseEstimator();
        estimator.update(0, 0, 0);
        estimator.setPose(new Pose2d(truth.x + 4, truth.y, truth.heading), true);
        estimator.update(0.05, 0, 0);
        TagLocalizer.apply(Collections.singletonList(
                TagLocalizerTest.sightingFrom(truth, Cell.BLUE_AUDIENCE, 0.05)), estimator, new HiveTracker());
        assertEquals("a 4 in correction, applied at FIX_GAIN", truth.x + 4 * (1 - org.firstinspires.ftc.teamcode.Constants.FIX_GAIN),
                estimator.pose().x, 1e-6);
    }
}
