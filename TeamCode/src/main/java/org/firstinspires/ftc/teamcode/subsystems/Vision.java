package org.firstinspires.ftc.teamcode.subsystems;

import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.FocusControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.core.Cell;
import org.firstinspires.ftc.teamcode.core.Sighting;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.io.File;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.concurrent.TimeUnit;

/**
 * USB webcam reading the Hive's AprilTag clusters.
 *
 * SDK 12 reports BIOBUZZ tags as one AprilTagClusterDetection per Cell. Do not use its robotPose:
 * the library has no field position for the clusters, so it is not a field pose. See core.Field.
 */
public final class Vision {
    private final AprilTagProcessor tags;
    private final VisionPortal portal;
    private final FrameGrabber frames = new FrameGrabber();
    private boolean controlsSet;
    private long exposureMs = Constants.CAMERA_EXPOSURE_MS;
    private String cameraStatus = "";

    public Vision(HardwareMap hardwareMap) {
        tags = new AprilTagProcessor.Builder()
                .setTagLibrary(AprilTagGameDatabase.getBioBuzzTagLibrary())
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .build();
        tags.setDecimation(Constants.TAG_DECIMATION);
        portal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, Constants.WEBCAM))
                .setCameraResolution(new Size(640, 480))
                // Uncompressed YUY2 is the C920's heaviest USB mode; starting it reset the Control Hub.
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .addProcessor(tags)
                .addProcessor(frames)
                .build();
    }

    /** Saves the next frame to {@code jpeg} and a line about it to {@code info}. See {@link FrameGrabber}. */
    public void grabFrame(File jpeg, File info, String json) {
        frames.request(jpeg, info, json);
    }

    /** Returns clusters from any frame that arrived since the last call. */
    public List<Sighting> poll() {
        setControlsOnce();
        List<AprilTagDetection> detections = tags.getFreshDetections();
        if (detections == null) {
            return Collections.emptyList();
        }
        List<Sighting> sightings = new ArrayList<>();
        for (AprilTagDetection detection : detections) {
            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                Cell cell = Cell.fromClusterName(cluster.metadata.name);
                if (cell != null) {
                    sightings.add(new Sighting(cell, cluster.ftcPose.x, cluster.ftcPose.y, cluster.ftcPose.z,
                            cluster.ftcPose.roll, cluster.percentClusterFound,
                            cluster.frameAcquisitionNanoTime / 1e9));
                }
            }
        }
        return sightings;
    }

    /** For tuning: takes effect on the next {@link #poll}. Out-of-range values are clamped. */
    public void setExposureMs(long ms) {
        exposureMs = ms;
        controlsSet = false;
    }

    /** The exposure asked for, after clamping to what the camera allows. */
    public long exposureMs() {
        return exposureMs;
    }

    private void setControlsOnce() {
        if (controlsSet || portal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            return;
        }
        controlsSet = true;
        // Out-of-range values are silently rejected, which can leave the image black. Clamp to
        // what this camera reports, and leave it on auto if it has no manual exposure at all.
        ExposureControl exposure = portal.getCameraControl(ExposureControl.class);
        if (exposure == null || !exposure.isModeSupported(ExposureControl.Mode.Manual)) {
            cameraStatus = "auto exposure (no manual mode)";
        } else {
            exposure.setMode(ExposureControl.Mode.Manual);
            long minMs = exposure.getMinExposure(TimeUnit.MILLISECONDS);
            long maxMs = exposure.getMaxExposure(TimeUnit.MILLISECONDS);
            exposureMs = Math.max(minMs, Math.min(maxMs, exposureMs));
            exposure.setExposure(exposureMs, TimeUnit.MILLISECONDS);
            cameraStatus = "exposure " + exposureMs + "ms (" + minMs + "-" + maxMs + ")";

            GainControl gain = portal.getCameraControl(GainControl.class);
            if (gain != null) {
                int g = Math.max(gain.getMinGain(), Math.min(gain.getMaxGain(), Constants.CAMERA_GAIN));
                gain.setGain(g);
                cameraStatus += ", gain " + g + " (" + gain.getMinGain() + "-" + gain.getMaxGain() + ")";
            }
        }

        // Autofocus hunts while the robot moves, which blurs the tags. Lock it.
        FocusControl focus = portal.getCameraControl(FocusControl.class);
        if (focus != null && focus.isModeSupported(FocusControl.Mode.Fixed)) {
            focus.setMode(FocusControl.Mode.Fixed);
            if (focus.isFocusLengthSupported()) {
                double f = Math.max(focus.getMinFocusLength(), Math.min(focus.getMaxFocusLength(), Constants.CAMERA_FOCUS));
                focus.setFocusLength(f);
                cameraStatus += ", focus " + Math.round(f);
            } else {
                cameraStatus += ", focus fixed";
            }
        } else {
            cameraStatus += ", autofocus";
        }
    }

    /** Camera state and the exposure/gain actually applied, for telemetry. */
    public String status() {
        return portal.getCameraState() + (cameraStatus.isEmpty() ? "" : ", " + cameraStatus);
    }
}
