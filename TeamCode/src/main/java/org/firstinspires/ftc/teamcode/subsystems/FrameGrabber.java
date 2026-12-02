package org.firstinspires.ftc.teamcode.subsystems;

import android.graphics.Canvas;

import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.Mat;
import org.opencv.imgcodecs.Imgcodecs;
import org.opencv.imgproc.Imgproc;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.atomic.AtomicInteger;

/**
 * Saves the next camera frame as a JPEG when asked, plus one line of JSON about it.
 *
 * Runs on the camera thread, so it only copies the frame there; a background thread does the slow
 * JPEG write. If writes fall behind, frames are dropped rather than slowing AprilTag detection.
 */
public final class FrameGrabber implements VisionProcessor {
    private static final int MAX_QUEUED = 4;

    private static final class Request {
        final File jpeg;
        final File info;
        final String json;

        Request(File jpeg, File info, String json) {
            this.jpeg = jpeg;
            this.info = info;
            this.json = json;
        }
    }

    private final ExecutorService writer = Executors.newSingleThreadExecutor(runnable -> {
        Thread thread = new Thread(runnable, "FrameGrabber");
        thread.setDaemon(true);
        return thread;
    });
    private final AtomicInteger queued = new AtomicInteger();
    private Request pending;
    private int dropped;

    /**
     * Saves the next frame to {@code jpeg} and appends {@code {"file", "capture_s", "state": json}}
     * to {@code info}. A request not yet served is replaced.
     */
    public synchronized void request(File jpeg, File info, String json) {
        pending = new Request(jpeg, info, json);
    }

    public int dropped() {
        return dropped;
    }

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
    }

    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
        Request request;
        synchronized (this) {
            request = pending;
            pending = null;
        }
        if (request == null) {
            return null;
        }
        if (queued.get() >= MAX_QUEUED) {
            dropped++;
            return null;
        }
        Mat copy = new Mat();
        // Frames arrive RGBA; JPEGs are written BGR.
        Imgproc.cvtColor(frame, copy, frame.channels() == 4 ? Imgproc.COLOR_RGBA2BGR : Imgproc.COLOR_RGB2BGR);
        queued.incrementAndGet();
        writer.execute(() -> {
            try {
                save(request, copy, captureTimeNanos / 1e9);
            } finally {
                copy.release();
                queued.decrementAndGet();
            }
        });
        return null;
    }

    @Override
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight,
                            float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) {
    }

    private static void save(Request request, Mat image, double captureSeconds) {
        File dir = request.jpeg.getParentFile();
        if (dir != null && !dir.isDirectory() && !dir.mkdirs()) {
            RobotLog.ee("FrameGrabber", "could not make %s", dir);
            return;
        }
        if (!Imgcodecs.imwrite(request.jpeg.getPath(), image)) {
            RobotLog.ee("FrameGrabber", "could not write %s", request.jpeg);
            return;
        }
        try (FileWriter info = new FileWriter(request.info, true)) {
            info.write(String.format(Locale.US, "{\"file\":\"%s\",\"capture_s\":%.3f,\"state\":%s}\n",
                    request.jpeg.getName(), captureSeconds, request.json));
        } catch (IOException e) {
            RobotLog.ee("FrameGrabber", e, "could not write %s", request.info);
        }
    }
}
