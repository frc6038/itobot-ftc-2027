package org.firstinspires.ftc.teamcode.auto;

import org.firstinspires.ftc.teamcode.BuildConfig;
import org.firstinspires.ftc.teamcode.config.RobotConfig.Drive;
import org.firstinspires.ftc.teamcode.config.RobotConfig.Imu;
import org.firstinspires.ftc.teamcode.config.RobotConfig.Vision;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStreamWriter;
import java.nio.charset.StandardCharsets;
import java.util.UUID;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.TimeUnit;

/** Single producer. Disk, filename generation and final drain belong to the writer thread. */
final class AutoSession {
    private final ArrayBlockingQueue<String> queue = new ArrayBlockingQueue<>(128);
    private final Thread thread;
    private volatile String terminal;
    volatile String status = "opening";
    volatile String failure;
    private int records, dropped;

    static File directory() {
        return new File(org.firstinspires.ftc.robotcore.internal.system.AppUtil.FIRST_FOLDER, "itobot-auto");
    }

    static AutoSession open(Object mode) {
        AutoSession s = new AutoSession(directory(),
                BuildConfig.SOURCE_REVISION + " " + BuildConfig.BUILD_TYPE + " " + mode.getClass().getSimpleName());
        s.offer("config motors=" + Drive.FRONT_LEFT_NAME + "," + Drive.FRONT_RIGHT_NAME + ","
                + Drive.REAR_LEFT_NAME + "," + Drive.REAR_RIGHT_NAME + " directions="
                + Drive.FRONT_LEFT_DIRECTION + "," + Drive.FRONT_RIGHT_DIRECTION + ","
                + Drive.REAR_LEFT_DIRECTION + "," + Drive.REAR_RIGHT_DIRECTION
                + " useEncoders=" + Drive.USE_ENCODERS + " imu=" + Imu.LOGO_DIRECTION + "," + Imu.USB_DIRECTION
                + " camera=" + Vision.CAMERA_NAME + " dXYZm=" + Vision.CAMERA_DX_M + ","
                + Vision.CAMERA_DY_M + "," + Vision.CAMERA_DZ_M + " turnMax=" + MotionPrimitive.Turn.TURN_MAX_POWER
                + " aimRad=" + Vision.AIM_TOLERANCE_RADIANS);
        return s;
    }

    private long last, report;
    private String owner = "";

    void sample(String controller, long now, int[] ticks, double yaw, double rate,
                WheelSpeeds requested, WheelSpeeds applied, String details) {
        long dt = last == 0 ? 0 : now - last;
        last = now;
        if (owner.equals(controller) && now - report < 100_000_000L) return;
        owner = controller;
        report = now;
        offer("ns=" + now + " loopMs=" + dt * 1e-6 + " owner=" + owner + " enc="
                + java.util.Arrays.toString(ticks) + " yaw=" + yaw + " rate=" + rate
                + " requested=" + requested.frontLeft + "," + requested.frontRight
                + " applied=" + applied.frontLeft + "," + applied.frontRight + " " + details);
    }

    AutoSession(File directory, String build) {
        thread = new Thread(() -> write(directory, build), "ITOBOT-session");
        thread.setDaemon(true);
        thread.start();
    }

    void offer(String line) {
        if (terminal != null) return;
        if (records >= 4096 || !queue.offer(bound(line))) dropped++;
        else records++;
    }

    private static String bound(String line) {
        return line.length() <= 4096 ? line : line.substring(0, 4096);
    }

    void finish(String line) {
        if (terminal == null) terminal = bound(line) + " dropped=" + dropped;
    }

    void await(long ms) throws InterruptedException { thread.join(ms); }

    private void write(File directory, String build) {
        try {
            String id = System.currentTimeMillis() + "-" + UUID.randomUUID();
            if (!directory.isDirectory() && !directory.mkdirs() && !directory.isDirectory())
                throw new IOException("Cannot create " + directory);
            File file = new File(directory, id + ".log");
            if (!file.createNewFile()) throw new IOException("Duplicate session");
            try (BufferedWriter out = new BufferedWriter(new OutputStreamWriter(
                    new FileOutputStream(file), StandardCharsets.UTF_8))) {
                out.write("session=" + id + " source=" + build + "\n");
                out.flush();
                status = id;
                while (terminal == null || !queue.isEmpty()) {
                    String line = queue.poll(200, TimeUnit.MILLISECONDS);
                    if (line != null) {
                        out.write(line);
                        out.newLine();
                        out.flush();
                    }
                }
                out.write(terminal);
                out.newLine();
            }
        } catch (Exception e) {
            failure = e.toString();
            status = "FAILED " + failure;
        }
    }
}
