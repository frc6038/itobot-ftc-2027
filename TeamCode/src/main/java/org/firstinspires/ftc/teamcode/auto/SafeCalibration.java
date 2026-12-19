package org.firstinspires.ftc.teamcode.auto;

import java.io.*;
import java.nio.charset.StandardCharsets;
import java.util.Arrays;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/** SAFE drive scale only. No shooter, placement or movement authorizations are stored. */
final class SafeCalibration {
    static final int REPORTED_MM = 265;
    private static final Pattern TRAVEL = Pattern.compile(" ticks=\\[(-?\\d+), (-?\\d+), (-?\\d+)\\]");
    private static final Pattern RESULT = Pattern.compile("reason=Settled MEASURE ticks=([0-9.]+) ");
    private final File directory, profile;
    String source = "", reason = "";
    double ticks, scale = Double.NaN;
    int mm;
    boolean pendingImport, awaitingDistance;

    SafeCalibration(File directory) {
        this.directory = directory;
        profile = new File(directory, "safe-drive-v1.txt");
    }

    private void reject(String message) {
        scale = Double.NaN;
        reason = message;
    }

    void load() {
        try {
            if (profile.exists()) {
                try (BufferedReader in = reader(profile)) {
                    String line = in.readLine();
                    if (line == null || in.readLine() != null) throw new IOException("Incomplete profile");
                    if (line.startsWith("PENDING ")) {
                        reject("MEASURE interrupted or distance not confirmed: " + line.substring(8));
                        return;
                    }
                    String[] v = line.split(" ");
                    if (v.length == 3 && "SETTLED".equals(v[0])) {
                        source = v[1];
                        ticks = Double.parseDouble(v[2]);
                        mm = REPORTED_MM;
                        validate();
                        if (reason.isEmpty()) {
                            awaitingDistance = true;
                            reject("Confirm new travel in mm");
                        }
                        return;
                    }
                    if (v.length != 5 || !"SAFE1".equals(v[0])) throw new IOException("Invalid profile format");
                    source = v[1];
                    mm = Integer.parseInt(v[2]);
                    ticks = Double.parseDouble(v[3]);
                    validate();
                    if (reason.isEmpty() && scale != Double.parseDouble(v[4])) reject("Invalid profile scale");
                }
                return;
            }
            if (!directory.isDirectory() && !directory.mkdirs() && !directory.isDirectory())
                throw new IOException("Session folder unavailable");
            File[] files = directory.listFiles((dir, name) -> name.endsWith(".log"));
            if (files == null) throw new IOException("Session folder unavailable");
            Arrays.sort(files, (a, b) -> b.getName().compareTo(a.getName()));
            for (File file : files) if (recover(file)) return;
            // Fresh installation only. Never override a damaged or interrupted trial.
            // e39b535 session 1797706559123 recorded this exact persistent profile.
            source = "1797704248041-28dd98c7-b047-48a8-ad24-6bddd39b149d.log";
            mm = REPORTED_MM;
            ticks = 387.75;
            validate();
            pendingImport = reason.isEmpty();
        } catch (IOException | NumberFormatException e) {
            reject("Calibration read failed: " + e.getMessage());
        }
    }

    private static BufferedReader reader(File f) throws IOException {
        return new BufferedReader(new InputStreamReader(new FileInputStream(f), StandardCharsets.UTF_8));
    }

    private boolean recover(File file) throws IOException {
        try (BufferedReader in = reader(file)) {
            String header = in.readLine();
            if (header == null || !header.endsWith(" CompetitionPathDryRun")) return false;
            String line, end = null;
            boolean started = false;
            while ((line = in.readLine()) != null) {
                if (line.startsWith("start ")) {
                    if (!line.contains(" segment=MEASURE ")) return false;
                    source = file.getName();
                    started = true;
                    if (!line.contains("driveEncoders=FL,FR,RL ") || !line.endsWith(" approved=true")) {
                        reject("MEASURE not approved or wrong encoder layout");
                        return true;
                    }
                }
                if (started) end = line;
            }
            if (!started) return false; // INIT/STOP while entering mm is not a trial.
            if (!end.contains(" event=END ")) {
                reject("Latest MEASURE missing END");
                return true;
            }
            if (!end.contains(" state=COMPLETE ")) {
                int pos = end.indexOf(" reason=");
                reject("MEASURE failed: " + (pos < 0 ? "missing terminal reason"
                        : end.substring(pos + 8).split(" enc=", 2)[0]));
                return true;
            }
            Matcher travel = TRAVEL.matcher(end), result = RESULT.matcher(end);
            if (!end.contains(" primitive=MEASURE/P0 phase=Settled ")
                    || !end.contains(" applied=0.0,0.0 ") || !travel.find() || !result.find()) {
                reject("Missing settled MEASURE displacement or stopped motors");
                return true;
            }
            int fl = Integer.parseInt(travel.group(1)), fr = Integer.parseInt(travel.group(2));
            int rl = Integer.parseInt(travel.group(3));
            ticks = MotionPrimitive.forwardTicks(fl, fr, rl);
            if (fl <= 0 || fr <= 0 || rl <= 0 || Math.abs((long)fl - rl) > 60
                    || ticks != Double.parseDouble(result.group(1))) {
                reject("MEASURE encoder disagreement or terminal tick mismatch");
                return true;
            }
            mm = REPORTED_MM;
            validate();
            pendingImport = reason.isEmpty();
            return true;
        }
    }

    private void validate() {
        scale = DryRoute.measuredScale(mm, ticks);
        if (mm < 100 || mm > 600) reject("Travel outside 100-600 mm");
        else if (!Double.isFinite(scale) || ticks * 4 != Math.rint(ticks * 4))
            reject("Invalid settled ticks " + ticks + " (360-440 required)");
        else reason = "";
    }

    boolean begin(String id) {
        pendingImport = awaitingDistance = false;
        source = id;
        reject("MEASURE not completed");
        return write("PENDING " + id);
    }

    boolean settled(MotionPrimitive.Straight trial) {
        if (!trial.done || !trial.settled) {
            reject("MEASURE did not settle: " + trial.state);
            return false;
        }
        ticks = trial.position;
        mm = REPORTED_MM;
        validate();
        if (!reason.isEmpty() || !write("SETTLED " + source + " " + ticks)) return false;
        awaitingDistance = true;
        reject("Confirm new travel in mm");
        return true;
    }

    boolean save(int distanceMm) {
        if (!pendingImport && !awaitingDistance) return false;
        mm = distanceMm;
        validate();
        if (!reason.isEmpty() || !write("SAFE1 " + source + " " + mm + " " + ticks + " " + scale))
            return false;
        pendingImport = awaitingDistance = false;
        return true;
    }

    private boolean write(String line) {
        File tmp = new File(directory, profile.getName() + ".tmp");
        try {
            try (FileOutputStream out = new FileOutputStream(tmp)) {
                out.write((line + "\n").getBytes(StandardCharsets.UTF_8));
                out.getFD().sync();
            }
            if (!tmp.renameTo(profile)) throw new IOException("Cannot replace drive profile");
            return true;
        } catch (IOException e) {
            reject("Profile save failed: " + e.getMessage());
            return false;
        }
    }
}
