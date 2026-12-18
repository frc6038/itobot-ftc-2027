package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.Mission.Owner.*;
import static org.firstinspires.ftc.teamcode.auto.Mission.Stage.*;

/** One transition per tick. The caller releases the old owner and consumes entry once. */
final class Mission {
    // G407 limits CONTROL, not just storage. A pulse is never evidence that a ball left.
    static final int MAX_POLLEN = 4;
    static final long COLLECTION_MS = 3000;

    enum Mode {
        PRELOAD,
        PATH,
        FLOWER,
        COMPETITION
    }

    enum Owner {
        IDLE,
        PATH_FOLLOWER,
        LOCAL_MANEUVER,
        VISION_ALIGNMENT
    }

    enum Stage {
        P1(PATH_FOLLOWER, 5000, 1),
        FIRST(VISION_ALIGNMENT, 6000, 0),
        P2(PATH_FOLLOWER, 5500, 2),
        FACE(LOCAL_MANEUVER, 2500, 0),
        DEPLOY(IDLE, 3000, 0),
        APPROACH(LOCAL_MANEUVER, 3000, 3),
        LEFT(LOCAL_MANEUVER, 1200, 0),
        RIGHT(LOCAL_MANEUVER, 1200, 0),
        CENTER(LOCAL_MANEUVER, 1200, 0),
        RETREAT(LOCAL_MANEUVER, 3000, 0),
        RETRACT(IDLE, 3000, 0),
        P4(PATH_FOLLOWER, 7000, 4),
        P5(PATH_FOLLOWER, 4500, 5),
        P6(PATH_FOLLOWER, 5000, 6),
        SECOND(VISION_ALIGNMENT, 6000, 0),
        PARK(PATH_FOLLOWER, 5000, 7),
        DONE(IDLE, 0, 0);
        final Owner owner;
        final long limit;
        final int path;

        Stage(Owner owner, long limit, int path) {
            this.owner = owner;
            this.limit = limit;
            this.path = path;
        }
    }

    final Calibration config;
    final Mode mode;
    Stage stage = DONE;
    String reason = "";
    long entered, elapsed, collectionStart;
    private long previous, pulseStart, nextPulse;
    int cycles, attempts, interrupted;
    boolean feed, entry;
    boolean inventoryUnknown;

    Mission(Calibration c, Mode mode) {
        config = c;
        this.mode = mode;
    }

    void start() {
        if (!config.permitted(mode)) {
            abort("Unverified configuration");
            return;
        }
        inventoryUnknown = mode == Mode.FLOWER || mode == Mode.PATH;
        enter(
                mode == Mode.PRELOAD
                        ? FIRST
                        : mode == Mode.FLOWER ? FACE : mode == Mode.PATH ? config.testPath : P1);
    }

    private void enter(Stage next) {
        stage = next;
        entered = elapsed;
        entry = true;
        feed = false;
        if (stage == FIRST || stage == SECOND) {
            attempts = 0;
            nextPulse = elapsed;
        }
        if (stage == APPROACH) collectionStart = elapsed;
    }

    void abort(String why) {
        reason = why;
        enter(DONE);
    }

    // A partially issued pulse consumes a slot. Never retry a possibly ejected ball.
    void interruptFeed(long ms) {
        if (feed) {
            feed = false;
            interrupted++;
            nextPulse = ms + config.gapMs;
        }
    }

    private void shoot(boolean valid) {
        if (feed) {
            if (elapsed - pulseStart >= config.pulseMs) {
                feed = false;
                nextPulse = elapsed + config.gapMs;
            } else if (!valid) interruptFeed(elapsed);
            if (feed) return;
        }
        if (attempts == MAX_POLLEN) {
            if (stage == SECOND) enter(PARK);
            else if (mode == Mode.PRELOAD) enter(DONE);
            else if (!config.capacityLimited || remaining() < config.remainingCycleMs)
                abort("Cycle skipped: capacity or time");
            else enter(P2);
        } else if (valid && elapsed >= nextPulse) {
            attempts++;
            inventoryUnknown = true;
            pulseStart = elapsed;
            feed = true;
        }
    }

    boolean intake() {
        return feed
                || stage == APPROACH
                || stage == LEFT
                || stage == RIGHT
                || stage == CENTER
                || stage == RETREAT;
    }

    long age() {
        return elapsed - entered;
    }

    long remaining() {
        return config.deadline - elapsed;
    }

    void tick(long ms, boolean arrived, boolean aligned, boolean ready, String fault) {
        entry = false;
        if (stage == DONE) return;
        elapsed = ms;
        if (!fault.isEmpty()) {
            abort(fault);
            return;
        }
        if (ms < previous || remaining() <= 0) {
            abort("Deadline/clock");
            return;
        }
        previous = ms;
        if (stage == SECOND && remaining() <= config.parkMs) {
            enter(PARK);
            return;
        }
        if (age() >= stage.limit) {
            if (stage == SECOND) enter(PARK);
            else abort("Timeout " + stage);
            return;
        }
        if ((stage == LEFT || stage == RIGHT || stage == CENTER)
                && (ms - collectionStart >= COLLECTION_MS
                        || remaining() <= config.parkMs + RETREAT.limit + config.retractMs)) {
            if (config.encoder()) enter(RETREAT);
            else abort("Timed collection interrupted");
            return;
        }
        if (mode == Mode.PATH && arrived) {
            enter(DONE);
            return;
        }
        switch (stage) {
            case P1:
                if (arrived) enter(FIRST);
                break;
            case FIRST:
            case SECOND:
                shoot(aligned && ready);
                break;
            case P2:
                if (arrived) enter(FACE);
                break;
            case FACE:
                if (arrived) enter(DEPLOY);
                break;
            case DEPLOY:
                if (age() >= config.deployMs) enter(APPROACH);
                break;
            case APPROACH:
                if (arrived)
                    enter(
                            config.cycles == 0
                                            || remaining()
                                                    <= config.parkMs
                                                            + RETREAT.limit
                                                            + config.retractMs
                                    ? RETREAT
                                    : LEFT);
                break;
            case LEFT:
                if (arrived) enter(RIGHT);
                break;
            case RIGHT:
                if (arrived) enter(CENTER);
                break;
            case CENTER:
                if (arrived) enter(++cycles >= config.cycles ? RETREAT : LEFT);
                break;
            case RETREAT:
                if (arrived) {
                    if (config.encoder()) enter(RETRACT);
                    else abort("Timed retreat: verify clearance manually, lift held");
                }
                break;
            case RETRACT:
                if (age() >= config.retractMs) enter(mode == Mode.FLOWER ? DONE : P4);
                break;
            case P4:
                if (arrived) enter(config.directP6 ? P6 : P5);
                break;
            case P5:
                if (arrived) enter(P6);
                break;
            case P6:
                if (arrived) enter(remaining() <= config.parkMs ? PARK : SECOND);
                break;
            case PARK:
                if (arrived) enter(DONE);
                break;
            default:
                abort("Unknown stage");
        }
    }
}
