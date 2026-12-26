package org.firstinspires.ftc.teamcode.subsystems;

import java.util.ArrayDeque;

/** Remembers where the robot and turret were recently, so an old camera frame can be matched to the moment it was taken */
public class PoseHistory {
    private static final double KEEP_SECONDS = 0.5;

    public static class Entry {
        public final long time; // System.nanoTime()
        public final double x, y, heading; // in, in, radians
        public final double turret;        // estimated servo position
        public final boolean steady;       // turret settled and robot not turning fast

        public Entry(long time, double x, double y, double heading, double turret, boolean steady) {
            this.time = time;
            this.x = x;
            this.y = y;
            this.heading = heading;
            this.turret = turret;
            this.steady = steady;
        }
    }

    private final ArrayDeque<Entry> entries = new ArrayDeque<>();

    public void add(Entry entry) {
        entries.addLast(entry);
        while (entry.time - entries.peekFirst().time > KEEP_SECONDS * 1e9) {
            entries.removeFirst();
        }
    }

    /** State at the given time, or the newest one if that time isn't covered. Null only if nothing was added yet */
    public Entry at(long time) {
        Entry before = null;
        for (Entry after : entries) {
            if (after.time >= time) {
                if (before == null) break; // older than everything stored
                double f = (double) (time - before.time) / (after.time - before.time);
                double turn = Math.IEEEremainder(after.heading - before.heading, 2 * Math.PI);
                return new Entry(time,
                        before.x + f * (after.x - before.x),
                        before.y + f * (after.y - before.y),
                        before.heading + f * turn,
                        before.turret + f * (after.turret - before.turret),
                        before.steady && after.steady);
            }
            before = after;
        }
        return entries.peekLast();
    }
}
