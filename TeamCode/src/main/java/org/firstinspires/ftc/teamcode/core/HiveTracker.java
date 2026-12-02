package org.firstinspires.ftc.teamcode.core;

import org.firstinspires.ftc.teamcode.Constants;

/**
 * Remembers which Cell of each Hive is raised, using the camera.
 *
 * It starts from the rulebook's layout, but only as a guess: a practice field, or a match where the
 * Hive tipped before this OpMode, can be either way round. Until the camera sees that Hive (or auto
 * vouches for the start), {@link #isConfirmed} is false, and self-driving to score must wait. Without
 * that, a robot fixing its position off the other alliance's Hive drove under ours, heading for a
 * Cell that was not raised.
 */
public final class HiveTracker {
    private final Cell[] raised = {Cell.startingRaised(Alliance.RED), Cell.startingRaised(Alliance.BLUE)};
    private final boolean[] confirmed = new boolean[2];
    private final Cell[] candidate = new Cell[2];
    private final int[] frames = new int[2];


    public Cell raised(Alliance alliance) {
        return raised[alliance.ordinal()];
    }

    /** True once we know, rather than guess, which end of this alliance's Hive is raised. */
    public boolean isConfirmed(Alliance alliance) {
        return confirmed[alliance.ordinal()];
    }

    /** For a state known some other way: the match start, or what auto saw. */
    public void setRaised(Cell cell) {
        raised[cell.alliance.ordinal()] = cell;
        confirmed[cell.alliance.ordinal()] = true;
    }

    public void observe(Sighting sighting) {
        int hive = sighting.cell.alliance.ordinal();
        Cell seenRaised = sighting.isRaised() ? sighting.cell : sighting.cell.other();
        if (seenRaised == raised[hive]) {
            frames[hive] = 0;
            confirmed[hive] = true;
            return;
        }
        // A Hive swings through odd angles mid-Tip, so wait for several frames to agree.
        frames[hive] = seenRaised == candidate[hive] ? frames[hive] + 1 : 1;
        candidate[hive] = seenRaised;
        if (frames[hive] >= Constants.HIVE_FLIP_FRAMES) {
            raised[hive] = seenRaised;
            confirmed[hive] = true;
            frames[hive] = 0;
        }
    }
}
