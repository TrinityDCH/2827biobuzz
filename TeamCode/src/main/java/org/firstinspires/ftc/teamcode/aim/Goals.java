package org.firstinspires.ftc.teamcode.aim;

/**
 * The four goals, in Pinpoint field coordinates (inches), measured 2026-12-11.
 * Each alliance's two goals are on a seesaw: whichever is UP is the one to aim at, so the driver
 * picks it with Y in the TeleOp (or AutoAimRunner.setGoal in autonomous).
 *
 *              x = 58 (red)   x = 84 (blue)
 *   goal 2:    (58, 89)       (84, 89)       shot from ABOVE (robot y >= 99)
 *   goal 1:    (58, 55)       (84, 55)       shot from BELOW (robot y <= 45)
 *
 * Blue goals = red goals + 26 in in x. Goal 2 = goal 1 + 34 in in y.
 * The y limits come from AimConfig.ZONE_GOAL_GAP_Y_IN (10 in).
 */
public final class Goals {

    public static double RED_X = 58;
    public static double BLUE_X_OFFSET = 26;    // blue x = red x + this
    public static double GOAL1_Y = 55;
    public static double GOAL2_Y_OFFSET = 34;   // goal 2 y = goal 1 y + this
    /**
     * Height of the opening's CENTER above the floor, for the goal that is UP on the seesaw (the one
     * we aim at; Y in the TeleOp picks which one that is).
     * 2026-12-11: measured 55-60 in, so 57.5. Was 72.06 (shots aimed ~14 in too high).
     * >>> MEASURE the center of the opening more exactly: 1 in of error = about 1 in long/short. <<<
     */
    public static double Z = 57.5;

    private Goals() {}

    public static double x(boolean red) {
        return red ? RED_X : RED_X + BLUE_X_OFFSET;
    }

    /** @param goalNumber 1 or 2 */
    public static double y(int goalNumber) {
        return goalNumber == 2 ? GOAL1_Y + GOAL2_Y_OFFSET : GOAL1_Y;
    }

    /** Goal 2 is shot at from larger y, goal 1 from smaller y. */
    public static boolean shootFromAbove(int goalNumber) {
        return goalNumber == 2;
    }

    public static String name(boolean red, int goalNumber) {
        return String.format(java.util.Locale.US, "%s goal %d (%.0f, %.0f)",
                red ? "RED" : "BLUE", goalNumber, x(red), y(goalNumber));
    }
}
