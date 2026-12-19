package org.firstinspires.ftc.teamcode.PedroPathing;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Other.Alliances;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;

public class Poses {
    public static final PoseFactory p = PoseFactory.degrees();
    private static final double length = 141.5;
    //Origin is bottom left
    // Wall offsets: at heading 0/180 the robot's front/back face the left/right walls and its sides
    // face the top/bottom walls, so x from a wall is halfLength (+ frontExtra if the intake faces it)
    // and y from a wall is halfWidth.
    public static final Pose CORNER_BOTTOMLEFT = p.of(Constants.halfLength + Constants.frontExtra, Constants.halfWidth, 180); //for auto
    public static final Pose LOCALIZE_CORNER_BOTTOMRIGHT = p.of(length - Constants.halfLength, Constants.halfWidth, 180); //for localization, put back of robot on wall
    public static final Pose LOCALIZE_CORNER_TOPLEFT = p.of(Constants.halfLength, length - Constants.halfWidth, 0); //for localization, put back of robot on wall
    public static final Pose CORNER_TOPRIGHT = p.of(length - Constants.halfLength - Constants.frontExtra, length - Constants.halfWidth, 0); //for auto
    public static final Pose RED_START_UP = p.of(length / 3, Constants.halfWidth, 180);
    public static final Pose RED_START_DOWN = p.of(length / 6, length - Constants.halfWidth, 180);
    public static final Pose BLUE_START_UP = p.of(2 * length / 3, length - Constants.halfWidth, 0);
    public static final Pose BLUE_START_DOWN = p.of(5 * length / 6, Constants.halfWidth, 0);
    public static final Pose FLOWER_BOTTOMLEFT_READY = p.of(length / 6, length / 3, 180);
    public static final Pose FLOWER_TOPLEFT_READY = p.of(length / 3, 5 * length / 6, 90);
    public static final Pose FLOWER_TOPRIGHT_READY = p.of(5 * length / 6, 2 * length / 3, 0);
    public static final Pose FLOWER_BOTTOMRIGHT_READY = p.of(2 * length / 3, length / 6, 270);
    private static final double flowerCollectOffset = 15.5;
    public static final Pose FLOWER_BOTTOMLEFT_COLLECT = p.of(flowerCollectOffset, length / 3, 180);
    public static final Pose FLOWER_TOPLEFT_COLLECT = p.of(length / 3, 141.5 - flowerCollectOffset, 90);
    public static final Pose FLOWER_TOPRIGHT_COLLECT = p.of(141.5 - flowerCollectOffset, 2 * length / 3, 0);
    public static final Pose FLOWER_BOTTOMRIGHT_COLLECT = p.of(2 * length / 3, flowerCollectOffset, 270);
    public static final Pose RED_PARK_BOTTOM = p.of(Constants.halfLength+1,2*length/3,0);
    public static final Pose RED_PARK_TOP = p.of(Constants.halfLength+1,5*length/6,0);
    public static final Pose BLUE_PARK_TOP = p.of(length-(Constants.halfLength+1),2*length/6,180);
    public static final Pose BLUE_PARK_BOTTOM = p.of(length-(Constants.halfLength+1),1*length/6, 180);
    // Open spots 18 in out from the park poses next to the Down starts, far enough from every wall to spin 180 degrees in place.
    // The Down (park only) autos turn around on the way here, then back straight into the park pose.
    private static final double parkApproachDistance = 18;
    public static final Pose RED_PARK_TOP_APPROACH = p.of(RED_PARK_TOP.x() + parkApproachDistance, RED_PARK_TOP.y(), 0);
    public static final Pose BLUE_PARK_BOTTOM_APPROACH = p.of(BLUE_PARK_BOTTOM.x() - parkApproachDistance, BLUE_PARK_BOTTOM.y(), 180);
    //public static final Pose RED_GOAL_BOTTOM = p.of(5*length/12,5*length/12,270);
    public static final Pose RED_GOAL_BOTTOM = p.of(58,56,270);
    //public static final Pose RED_GOAL_TOP = p.of(5*length/12,7*length/12,90);
    public static final Pose RED_GOAL_TOP = p.of(58,length - 56,90);
    // Blue goals are the red goals mirrored across the field's center line (x -> length - x).
    // Headings mirror as 180 - h, which leaves 90 and 270 unchanged.
    //public static final Pose BLUE_GOAL_BOTTOM = p.of(7*length/12,5*length/12,270);
    public static final Pose BLUE_GOAL_BOTTOM = p.of(length - 58,56,270);
    //public static final Pose BLUE_GOAL_TOP = p.of(7*length/12,7*length/12,90);
    public static final Pose BLUE_GOAL_TOP = p.of(length - 58,length-56,90);
    public static Pose autoPose = BLUE_START_DOWN;
    public static double autoTurretAngle = 0.0;


    /** Same goal choice the TeleOp uses. */
    public static Pose closestGoal(Follower follower) {
        boolean red = Constants.alliance == Alliances.RED;
        if (follower.pose().y() < 70.75) return red ? RED_GOAL_BOTTOM : BLUE_GOAL_BOTTOM;
        return red ? RED_GOAL_TOP : BLUE_GOAL_TOP;
    }

    public static double distanceToGoal(Pose goal, Follower follower) {
        Pose r = follower.pose();
        double pivotX = r.x() + Turret.PIVOT_OFFSET_X_IN * Math.cos(r.heading())
                - Turret.PIVOT_OFFSET_Y_IN * Math.sin(r.heading());
        double pivotY = r.y() + Turret.PIVOT_OFFSET_X_IN * Math.sin(r.heading())
                + Turret.PIVOT_OFFSET_Y_IN * Math.cos(r.heading());
        return Math.hypot(goal.x() - pivotX, goal.y() - pivotY);
    }

}