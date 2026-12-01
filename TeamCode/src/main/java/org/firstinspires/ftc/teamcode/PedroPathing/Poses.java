package org.firstinspires.ftc.teamcode.PedroPathing;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.robotcore.external.Const;

public class Poses {
    public static final PoseFactory p = PoseFactory.degrees();
    //Origin is bottom left
    public static final Pose CORNER_BOTTOMLEFT = p.of(Constants.width/2,Constants.length/2,180);
    //public static final Pose CORNER_BOTTOMRIGHT = p.of()
}
