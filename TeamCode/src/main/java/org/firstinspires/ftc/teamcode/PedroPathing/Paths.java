package org.firstinspires.ftc.teamcode.PedroPathing;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.Other.Alliances;

public class Paths {
    public static Path grabCorner(Alliances a){
        if(a == Alliances.RED){
            return line(Poses.RED_START_UP,Poses.CORNER_BOTTOMLEFT).linear(Poses.RED_START_UP,Poses.CORNER_BOTTOMLEFT);
        }else{
            return line(Poses.BLUE_START_UP,Poses.CORNER_TOPRIGHT).linear(Poses.BLUE_START_UP,Poses.CORNER_TOPRIGHT);
        }
    }

    public static Path goToFlower1(Alliances a){
        if(a == Alliances.RED){
            return line(Poses.CORNER_BOTTOMLEFT,Poses.FLOWER_BOTTOMLEFT_READY).linear(Poses.CORNER_BOTTOMLEFT,Poses.FLOWER_BOTTOMLEFT_READY);

        }else{
            return line(Poses.CORNER_TOPRIGHT,Poses.FLOWER_TOPRIGHT_READY).linear(Poses.CORNER_TOPRIGHT,Poses.FLOWER_TOPRIGHT_READY);
        }
    }

    public static Path pickUp1(Alliances a){
        if(a == Alliances.RED){
            return line(Poses.FLOWER_BOTTOMLEFT_READY,Poses.FLOWER_BOTTOMLEFT_COLLECT).linear(Poses.FLOWER_BOTTOMLEFT_READY,Poses.FLOWER_BOTTOMLEFT_COLLECT);
        }else{
            return line(Poses.FLOWER_TOPRIGHT_READY,Poses.FLOWER_TOPRIGHT_COLLECT).linear(Poses.FLOWER_TOPRIGHT_READY,Poses.FLOWER_TOPRIGHT_COLLECT);
        }
    }

    public static Path toShootPos(Alliances a){
        if(a == Alliances.RED){
            return curve(Poses.FLOWER_BOTTOMLEFT_COLLECT,Poses.FLOWER_BOTTOMLEFT_READY,Poses.RED_START_DOWN)
                    .heading(Interpolator.piecewise()
                            .until(0.2,Interpolator.constant(Poses.FLOWER_BOTTOMLEFT_COLLECT))
                            .until(1,Interpolator.tangent));
        }else{
            return curve(Poses.FLOWER_TOPRIGHT_COLLECT,Poses.FLOWER_TOPRIGHT_READY,Poses.BLUE_START_DOWN)
                    .heading(Interpolator.piecewise()
                            .until(0.2,Interpolator.constant(Poses.FLOWER_TOPRIGHT_COLLECT))
                            .until(1,Interpolator.tangent));
        }
    }

    public static Path goToFlower2(Alliances a){
        if(a == Alliances.RED){
            return line(Poses.RED_START_DOWN,Poses.FLOWER_TOPLEFT_READY).constant(Poses.FLOWER_TOPLEFT_READY);
        }else{
            return line(Poses.BLUE_START_DOWN,Poses.FLOWER_BOTTOMRIGHT_READY).constant(Poses.FLOWER_BOTTOMRIGHT_READY);
        }
    }

    public static Path pickUp2(Alliances a){
        if(a == Alliances.RED){
            return line(Poses.FLOWER_TOPLEFT_READY,Poses.FLOWER_TOPLEFT_COLLECT).constant(Poses.FLOWER_TOPLEFT_READY);
        }else{
            return line(Poses.FLOWER_BOTTOMRIGHT_READY,Poses.FLOWER_BOTTOMRIGHT_COLLECT).constant(Poses.FLOWER_BOTTOMRIGHT_READY);
        }
    }

    public static Path park(Alliances a){
        if(a == Alliances.RED){
            return curve(Poses.FLOWER_TOPLEFT_COLLECT,Poses.FLOWER_TOPLEFT_READY,Poses.RED_PARK_BOTTOM)
                    .heading(Interpolator.piecewise()
                            .until(0.2,Interpolator.constant(Poses.FLOWER_TOPLEFT_READY))
                            .until(1,Interpolator.linear(Poses.FLOWER_TOPLEFT_READY,Poses.RED_PARK_BOTTOM)));
        }else{
            return curve(Poses.FLOWER_BOTTOMRIGHT_COLLECT,Poses.FLOWER_BOTTOMRIGHT_READY,Poses.BLUE_PARK_TOP)
                    .heading(Interpolator.piecewise()
                            .until(0.2,Interpolator.constant(Poses.FLOWER_BOTTOMRIGHT_READY))
                            .until(1,Interpolator.linear(Poses.FLOWER_BOTTOMRIGHT_READY,Poses.BLUE_PARK_TOP)));
        }
    }

    // ---- Simple autos (see OpModes/Auto/SimpleParkAuto) ----
    // The start poses sit against a wall, so every turn waits until the robot has driven clear of it,
    // and each turn finishes where the robot is far enough from the walls and the center keep-out to spin.

    /** Red Down / Blue Up, leg 1: start pose to the open spot beside the park pose, turning around on the way. */
    public static Path toParkApproach(Alliances a){
        Pose start = (a == Alliances.RED) ? Poses.RED_START_DOWN : Poses.BLUE_START_UP;
        Pose approach = (a == Alliances.RED) ? Poses.RED_PARK_TOP_APPROACH : Poses.BLUE_PARK_BOTTOM_APPROACH;
        return line(start, approach)
                .heading(Interpolator.piecewise()
                        .until(0.4, Interpolator.constant(start))        // get off the wall first
                        .until(1, Interpolator.linear(start, approach)));
    }

    /** Red Down / Blue Up, leg 2: back straight from the approach spot into the park pose. */
    public static Path backIntoPark(Alliances a){
        Pose approach = (a == Alliances.RED) ? Poses.RED_PARK_TOP_APPROACH : Poses.BLUE_PARK_BOTTOM_APPROACH;
        Pose park = (a == Alliances.RED) ? Poses.RED_PARK_TOP : Poses.BLUE_PARK_BOTTOM;
        return line(approach, park).constant(park);
    }

    /** Red Up / Blue Down: one straight line from the start pose to the park pose. */
    public static Path straightPark(Alliances a){
        if(a == Alliances.RED){
            // Hold the start heading past the keep-out corner, then turn in the open before the wall
            return line(Poses.RED_START_UP, Poses.RED_PARK_BOTTOM)
                    .heading(Interpolator.piecewise()
                            .until(0.45, Interpolator.constant(Poses.RED_START_UP))
                            .until(0.75, Interpolator.linear(Poses.RED_START_UP, Poses.RED_PARK_BOTTOM))
                            .until(1, Interpolator.constant(Poses.RED_PARK_BOTTOM)));
        }else{
            // Turn early, before the path gets close to the right wall
            return line(Poses.BLUE_START_DOWN, Poses.BLUE_PARK_TOP)
                    .heading(Interpolator.piecewise()
                            .until(0.15, Interpolator.constant(Poses.BLUE_START_DOWN))
                            .until(0.5, Interpolator.linear(Poses.BLUE_START_DOWN, Poses.BLUE_PARK_TOP))
                            .until(1, Interpolator.constant(Poses.BLUE_PARK_TOP)));
        }
    }
}
