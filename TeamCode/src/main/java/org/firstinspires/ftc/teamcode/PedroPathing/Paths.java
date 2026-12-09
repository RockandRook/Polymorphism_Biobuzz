package org.firstinspires.ftc.teamcode.PedroPathing;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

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
}
