package org.firstinspires.ftc.teamcode.LookupTable;

//idea: pick and record points on the field, (diagonal, so angle to goal stays same), and lerp between them
//because only distance matters
public class LookupTable {
    //distance (in)   rpm     hood
    private static final double[] DIST = {28, 36, 46};
    private static final double[] BEST_RPM = {2400, 2400, 2450};
    private static final double[] HOOD = {0.39, 0.45, 0.42};

    public static double rpm(double distance)  { return lerp(BEST_RPM, distance); }
    public static double hood(double distance) { return lerp(HOOD, distance); }

    //False = outside the tested distances (values are the nearest end, may miss)
    public static boolean inRange(double distance) {
        return distance >= DIST[0] && distance <= DIST[DIST.length - 1];
    }

    private static double lerp(double[] ys, double x) {
        int last = DIST.length - 1;
        if (x <= DIST[0]) return ys[0];
        if (x >= DIST[last]) return ys[last];
        int i = 0;
        while (DIST[i + 1] < x) i++;                          // he two rows around x
        double f = (x - DIST[i]) / (DIST[i + 1] - DIST[i]);   //0..1 between them
        return ys[i] + f * (ys[i + 1] - ys[i]);
    }
}