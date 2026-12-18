package org.firstinspires.ftc.teamcode.LookupTable;

//idea: pick and record points on the field, (diagonal, so angle to goal stays same), and lerp between them
//because only distance matters
public class LookupTable {
    //distance (in)   rpm     hood
    private static final double[] DIST = {28, 36, 44, 52, 60};
    private static final double[] BEST_RPM = {2350, 2375, 2475, 2540, 2675};
    private static final double[] HOOD = {0.48, 0.42, 0.40, 0.36, 0.32};

    private static final double MAX_EXTRAP_IN = 12;   //how far past the table to trust the trend
    private static final int SLOPE_POINTS = 3;        // end points used to estimate the slope

    public static double rpm(double distance)  { return lerp(BEST_RPM, distance); }
    public static double hood(double distance) { return lerp(HOOD, distance); }

    //False = outside the tested distances (values are the nearest end, may miss)
    public static boolean inRange(double distance) {
        return distance >= DIST[0] && distance <= DIST[DIST.length - 1];
    }

    //use the line of best fit between a and b, rather than the last two rows of data (bc they vary pretty much)
    private static double endSlope(double[] ys, int a, int b) {
        int n = b - a + 1;
        double mx = 0;
        double my = 0;
        for (int k = a; k <= b; k++) {
            mx += DIST[k]; my += ys[k];
        }
        mx /= n;
        my /= n;
        double sxy = 0;
        double sxx = 0;
        for (int k = a; k <= b; k++) {
            sxy += (DIST[k] - mx) * (ys[k] - my);
            sxx += (DIST[k] - mx) * (DIST[k] - mx);
        }
        return sxy / sxx;
    }

    private static double lerp(double[] ys, double x) {
        int last = DIST.length - 1;
        if (x < DIST[0])
            return ys[0] - endSlope(ys, 0, SLOPE_POINTS - 1) * Math.min(DIST[0] - x, MAX_EXTRAP_IN);
        if (x > DIST[last])
            return ys[last] + endSlope(ys, last - SLOPE_POINTS + 1, last) * Math.min(x - DIST[last], MAX_EXTRAP_IN);
        int i = 0;
        while (DIST[i + 1] < x) i++;                          // he two rows around x
        double f = (x - DIST[i]) / (DIST[i + 1] - DIST[i]);   //0..1 between them
        return ys[i] + f * (ys[i + 1] - ys[i]);
    }
}