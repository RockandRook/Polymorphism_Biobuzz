package org.firstinspires.ftc.teamcode.LookupTable;

//idea: pick and record points on the field, make a grid out of them,
// here the lookuptable finds which "cell" we're in, and lerps between the horizontal, then the vertical
//to get a final value
public class LookupTable {
    private final double[] xs; // distance, sorted ascending
    private final double[] vs; // rpm, sorted ascending
    private final double[][] table; // table[i][j] = value at xs[i], vs[j]
    public LookupTable(double[] xs, double[] vs, double[][] values){
        if (values.length != xs.length){ throw new IllegalArgumentException("need one row per x");}
        for (double[] row : values) {
            if (row.length != vs.length) {
                throw new IllegalArgumentException("need one column per y");
            }
        }
        checkSorted(xs, "xs");
        checkSorted(vs, "ys");
        this.xs = xs.clone();
        this.vs = vs.clone();
        this.table = new double[xs.length][];
        for(int i = 0; i < xs.length; i++){
            this.table[i] = values[i].clone();
        }
    }
    public double get(double x, double y) {
        int i = lowerIndex(xs, x);
        int j = lowerIndex(vs, y);
        double fx = fraction(xs, i, x);   // 0..1 between xs[i] and xs[i+1]
        double fy = fraction(vs, j, y);   // 0..1 between ys[j] and ys[j+1]

        double low  = lerp(table[i][j],     table[i + 1][j],     fx);   // along x at ys[j]
        double high = lerp(table[i][j + 1], table[i + 1][j + 1], fx);   // along x at ys[j+1]
        return lerp(low, high, fy);                              // then along y
    }

    private static double lerp(double a, double b, double t){
        return a + t * (b - a);
    }
    //find the values nearst to where we are
    private static int lowerIndex(double[] axis, double value) {
        int n = axis.length;
        if (value <= axis[0]) return 0;
        if (value >= axis[n - 1]) return n - 2;
        int i = 0;
        while (axis[i + 1] < value) i++;
        return i;
    }
    public boolean inRange(double x, double y) {
        return x >= xs[0] && x <= xs[xs.length - 1] && y >= vs[0] && y <= vs[vs.length - 1];
    }
    //fraction of where we are in the cell (0-1) for lerp weight
    private static double fraction(double[] axis, int i, double value) {
        double f = (value - axis[i]) / (axis[i + 1] - axis[i]);
        return Math.max(0, Math.min(1, f));
    }
    private static void checkSorted(double[] a, String name) {
        if (a.length < 2){ throw new IllegalArgumentException(name + " needs at least 2 values");}
        for (int k = 1; k < a.length; k++)
            if (a[k] <= a[k - 1]){ throw new IllegalArgumentException(name + " must be sorted ascending");}
    }

}
