package igknighters.util;

/**
 * A lookup table that draws straight lines between its points (piecewise-linear), e.g. stick
 * curves, or shooter speed by distance. Ported from 2026.
 *
 * <pre>
 *   var speedByDistance = new LerpTable(
 *       new LerpTable.Entry(1.0, 2000),     // 1 m: 2000 RPM
 *       new LerpTable.Entry(3.0, 3500));    // 3 m: 3500 RPM
 *   speedByDistance.lerp(2.0);              // 2750
 * </pre>
 *
 * Outside the table the nearest end is used: it never extrapolates. Points must be given in
 * increasing x.
 */
public class LerpTable {
    /** One point of the table */
    public record Entry(double x, double y) {
        /** The value at x on the straight line from this point to the next one */
        public double lerp(Entry next, double x) {
            return this.y + (next.y - this.y) * ((x - this.x) / (next.x - this.x));
        }
    }

    private final Entry[] table;

    public LerpTable(Entry... table) {
        if (table.length == 0) {
            throw new IllegalArgumentException("A LerpTable needs at least one point");
        }
        this.table = table;
    }

    /** The table's value at x */
    public double lerp(double x) {
        if (x <= table[0].x) {
            return table[0].y;
        }
        for (int i = 0; i < table.length - 1; i++) {
            if (x <= table[i + 1].x) {
                return table[i].lerp(table[i + 1], x);
            }
        }
        return table[table.length - 1].y;
    }

    /**
     * The table's value at |x|, with x's sign: for curves made for 0 to 1 used on a -1 to 1 stick.
     */
    public double lerpKeepSign(double x) {
        return lerp(Math.abs(x)) * Math.signum(x);
    }

    /**
     * Backwards: the x that gives this y (e.g. the distance that needs this shooter speed). Finds
     * the first segment that contains y, so for a table that goes up and down it's the first match.
     * Outside the table, the end whose y is nearer.
     */
    public double inverseLerp(double y) {
        for (int i = 0; i < table.length - 1; i++) {
            final Entry p0 = table[i];
            final Entry p1 = table[i + 1];
            if (y >= Math.min(p0.y, p1.y) && y <= Math.max(p0.y, p1.y)) {
                if (Math.abs(p1.y - p0.y) < 1e-9) {
                    return p0.x; // flat segment: any x in it gives y
                }
                return p0.x + (y - p0.y) * ((p1.x - p0.x) / (p1.y - p0.y));
            }
        }
        final Entry first = table[0];
        final Entry last = table[table.length - 1];
        return Math.abs(y - first.y) <= Math.abs(y - last.y) ? first.x : last.x;
    }
}
