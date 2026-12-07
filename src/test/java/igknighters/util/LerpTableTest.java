package igknighters.util;

import static org.junit.jupiter.api.Assertions.*;

import igknighters.util.LerpTable.Entry;
import org.junit.jupiter.api.Test;

class LerpTableTest {
    private final LerpTable up =
            new LerpTable(new Entry(1, 10), new Entry(3, 30), new Entry(5, 40));

    @Test
    void lerpBetweenAndOutside() {
        assertEquals(20, up.lerp(2), 1e-9);
        assertEquals(35, up.lerp(4), 1e-9);
        assertEquals(10, up.lerp(-100), 1e-9); // never extrapolates
        assertEquals(40, up.lerp(100), 1e-9);
    }

    @Test
    void keepSignForSticks() {
        assertEquals(-20, up.lerpKeepSign(-2), 1e-9);
    }

    @Test
    void inverseLerp() {
        assertEquals(2, up.inverseLerp(20), 1e-9);
        assertEquals(1, up.inverseLerp(0), 1e-9);
        assertEquals(5, up.inverseLerp(99), 1e-9);

        // A table that goes down: outside it, the nearer end (2026 assumed tables go up)
        final var down = new LerpTable(new Entry(0, 100), new Entry(10, 0));
        assertEquals(5, down.inverseLerp(50), 1e-9);
        assertEquals(0, down.inverseLerp(150), 1e-9);
        assertEquals(10, down.inverseLerp(-5), 1e-9);
    }
}
