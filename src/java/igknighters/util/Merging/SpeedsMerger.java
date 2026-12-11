package igknighters.util.Merging;

import org.wpilib.math.kinematics.ChassisVelocities;

public class SpeedsMerger {
    public static ChassisVelocities simpleMerge(
            ChassisVelocities speeds1, ChassisVelocities speeds2, double weight1, double weight2) {
        return new ChassisVelocities(
                (speeds1.vx * weight1 + speeds2.vx * weight2)
                        / (weight1 + weight2),
                (speeds1.vy * weight1 + speeds2.vy * weight2)
                        / (weight1 + weight2),
                (speeds1.omega * weight1 + speeds2.omega * weight2)
                        / (weight1 + weight2));
    }

    public static ChassisVelocities trustedMerge(ChassisVelocities speeds1, ChassisVelocities speeds2) {
        double vx1 = speeds1.vx;
        double vy1 = speeds1.vy;
        double omega1 = speeds1.omega;

        double vx2 = speeds2.vx;
        double vy2 = speeds2.vy;
        double omega2 = speeds2.omega;

        double dvx = vx1 - vx2;
        double dvy = vy1 - vy2;
        double domega = omega1 - omega2;

        double modifierVx = dvx * Math.exp(-Math.abs(dvx));
        double modifierVy = dvy * Math.exp(-Math.abs(dvy));
        double modifierOmega = domega * Math.exp(-Math.abs(domega));

        // Simple trusted merge: give more weight to the first set of speeds
        return new ChassisVelocities(vx1 + modifierVx, vy1 + modifierVy, omega1 + modifierOmega);
    }
}
