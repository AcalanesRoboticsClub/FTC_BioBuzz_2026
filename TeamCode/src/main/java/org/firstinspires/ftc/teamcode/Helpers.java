package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.ElapsedTime;

public class Helpers {
    /**
     * Remembers the last value sent to a discrete output (servo position, on/off motor power) so the
     * loop does not send an unchanged value to the hub every iteration.
     * The value is still re-sent at least every REFRESH_SECONDS, so an output recovers on its own if
     * a hub resets and loses its state. Do not use this for PID outputs.
     */
    public static class OutputCache {
        public static final double REFRESH_SECONDS = 0.5;
        private double lastValue = Double.NaN; // NaN never equals anything, so the first write always goes out
        private final ElapsedTime sinceWrite = new ElapsedTime();

        /**
         * @param value the value about to be written
         * @return true if the caller should write it to the hardware now
         */
        public boolean shouldWrite(double value) {
            if (value != lastValue || sinceWrite.seconds() > REFRESH_SECONDS) {
                lastValue = value;
                sinceWrite.reset();
                return true;
            }
            return false;
        }
    }

    /*
    * PORTS
    * Motor:
    *   0 - intake
    *   1
    *   2
    *   3
    *   4
    * */

    public static double slew(double SLEW_RATE, double input, double prev) {
        if (SLEW_RATE < Math.abs(input - prev)) {
            if (input < prev) {
                return prev - SLEW_RATE;
            } else if (input > prev) {
                return prev + SLEW_RATE;
            }
        }
        return input;
    }
}
