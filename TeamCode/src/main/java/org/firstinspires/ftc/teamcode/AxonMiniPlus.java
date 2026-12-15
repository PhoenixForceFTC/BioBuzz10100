package org.firstinspires.ftc.teamcode;

/**
 * Shared Axon MINI+ specification for the feed gate (replaced the goBILDA Super Speed on 2026-12-13).
 * The gate is powered from the 6 V servo injector since 2026-12-14.
 * The MINI+ is discontinued upstream and superseded by the MINI MK2, whose catalog ratings are identical.
 */
public final class AxonMiniPlus {
    private AxonMiniPlus() { }

    // https://docs.axon-robotics.com/archive/mini — rated maximum speed, not measured loaded speed.
    public static final double SECONDS_PER_60_DEG_AT_6V = 0.090;
    public static final double DEGREES_PER_SECOND_AT_6V = 60.0 / SECONDS_PER_60_DEG_AT_6V;
    // Robot programmer settings; same 500-2500 us / 355-degree configuration as the MAX+ servos.
    // Verify these match the gate servo's stored configuration before trusting the positions below.
    public static final int MIN_PULSE_US = 500;
    public static final int MAX_PULSE_US = 2500;
    public static final double PROGRAMMED_TRAVEL_DEG = 355.0;
}
