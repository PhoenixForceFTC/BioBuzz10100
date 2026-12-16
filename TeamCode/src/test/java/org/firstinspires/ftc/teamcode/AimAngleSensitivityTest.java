package org.firstinspires.ftc.teamcode;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import org.firstinspires.ftc.teamcode.RobotMath.Vec;
import org.junit.Test;
import static org.junit.Assert.*;

/**
 * How much aim error each old-turret calibration error injects as a function of the angle off
 * head-on, plus what the camera/pose path can and cannot see.
 *
 * <p><b>The old setup is the subject.</b> At {@code fd83034^} (commit "before turret gear chnge")
 * the turret was documented as 1:1 servo-to-turret with 355 deg of servo travel, and the encoder as
 * 108T turret : 40T encoder (2.7:1, 61.44 ticks/deg). Competition enabled the bounded encoder
 * correction. The 2026-12-10 gear train (108:20 - 25:122, 122T ring, 1.106557 turret/servo) is a
 * code change on top of that and was not the hardware that produced the reported symptoms. Its
 * numbers appear here only as explicitly labelled hypothetical cases.
 *
 * <p><b>The frame matters.</b> Turret yaw 0 is the servo home pointing robot-right; head-on is
 * about +90 deg. A raw encoder-scale error is therefore largest head-on and smaller toward the
 * sides, which is the opposite of "good head-on, worse at 30-60 deg off". The pattern only appears
 * after the practical zero is included: the team trims the aim at head-on, so the observable
 * residual is
 * <pre>  residual(beta) = -(1/e - 1) * beta  </pre>
 * where {@code beta} is the angle off head-on and {@code e} is reported yaw per physical yaw. That
 * is the law this harness measures. At 60 deg, a 13 percent scale error gives 6.9 deg and a 25
 * percent error gives 12 deg, with a zero encoder residual and readiness green.
 *
 * <p>TagFixtures projects physically exact tag poses, so every degree measured here is injected by
 * the test, not simulated camera noise. The sweep runs the competition path ({@link PoseHistory}
 * acquisition then drift checks, {@link TeleOpFieldReference#yawRadians}) with the real measured
 * mount.
 */
public class AimAngleSensitivityTest {
    private static final ShooterMount MOUNT = ShootingConfiguration.MOUNT;
    private static final double NOMINAL_PITCH_DEG = Math.toDegrees(MOUNT.cameraPitch);

    // fd83034^ (the last commit on the old turret). These are documentation values, not current code.
    static final double OLD_SERVO_RATIO = 1.0;                 // servo rev per turret rev
    static final double OLD_ENCODER_RATIO = 108.0 / 40.0;       // 2.7 encoder rev per turret rev
    static final double OLD_TICKS_PER_DEGREE = 8192.0 * OLD_ENCODER_RATIO / 360.0; // 61.44
    static final double OLD_SERVO_TRAVEL_DEG = 355.0;
    static final double OLD_TURRET_TRAVEL_DEG = OLD_SERVO_TRAVEL_DEG / OLD_SERVO_RATIO; // 355

    /** Angle off head-on (positive left). Head-on is turret yaw +90, not yaw 0. */
    private static final double[] BETA_DEG = {0,15,30,45,60};
    private static final double PIVOT_RANGE_METERS = 1.2;
    private static final double APPROACH_RADIANS = Math.toRadians(55);
    private static final double TIME = 1.0;

    private static GoalTarget target() {
        return TeleOpFieldReference.target(TurretSubsystem.Alliance.BLUE, TurretSubsystem.HiveSide.AUDIENCE);
    }

    private static double internalYaw(double betaDeg) { return 90 - betaDeg; }

    /** Robot pose whose true required turret yaw is exactly {@code 90 - beta}. */
    private static MotionSample truth(double betaDeg) {
        GoalTarget t = target();
        Vec pivot = new Vec(t.x,t.y).minus(new Vec(PIVOT_RANGE_METERS*Math.cos(APPROACH_RADIANS),
                PIVOT_RANGE_METERS*Math.sin(APPROACH_RADIANS)));
        double heading = APPROACH_RADIANS - MOUNT.zeroYaw - Math.toRadians(internalYaw(betaDeg));
        Vec body = pivot.minus(MOUNT.pivot.rotate(heading));
        return new MotionSample(TIME,body.x,body.y,heading,0,0,0,0,0,.02,true,true,"Truth").withReference(7);
    }

    private static MotionSample local(double time) {
        return new MotionSample(time,0,0,0,0,0,0,0,0,.02,true,false,"Local Pinpoint").withReference(7);
    }

    private static List<TagObservation> frame(double beta, ShooterMount physical) {
        GoalTarget t = target();
        List<TagObservation> tags = new ArrayList<>();
        for (int id : t.tags.keySet())
            tags.add(TagFixtures.seen(t,id,truth(beta),Math.toRadians(internalYaw(beta)),physical));
        return tags;
    }

    private static List<GoalTarget> landmarks() {
        GoalTarget t = target();
        List<GoalTarget> out = new ArrayList<>();
        for (int i = 0; i < t.tags.size(); i++) out.add(t);
        return out;
    }

    /**
     * Acquisition plus six drift-checked frames. {@code e} is reported yaw per physical yaw: the
     * history records {@code internalYaw * e}. Returns null and prints the reason when a frame is
     * rejected (for example a camera pitch error large enough to fail the tag-geometry check).
     */
    private static PoseHistory localize(double beta, double e, ShooterMount physical) {
        double reported = internalYaw(beta)*e;
        PoseHistory history = new PoseHistory();
        for (double time = TIME-.12; time < TIME-1e-9; time += .02)
            history.add(local(time),Math.toRadians(reported));
        List<TagObservation> tags = frame(beta,physical);
        for (int i = 0; i < PoseHistory.ACQUISITION_FRAMES; i++) {
            double time = TIME+i*.02;
            history.add(local(time),Math.toRadians(reported));
            history.acquireFieldReference3d(time,i,time,tags,landmarks(),MOUNT);
        }
        double time = TIME+.02*PoseHistory.ACQUISITION_FRAMES;
        MotionSample current = history.current(time);
        if (current == null || !current.fieldReferenced) {
            System.out.println("  rejected at beta="+beta+": "+history.reason());
            return null;
        }
        for (int i = 0; i < 6; i++) {
            history.add(local(time+i*.02),Math.toRadians(reported));
            history.checkDrift3d(time+i*.02,1000+i,time+i*.02,tags,landmarks(),MOUNT);
        }
        return history;
    }

    private static double lastTime() { return TIME+.02*(PoseHistory.ACQUISITION_FRAMES+5); }

    private static double commandedDeg(PoseHistory history) {
        return Math.toDegrees(TeleOpFieldReference.yawRadians(history.current(lastTime()),target(),MOUNT));
    }

    private static ShooterMount mount(double pitchDeg, double yawDeg, double cameraForwardMm) {
        return new ShooterMount(MOUNT.pivot,new Vec(cameraForwardMm/1000,MOUNT.camera.y),
                MOUNT.muzzle,MOUNT.zeroYaw,Math.toRadians(yawDeg),Math.toRadians(pitchDeg),
                MOUNT.cameraHeight,true);
    }

    private static double slope(double[] x, double[] y) {
        double meanX = 0, meanY = 0;
        for (int i = 0; i < x.length; i++) { meanX += x[i]; meanY += y[i]; }
        meanX /= x.length; meanY /= y.length;
        double sum = 0, variance = 0;
        for (int i = 0; i < x.length; i++) {
            sum += (x[i]-meanX)*(y[i]-meanY); variance += (x[i]-meanX)*(x[i]-meanX);
        }
        return sum/variance;
    }

    private static void report(String label, double[] error) {
        StringBuilder line = new StringBuilder(String.format(Locale.US,"%-40s",label));
        for (double v : error) line.append(String.format(Locale.US," %7.2f",v));
        line.append(String.format(Locale.US,"  | slope %+.3f deg/deg",slope(BETA_DEG,error)));
        System.out.println(line);
    }

    /** Raw encoder-scale law, without the head-on aim trim. Largest at head-on, smaller at the sides. */
    @Test public void rawEncoderScaleErrorPeaksHeadOnNotAtTheSides() {
        System.out.println("beta (deg off head-on):              "
                + java.util.Arrays.toString(BETA_DEG).replace(","," "));
        double e = 122/108.0; // old code assumed 108T; this is a real 122T ring
        double[] absolute = new double[BETA_DEG.length];
        for (int i = 0; i < BETA_DEG.length; i++)
            absolute[i] = internalYaw(BETA_DEG[i])*(1/e-1);
        report("raw e=122/108 (no trim)",absolute);
        assertEquals("Raw scale error is largest head-on",-10.3279,absolute[0],.01);
        assertEquals("Raw scale error is smaller at 60 deg off",-3.4426,absolute[4],.01);
        assertTrue("The raw law alone predicts the opposite of the reported symptom",
                Math.abs(absolute[0]) > Math.abs(absolute[4]));
    }

    /**
     * The practical law. The team trims the aim where it looks good, head-on, so the constant part
     * of the scale error is absorbed and the observable residual is zero head-on and grows linearly
     * with the angle off head-on. 122T real against 108T assumed is e = 1.1296 and 6.9 deg at 60;
     * 135T against 108T is e = 1.25 and 12 deg at 60.
     */
    @Test public void headOnTrimTurnsAnEncoderScaleErrorIntoTheReportedPattern() {
        System.out.println("Residual after a head-on aim trim:");
        for (double realTeeth : new double[]{122,135}) {
            double e = realTeeth/108.0, absoluteHeadOn = 90*(1/e-1);
            double[] residual = new double[BETA_DEG.length];
            for (int i = 0; i < BETA_DEG.length; i++)
                residual[i] = internalYaw(BETA_DEG[i])*(1/e-1) - absoluteHeadOn;
            report(String.format(Locale.US,"real %.0fT vs coded 108T (e=%.3f)",realTeeth,e),residual);
            assertEquals("Residual is zero at the head-on calibration",0,residual[0],1e-9);
            assertEquals("Residual grows with the angle off head-on",-(1/e-1),slope(BETA_DEG,residual),.002);
        }
        assertEquals("122T real: 6.9 deg at 60 off",6.885,60*(1-108/122.0),.01);
        assertEquals("135T real: 12 deg at 60 off",12.0,60*(1-108/135.0),.01);
    }

    @Test public void healthySyntheticFramesReproduceTheExactAimCommand() {
        double[] error = new double[BETA_DEG.length];
        for (int i = 0; i < BETA_DEG.length; i++) {
            PoseHistory history = localize(BETA_DEG[i],1,MOUNT);
            assertNotNull("Healthy synthetic geometry must localize",history);
            error[i] = commandedDeg(history) - internalYaw(BETA_DEG[i]);
            assertEquals("Healthy synthetic geometry must be exact at beta="+BETA_DEG[i],
                    0,error[i],1e-9);
        }
        report("healthy baseline",error);
    }

    /**
     * The documented old setup is self-consistent: 1:1 servos, 355 deg travel, 108T:40T encoder.
     * If the hardware matches this, e = 1 and the scale hypothesis is dead. The measurement is a
     * tooth count and a 90-deg protractor check, not another code change.
     */
    @Test public void documentedOldGearingHasNoScaleError() {
        assertEquals("Old encoder ratio",2.7,OLD_ENCODER_RATIO,1e-12);
        assertEquals("Old tick scale",61.44,OLD_TICKS_PER_DEGREE,1e-9);
        assertEquals("Old servo and turret travel are the same",OLD_SERVO_TRAVEL_DEG,OLD_TURRET_TRAVEL_DEG,1e-12);
        double e = OLD_TICKS_PER_DEGREE/OLD_TICKS_PER_DEGREE, g = OLD_TURRET_TRAVEL_DEG/OLD_SERVO_TRAVEL_DEG;
        assertEquals("Documented old feedback scale",1.0,e,1e-12);
        assertEquals("Documented old command scale",1.0,g,1e-12);
        System.out.printf(Locale.US,"Old: %.0fT:40T = %.1f:1, %.2f ticks/deg, %.0f deg servo/turret%n",
                108.0,OLD_ENCODER_RATIO,OLD_TICKS_PER_DEGREE,OLD_SERVO_TRAVEL_DEG);
    }

    /**
     * Competition enables the external encoder correction ({@code CompetitionShotPipeline.configureTurret}),
     * which drives the <em>reported</em> yaw onto the command. An encoder-scale error is then
     * silent: the encoder reads exactly what was asked for while the turret sits somewhere else.
     * This is the regime the old robot was in whenever the camera was gated out by the 20 deg/s
     * turret/chassis motion check. The values are old-setup scale errors (a real ring tooth count
     * or encoder CPR that differs from the coded 108T:40T); the new-gearing 0.8 mesh is not used
     * here.
     */
    @Test public void encoderCorrectionMasksAnEncoderScaleErrorIntoALargeQuietAimError() {
        for (double e : new double[]{122/108.0,1.25,1.05}) {
            double[] error = new double[BETA_DEG.length];
            for (int i = 0; i < BETA_DEG.length; i++) {
                double psi = internalYaw(BETA_DEG[i]);
                double commanded = psi;          // pose heading correct, so the command is the true bearing
                double physical = commanded/e;   // the loop drives reported (e*physical) onto the command
                assertEquals("The loop makes the encoder agree with the command",commanded,e*physical,1e-9);
                assertEquals("Readiness is satisfied while the turret is wrong",
                        0,ShotReadiness.pointingErrorDegrees(commanded,e*physical),1e-9);
                error[i] = physical-psi;
            }
            report(String.format(Locale.US,"encoder loop + e=%.3f (raw)",e),error);
            assertEquals("Raw error is proportional to internal yaw",1-1/e,slope(BETA_DEG,error),.002);
        }
    }

    /**
     * The camera is the only independent observer of the encoder scale. When a frame is accepted at
     * the same turret angle, it sees the physical-reported gap and biases the pose heading; the aim
     * command shrinks until the physical angle is the true bearing. The error is not removed, it
     * moves into the pose heading. This is why the old miss could look intermittent: the 20 deg/s
     * gate allows the camera only when the turret and chassis are still.
     */
    @Test public void cameraFusionCancelsThePointingErrorIntoThePoseHeading() {
        double e = 122/108.0, theta = Math.toRadians(30);
        double physical = theta;
        for (int i = 0; i < 400; i++) {
            double reported = e*physical;
            double headingBias = physical-reported;
            double commanded = theta-headingBias;
            physical = commanded/e;
            assertTrue("Iteration must stay finite",Double.isFinite(physical));
        }
        assertEquals("Camera plus encoder loop converges on the true angle",theta,physical,1e-6);
        System.out.printf(Locale.US,
                "Camera cancels e=%.3f: physical %.3f deg for %.1f deg needed%n",
                e,Math.toDegrees(physical),Math.toDegrees(theta));
    }

    /**
     * The 3 deg gate bounds the largest encoder-visible error, not the physical error. With the
     * command fixed and no encoder loop, a 3 percent feedback scale at 60 deg produces 1.8 deg of
     * residual and still passes; 6 percent fails. In the encoder-loop regime the residual is zero
     * by construction, so this bound does not apply at all.
     */
    @Test public void readinessGateBoundsTheLargestUndetectedScaleError() {
        double e = 1.03, theta = 60, commanded = theta, reported = e*commanded;
        double residual = ShotReadiness.pointingErrorDegrees(commanded,reported);
        assertTrue("3 percent at 60 deg still passes the gate",ShotReadiness.angleReady(residual));
        assertEquals(1.8,-residual,.001);
        System.out.printf(Locale.US,
                "Largest gate-passing encoder error: %.2f deg pointing = %.1f cm at %.1f m%n",
                Math.abs(residual),100*PIVOT_RANGE_METERS*Math.tan(Math.toRadians(Math.abs(residual))),
                PIVOT_RANGE_METERS);
        assertFalse("6 percent at 60 deg fails the gate",
                ShotReadiness.angleReady(ShotReadiness.pointingErrorDegrees(theta,1.06*theta)));
    }

    /** Readiness compares the turret to the command; a wrong target bearing passes it untouched. */
    @Test public void readinessCannotSeeAPoseHeadingError() {
        double theta = 45, headingError = 4.0;
        double commanded = theta - headingError;
        assertEquals("Residual is zero for a perfect turret",
                0,ShotReadiness.pointingErrorDegrees(commanded,commanded),1e-9);
        assertTrue("Readiness passes while the shot is 4 deg off",
                ShotReadiness.angleReady(ShotReadiness.pointingErrorDegrees(commanded,commanded)));
        System.out.printf(Locale.US,"Pose heading error %.1f deg -> %.1f cm miss at %.1f m, readiness PASSES%n",
                headingError,100*PIVOT_RANGE_METERS*Math.tan(Math.toRadians(headingError)),PIVOT_RANGE_METERS);
    }

    /** A turret zero / mount-yaw / home error is a constant miss, not an angle-dependent one. */
    @Test public void turretZeroOffsetMakesAimErrorConstant() {
        double[] error = new double[BETA_DEG.length];
        for (int i = 0; i < BETA_DEG.length; i++) {
            PoseHistory history = localize(BETA_DEG[i],1,MOUNT);
            assertNotNull(history);
            error[i] = commandedDeg(history) - internalYaw(BETA_DEG[i]) + 3.0;
        }
        report("turret zero offset +3.0 deg",error);
        assertEquals("Zero offset must not look angle-dependent",0,slope(BETA_DEG,error),.002);
        assertEquals("Zero offset appears directly in the aim command",3.0,error[0],.05);
    }

    /** A camera yaw offset is a constant bearing bias, not the reported angle-dependent pattern. */
    @Test public void cameraYawOffsetIsConstantAcrossTheSweep() {
        double[] error = new double[BETA_DEG.length];
        for (int i = 0; i < BETA_DEG.length; i++) {
            PoseHistory history = localize(BETA_DEG[i],1,mount(NOMINAL_PITCH_DEG,3,ShootingConfiguration.CAMERA_FORWARD_FROM_PIVOT_MM));
            assertNotNull(history);
            error[i] = commandedDeg(history) - internalYaw(BETA_DEG[i]);
        }
        report("camera yaw +3 deg actual",error);
        assertEquals("Camera yaw is a constant bias",0,slope(BETA_DEG,error),.01);
        assertEquals("About 3 deg, not 15",-3.24,error[0],.5);
    }

    /**
     * A camera pitch error large enough to matter is rejected by the nominal tag-height / plane
     * check before it can bias the pose. Small errors pass and leave the aim command exact. This is
     * a self-check, not a candidate for a silent 15 deg miss.
     */
    @Test public void cameraPitchErrorIsRejectedOrHarmless() {
        assertNotNull("1 deg pitch error passes the geometry check",localize(30,1,mount(NOMINAL_PITCH_DEG+1,0,ShootingConfiguration.CAMERA_FORWARD_FROM_PIVOT_MM)));
        assertNotNull("3 deg pitch error passes the geometry check",localize(30,1,mount(NOMINAL_PITCH_DEG+3,0,ShootingConfiguration.CAMERA_FORWARD_FROM_PIVOT_MM)));
        assertNull("5 deg pitch error is rejected",localize(30,1,mount(NOMINAL_PITCH_DEG+5,0,ShootingConfiguration.CAMERA_FORWARD_FROM_PIVOT_MM)));
        PoseHistory accepted = localize(30,1,mount(NOMINAL_PITCH_DEG+3,0,ShootingConfiguration.CAMERA_FORWARD_FROM_PIVOT_MM));
        assertEquals("An accepted pitch error does not move the aim command",
                internalYaw(30),commandedDeg(accepted),.05);
    }

    /** A camera position error is absorbed by the pose correction; it does not bias the bearing. */
    @Test public void cameraPositionOffsetIsAbsorbedByPoseFusion() {
        for (double forwardMm : new double[]{-50,-150}) {
            PoseHistory history = localize(30,1,mount(NOMINAL_PITCH_DEG,0,forwardMm));
            assertNotNull(history);
            assertEquals("Camera offset must not bias the aim command",
                    internalYaw(30),commandedDeg(history),.1);
        }
    }

    /**
     * The opening's angular tolerance shrinks with the shot angle, so a <em>constant</em> pointing
     * error can look angle-dependent in a hit/miss log: good head-on, worse at 30-60 deg. The
     * opening is 20 in wide and the ball is about 2.8 in, so the effective width is about 17.2 in.
     * At 1.2 m the half-angle is about 10.3 deg head-on, 9.0 deg at 30 deg and 5.2 deg at 60 deg.
     * A 7 deg error is inside the opening at 0 and 30 deg but outside at 60 deg. This is geometry,
     * not a turret fault, and it is why the report asks for lateral miss distance, not hit rate.
     */
    @Test public void openingAngularToleranceShrinksWithShotAngle() {
        double openingWidth = FieldGeometry.OPENING_WIDTH_INCHES * FieldGeometry.METERS_PER_INCH;
        double ballDiameter = 0.071; // FieldReference.md: pollen about 2.8 in
        double effective = openingWidth - ballDiameter;
        double[] halfAngle = new double[BETA_DEG.length];
        for (int i = 0; i < BETA_DEG.length; i++) {
            double projected = effective * Math.cos(Math.toRadians(BETA_DEG[i]));
            halfAngle[i] = Math.toDegrees(Math.atan(projected / 2 / PIVOT_RANGE_METERS));
        }
        System.out.println("Opening half-angle (deg) at " + PIVOT_RANGE_METERS + " m: "
                + java.util.Arrays.toString(halfAngle).replace(","," "));
        assertEquals("Head-on acceptance",10.32,halfAngle[0],.1);
        assertEquals("30 deg acceptance",8.95,halfAngle[2],.1);
        assertEquals("60 deg acceptance",5.20,halfAngle[4],.1);
        assertTrue("A constant 7 deg error fits head-on",7 < halfAngle[0]);
        assertTrue("A constant 7 deg error fits at 30 deg",7 < halfAngle[2]);
        assertFalse("A constant 7 deg error misses at 60 deg",7 < halfAngle[4]);
    }

    /**
     * A target-map error is a constant bearing bias for a fixed pivot, not an angle-dependent one.
     * At 1.2 m, 10 cm is 2.6 deg; explaining 15 deg would take about 55 cm of map error, which the
     * field reference would have shown elsewhere.
     */
    @Test public void targetMapYErrorIsSmallAtCloseRange() {
        GoalTarget trueTarget = target();
        GoalTarget biased = new GoalTarget(trueTarget.alliance,trueTarget.side,trueTarget.state,
                trueTarget.x,trueTarget.y+.10,trueTarget.height,trueTarget.calibrated,trueTarget.geometryId,
                trueTarget.tags.values().toArray(new GoalTarget.Tag[0]));
        PoseHistory history = localize(30,1,MOUNT);
        double commanded = Math.toDegrees(TeleOpFieldReference.yawRadians(history.current(lastTime()),biased,MOUNT));
        double error = commanded - internalYaw(30);
        System.out.printf(Locale.US,"target Y +10 cm at %.1f m -> %.2f deg%n",PIVOT_RANGE_METERS,error);
        assertEquals("10 cm map error is a small constant bias",2.56,error,.15);
    }

    /**
     * Fusion weight uses range and area only: the same tag at the same range gets the same weight
     * whether it faces the lens or is rolled/pitched into a grazing view where PnP yaw is least
     * trustworthy.
     */
    @Test public void tagUncertaintyDoesNotModelIncidenceOrPoseAmbiguity() {
        TagObservation headOn = new TagObservation(38,.2,-.1,1.0,0,0,Math.PI,1);
        TagObservation grazing = new TagObservation(38,.2,-.1,1.0,.6,-.5,Math.PI,1);
        assertEquals("Orientation never enters the fusion weight",
                headOn.uncertaintyMeters(),grazing.uncertaintyMeters(),1e-12);
    }

    /**
     * The 2026-12-10 code is not the old setup. These are the current constants, kept as a
     * forward-looking check only: the new encoder mesh and servo train must not be used to explain
     * the old hardware's symptoms.
     */
    @Test public void newGearingConstantsAreHypotheticalForTheOldSetup() {
        assertEquals("Current ring",122.0,TurretSubsystem.ROTATION_TURRET_GEAR_TEETH,1e-12);
        assertEquals("Current encoder ratio",3.05,TurretSubsystem.TURRET_TO_ENCODER_GEAR_RATIO,1e-12);
        assertEquals("Current servo/turret ratio",0.903703704,TurretSubsystem.ROTATION_GEAR_RATIO,1e-6);
        assertEquals("Turret turns 1.1066x the servo",1.106557377,1/TurretSubsystem.ROTATION_GEAR_RATIO,1e-6);
        assertEquals("Current tick scale",69.404444,TurretSubsystem.TURRET_TICKS_PER_DEGREE,1e-5);
        assertNotEquals("The old tick scale is not the current one",
                OLD_TICKS_PER_DEGREE,TurretSubsystem.TURRET_TICKS_PER_DEGREE,.001);
        // Hypothetical only: the encoder's 40T pinion on the 108T servo gear.
        double onServoGear = (108/40.0)*TurretSubsystem.ROTATION_GEAR_RATIO;
        double e = onServoGear/TurretSubsystem.TURRET_TO_ENCODER_GEAR_RATIO;
        assertEquals("108T servo-gear mesh would read 80 percent",.8,e,1e-12);
        System.out.printf(Locale.US,
                "Hypothetical new-gear e=%.3f would add %.1f deg at 60 after head-on trim%n",
                e,60*(1/e-1));
    }

    /**
     * Readback blind spot for any assumed ring count: the command scale and the tick scale both
     * derive from {@code ROTATION_TURRET_GEAR_TEETH}, so the encoder equals the command for every
     * angle. 135 here is a hypothetical real ring, not the servo gear. This is a property of the
     * current new-gearing code, shown here so the old-setup recommendation is not confused with it.
     */
    @Test public void readbackEqualsCommandForAnyAssumedRingToothCount() {
        double codeTeeth = TurretSubsystem.ROTATION_TURRET_GEAR_TEETH;
        for (double realTeeth : new double[]{108,122,135}) {
            for (double commanded = -180; commanded <= 180; commanded += 45) {
                double servoDegrees = commanded*TurretSubsystem.ROTATION_GEAR_RATIO;
                double physical = servoDegrees*(135/realTeeth);
                double ticks = physical*(8192*(realTeeth/40)/360);
                double readback = ticks/TurretSubsystem.TURRET_TICKS_PER_DEGREE;
                assertEquals("Readback cannot reveal a ring tooth-count error",commanded,readback,1e-9);
                assertEquals("Physical travel follows the real ring",commanded*codeTeeth/realTeeth,physical,1e-9);
            }
        }
    }
}
