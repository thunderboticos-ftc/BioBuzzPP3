package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Two-wheel launcher controller with two independent discrete-time LQI loops.
 *
 * The ratio is used ONLY to generate the junior wheel reference:
 *     juniorTarget = ratio * mainTarget
 *
 * The measured ratio is telemetry/diagnostic information. It does not enter
 * either motor's feedback law, so a transient on one wheel does not directly
 * command a correction on the other wheel.
 *
 * Main wheel: external REV Through Bore encoder, measured by position delta.
 * Junior wheel: built-in motor encoder.
 *
 * Call update() regularly from the OpMode loop (ideally every 10-20 ms).
 */

public class LauncherLQR {

    public static class Config {
        // Main external Through Bore encoder.
        public double mainEncoderTicksPerRev = 8192.0;
        public double mainEncoderRotationsPerWheelRev = 1.0;

        // Junior motor built-in encoder.
        public double juniorTicksPerMotorRev = 28.0;

        // Motor revolutions per wheel revolution (1.0 = direct drive).
        public double mainMotorToWheelRatio = 1.0;
        public double juniorMotorToWheelRatio = 1.0;

        // Wheel circumferences: MAIN 90 mm diameter; JUNIOR 50.8 mm diameter.
        public double mainWheelCircumferenceMeters = 0.2827433388;
        public double juniorWheelCircumferenceMeters = 0.1595929068;

        // Motor no-load shaft speeds. Confirm against the actual motor setup.
        public double mainMotorFreeSpeedRpm = 6000.0;
        public double juniorMotorFreeSpeedRpm = 6000.0;

        // First-order motor model time constants. Identify experimentally if possible.
        public double mainTimeConstantSeconds = 0.20;
        public double juniorTimeConstantSeconds = 0.05;

        // Junior/main target surface-speed ratio. Used to generate junior reference only.
        public double ratio = 0.50;

        // Main empirical feedforward: power = slope * target speed + intercept.
        public static double mainFeedforwardSlope = 0.051;
        public static double mainFeedforwardIntercept = -0.0134;

        // Legacy field retained for source compatibility; ratio is no longer a feedback state.
        @Deprecated public double qRatioError = 0.0;

        // Independent LQI weights for MAIN.
        public static double qMainSpeed = 4.0;
        public static double qMainIntegral = 0.20;
        public static double rMainPower = 0.8;

        // Independent LQI weights for JUNIOR.
        public static double qJuniorSpeed = 4.0;
        public static double qJuniorIntegral = 0.20;
        public static double rJuniorPower = 1.5;

        // Integral limits (m/s * s).
        public static double maxIntegralMainError = 0.75;
        public static double maxIntegralJuniorError = 0.75;

        // Model update period. Keep near the actual OpMode loop period.
        public double dtSeconds = 0.020;
        public int riccatiIterations = 5000;
        public double riccatiTolerance = 1e-9;

        // Main encoder finite-difference low-pass filter. Zero disables filtering.
        public double mainVelocityFilterTimeConstantSeconds = 0.035;

        public double minPower = 0.0;
        public double maxPower = 1.0;
    }

    public static class State {
        public final double mainSpeedMps;
        public final double mainRawSpeedMps;
        public final double juniorSpeedMps;
        public final double targetMainSpeedMps;
        public final double targetJuniorSpeedMps;
        public final double mainErrorMps;
        public final double juniorErrorMps;
        public final double ratioErrorMps;
        public final double actualRatio;
        public final double mainPower;
        public final double juniorPower;
        public final double mainEncoderDeltaTicks;
        public final double mainEncoderSampleDt;
        public final double integralMainError;
        public final double integralJuniorError;
        public final boolean mainRiccatiConverged;
        public final boolean juniorRiccatiConverged;
        /** Compatibility alias: true only when both independent Riccati solvers converge. */
        public final boolean riccatiConverged;
        public final boolean enabled;

        private State(double mainSpeedMps, double mainRawSpeedMps,
                      double juniorSpeedMps, double targetMainSpeedMps,
                      double targetJuniorSpeedMps, double mainErrorMps,
                      double juniorErrorMps, double ratioErrorMps,
                      double actualRatio, double mainPower, double juniorPower,
                      double mainEncoderDeltaTicks, double mainEncoderSampleDt,
                      double integralMainError, double integralJuniorError,
                      boolean mainRiccatiConverged, boolean juniorRiccatiConverged,
                      boolean enabled) {
            this.mainSpeedMps = mainSpeedMps;
            this.mainRawSpeedMps = mainRawSpeedMps;
            this.juniorSpeedMps = juniorSpeedMps;
            this.targetMainSpeedMps = targetMainSpeedMps;
            this.targetJuniorSpeedMps = targetJuniorSpeedMps;
            this.mainErrorMps = mainErrorMps;
            this.juniorErrorMps = juniorErrorMps;
            this.ratioErrorMps = ratioErrorMps;
            this.actualRatio = actualRatio;
            this.mainPower = mainPower;
            this.juniorPower = juniorPower;
            this.mainEncoderDeltaTicks = mainEncoderDeltaTicks;
            this.mainEncoderSampleDt = mainEncoderSampleDt;
            this.integralMainError = integralMainError;
            this.integralJuniorError = integralJuniorError;
            this.mainRiccatiConverged = mainRiccatiConverged;
            this.juniorRiccatiConverged = juniorRiccatiConverged;
            this.riccatiConverged = mainRiccatiConverged && juniorRiccatiConverged;
            this.enabled = enabled;
        }
    }

    private static class LqiLoop {
        double a;
        double b;
        double kSpeed;
        double kIntegral;
        boolean converged;

        void calculate(double timeConstant, double maxSpeed, double dt,
                       double qSpeed, double qIntegral, double r,
                       int maxIterations, double tolerance) {
            a = Math.exp(-dt / timeConstant);
            b = (1.0 - a) * maxSpeed;

            // Augmented state: [measuredSpeed - targetSpeed, integral(target - measured)].
            // x[k+1] = A*x[k] + B*deltaPower
            double a00 = a;
            double a01 = 0.0;
            double a10 = -dt;
            double a11 = 1.0;
            double b0 = b;
            double b1 = 0.0;

            // P starts at Q. Iterate the 2x2 discrete algebraic Riccati equation.
            double p00 = qSpeed;
            double p01 = 0.0;
            double p10 = 0.0;
            double p11 = qIntegral;
            converged = false;

            for (int i = 0; i < maxIterations; i++) {
                // s = R + B' P B (scalar)
                double s = r + b0 * (p00 * b0 + p01 * b1)
                        + b1 * (p10 * b0 + p11 * b1);
                if (!Double.isFinite(s) || s <= 1e-12) {
                    throw new IllegalStateException("Invalid scalar in LQI Riccati solver.");
                }

                // v = B' P A (1x2)
                double v0 = b0 * (p00 * a00 + p01 * a10)
                        + b1 * (p10 * a00 + p11 * a10);
                double v1 = b0 * (p00 * a01 + p01 * a11)
                        + b1 * (p10 * a01 + p11 * a11);

                // A' P A
                double pa00 = p00 * a00 + p01 * a10;
                double pa01 = p00 * a01 + p01 * a11;
                double pa10 = p10 * a00 + p11 * a10;
                double pa11 = p10 * a01 + p11 * a11;
                double atpa00 = a00 * pa00 + a10 * pa10;
                double atpa01 = a00 * pa01 + a10 * pa11;
                double atpa10 = a01 * pa00 + a11 * pa10;
                double atpa11 = a01 * pa01 + a11 * pa11;

                double n00 = qSpeed + atpa00 - (v0 * v0) / s;
                double n01 = atpa01 - (v0 * v1) / s;
                double n10 = atpa10 - (v1 * v0) / s;
                double n11 = qIntegral + atpa11 - (v1 * v1) / s;

                double difference = Math.max(
                        Math.max(Math.abs(n00 - p00), Math.abs(n01 - p01)),
                        Math.max(Math.abs(n10 - p10), Math.abs(n11 - p11)));

                p00 = n00;
                p01 = n01;
                p10 = n10;
                p11 = n11;

                if (difference < tolerance) {
                    converged = true;
                    break;
                }
            }

            // K = (R + B'PB)^-1 B'PA
            double finalS = r + b0 * (p00 * b0 + p01 * b1)
                    + b1 * (p10 * b0 + p11 * b1);
            double finalV0 = b0 * (p00 * a00 + p01 * a10)
                    + b1 * (p10 * a00 + p11 * a10);
            double finalV1 = b0 * (p00 * a01 + p01 * a11)
                    + b1 * (p10 * a01 + p11 * a11);
            kSpeed = finalV0 / finalS;
            kIntegral = finalV1 / finalS;
        }

        double correction(double speedErrorMeasuredMinusTarget, double integralError) {
            return -(kSpeed * speedErrorMeasuredMinusTarget + kIntegral * integralError);
        }
    }

    private final DcMotorEx mainMotor;
    private final DcMotorEx juniorMotor;
    private final DcMotorEx mainExternalEncoder;
    private final Config c;

    private final LqiLoop mainLoop = new LqiLoop();
    private final LqiLoop juniorLoop = new LqiLoop();

    private double targetMainSpeedMps;
    private double integralMainError;
    private double integralJuniorError;
    private double mainPower;
    private double juniorPower;
    private boolean enabled;

    private int lastMainEncoderPosition;
    private long lastMainEncoderTimeNs;
    private double filteredMainSpeedMps;
    private boolean mainEncoderInitialized;
    private double lastMainRawSpeedMps;
    private double lastMainEncoderDeltaTicks;
    private double lastMainEncoderDt;

    public LauncherLQR(DcMotorEx mainMotor, DcMotorEx juniorMotor,
                       DcMotorEx mainExternalEncoder, Config config) {
        if (mainMotor == null || juniorMotor == null || mainExternalEncoder == null || config == null) {
            throw new IllegalArgumentException("Motors, external encoder and config cannot be null.");
        }
        this.mainMotor = mainMotor;
        this.juniorMotor = juniorMotor;
        this.mainExternalEncoder = mainExternalEncoder;
        this.c = config;

        validateConfig();
        mainExternalEncoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        mainExternalEncoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        lastMainEncoderPosition = mainExternalEncoder.getCurrentPosition();
        lastMainEncoderTimeNs = System.nanoTime();
        mainEncoderInitialized = true;

        rebuildController();
        mainMotor.setPower(0.0);
        juniorMotor.setPower(0.0);
    }

    private void validateConfig() {
        if (c.mainEncoderTicksPerRev <= 0 || c.mainEncoderRotationsPerWheelRev <= 0
                || c.juniorTicksPerMotorRev <= 0 || c.mainMotorToWheelRatio <= 0
                || c.juniorMotorToWheelRatio <= 0 || c.mainWheelCircumferenceMeters <= 0
                || c.juniorWheelCircumferenceMeters <= 0 || c.mainMotorFreeSpeedRpm <= 0
                || c.juniorMotorFreeSpeedRpm <= 0 || c.mainTimeConstantSeconds <= 0
                || c.juniorTimeConstantSeconds <= 0 || c.mainVelocityFilterTimeConstantSeconds < 0
                || c.dtSeconds <= 0 || c.ratio < 0 || c.qMainSpeed < 0
                || c.qMainIntegral < 0 || c.qJuniorSpeed < 0 || c.qJuniorIntegral < 0
                || c.maxIntegralMainError <= 0 || c.maxIntegralJuniorError <= 0
                || c.rMainPower <= 0 || c.rJuniorPower <= 0 || c.riccatiIterations <= 0
                || c.riccatiTolerance <= 0 || !Double.isFinite(c.mainFeedforwardSlope)
                || !Double.isFinite(c.mainFeedforwardIntercept)
                || c.minPower < -1 || c.maxPower > 1 || c.minPower >= c.maxPower) {
            throw new IllegalArgumentException("Invalid LauncherLQR configuration.");
        }
    }

    /** Main wheel tangential-speed reference in m/s. Junior reference follows ratio * main. */
    public void setTargetSpeed(double mainSpeedMps) {
        if (!Double.isFinite(mainSpeedMps) || mainSpeedMps < 0) {
            throw new IllegalArgumentException("Target must be finite and >= 0.");
        }
        if (Math.abs(mainSpeedMps - targetMainSpeedMps) > 0.25) {
            resetIntegral();
        }
        targetMainSpeedMps = mainSpeedMps;
    }

    public void setRatio(double ratio) {
        if (!Double.isFinite(ratio) || ratio < 0) {
            throw new IllegalArgumentException("Ratio must be finite and >= 0.");
        }
        c.ratio = ratio;
        // Ratio only changes the junior reference; no Riccati recalculation is needed.
        resetIntegral();
    }

    public double getRatio() { return c.ratio; }
    /** Retained for compatibility with the previous class API. */
    public double getMainRealSpeed(double targetSpeedMps) {
        return targetSpeedMps / (1.0 + getRatio());
    }
    public double getTargetSpeed() { return targetMainSpeedMps; }
    public double getTargetJuniorSpeed() { return c.ratio * targetMainSpeedMps; }
    public boolean isEnabled() { return enabled; }

    public void resetIntegral() {
        integralMainError = 0.0;
        integralJuniorError = 0.0;
    }

    /** Recalculate both independent LQI gains after changing model/Q/R values. */
    public void rebuildController() {
        validateConfig();
        double vmaxMain = getMainMaxWheelSpeedMps();
        double vmaxJunior = getJuniorMaxWheelSpeedMps();
        mainLoop.calculate(c.mainTimeConstantSeconds, vmaxMain, c.dtSeconds,
                c.qMainSpeed, c.qMainIntegral, c.rMainPower,
                c.riccatiIterations, c.riccatiTolerance);
        juniorLoop.calculate(c.juniorTimeConstantSeconds, vmaxJunior, c.dtSeconds,
                c.qJuniorSpeed, c.qJuniorIntegral, c.rJuniorPower,
                c.riccatiIterations, c.riccatiTolerance);
    }

    public void enable() { enabled = true; }

    public void disable() {
        enabled = false;
        targetMainSpeedMps = 0.0;
        resetIntegral();
        mainPower = 0.0;
        juniorPower = 0.0;
        mainMotor.setPower(0.0);
        juniorMotor.setPower(0.0);
    }

    public State update() {
        sampleMainExternalEncoder();

        double vm = filteredMainSpeedMps;
        double vj = encoderTicksPerSecondToMps(juniorMotor.getVelocity(),
                c.juniorTicksPerMotorRev, c.juniorMotorToWheelRatio,
                c.juniorWheelCircumferenceMeters);

        double tm = targetMainSpeedMps;
        double tj = c.ratio * tm;
        double em = vm - tm;
        double ej = vj - tj;
        double ratioError = vj - c.ratio * vm;
        double actualRatio = vm > 1e-6 ? vj / vm : 0.0;

        if (enabled && tm > 0.0) {
            double dt = lastMainEncoderDt > 0.0
                    ? clamp(lastMainEncoderDt, 0.005, 0.050) : c.dtSeconds;

            double candidateMainIntegral = clamp(
                    integralMainError - em * dt,
                    -c.maxIntegralMainError, c.maxIntegralMainError);
            double candidateJuniorIntegral = clamp(
                    integralJuniorError - ej * dt,
                    -c.maxIntegralJuniorError, c.maxIntegralJuniorError);

            double ffMain = c.mainFeedforwardSlope * tm + c.mainFeedforwardIntercept;
            double ffJunior = tj / getJuniorMaxWheelSpeedMps();

            double rawMain = ffMain + mainLoop.correction(em, candidateMainIntegral);
            double rawJunior = ffJunior + juniorLoop.correction(ej, candidateJuniorIntegral);

            // Independent conditional-integration anti-windup for each motor.
            boolean mainSaturatedFurther =
                    (rawMain > c.maxPower && (tm - vm) > 0.0)
                            || (rawMain < c.minPower && (tm - vm) < 0.0);
            boolean juniorSaturatedFurther =
                    (rawJunior > c.maxPower && (tj - vj) > 0.0)
                            || (rawJunior < c.minPower && (tj - vj) < 0.0);

            if (mainSaturatedFurther) {
                candidateMainIntegral = integralMainError;
                rawMain = ffMain + mainLoop.correction(em, candidateMainIntegral);
            }
            if (juniorSaturatedFurther) {
                candidateJuniorIntegral = integralJuniorError;
                rawJunior = ffJunior + juniorLoop.correction(ej, candidateJuniorIntegral);
            }

            integralMainError = candidateMainIntegral;
            integralJuniorError = candidateJuniorIntegral;
            mainPower = clamp(rawMain, c.minPower, c.maxPower);
            juniorPower = clamp(rawJunior, c.minPower, c.maxPower);
        } else {
            mainPower = 0.0;
            juniorPower = 0.0;
            resetIntegral();
        }

        mainMotor.setPower(mainPower);
        juniorMotor.setPower(juniorPower);

        return new State(vm, lastMainRawSpeedMps, vj, tm, tj,
                em, ej, ratioError, actualRatio, mainPower, juniorPower,
                lastMainEncoderDeltaTicks, lastMainEncoderDt,
                integralMainError, integralJuniorError,
                mainLoop.converged, juniorLoop.converged, enabled);
    }

    private void sampleMainExternalEncoder() {
        long nowNs = System.nanoTime();
        int currentPosition = mainExternalEncoder.getCurrentPosition();
        if (!mainEncoderInitialized) {
            lastMainEncoderPosition = currentPosition;
            lastMainEncoderTimeNs = nowNs;
            mainEncoderInitialized = true;
            return;
        }

        double dt = (nowNs - lastMainEncoderTimeNs) / 1_000_000_000.0;
        int deltaTicks = currentPosition - lastMainEncoderPosition;
        lastMainEncoderPosition = currentPosition;
        lastMainEncoderTimeNs = nowNs;
        if (dt <= 0.0) return;

        lastMainEncoderDeltaTicks = deltaTicks;
        lastMainEncoderDt = dt;
        double encoderRps = Math.abs(deltaTicks) / c.mainEncoderTicksPerRev / dt;
        double wheelRps = encoderRps / c.mainEncoderRotationsPerWheelRev;
        double rawSpeed = wheelRps * c.mainWheelCircumferenceMeters;
        lastMainRawSpeedMps = rawSpeed;

        double tau = c.mainVelocityFilterTimeConstantSeconds;
        if (tau <= 0.0 || !mainEncoderInitialized || filteredMainSpeedMps == 0.0) {
            filteredMainSpeedMps = rawSpeed;
        } else {
            double alpha = 1.0 - Math.exp(-dt / tau);
            filteredMainSpeedMps += alpha * (rawSpeed - filteredMainSpeedMps);
            filteredMainSpeedMps = rawSpeed;
        }
    }

    public void addTelemetry(Telemetry telemetry, State s) {
        telemetry.addLine("=== INDEPENDENT LQI LAUNCHER ===");
        telemetry.addData("Enabled", s.enabled);
        telemetry.addData("MAIN Riccati converged", s.mainRiccatiConverged);
        telemetry.addData("JUNIOR Riccati converged", s.juniorRiccatiConverged);

        telemetry.addLine("--- MAIN ---");
        telemetry.addData("Speed filtered (m/s)", "%.3f", s.mainSpeedMps);
        telemetry.addData("Speed raw (m/s)", "%.3f", s.mainRawSpeedMps);
        telemetry.addData("Target (m/s)", "%.3f", s.targetMainSpeedMps);
        telemetry.addData("Error (m/s)", "%.3f", s.mainErrorMps);
        telemetry.addData("Power", "%.3f", s.mainPower);
        telemetry.addData("Integral", "%.4f", s.integralMainError);
        telemetry.addData("Encoder delta ticks", "%.0f", s.mainEncoderDeltaTicks);
        telemetry.addData("Encoder sample dt (ms)", "%.2f", s.mainEncoderSampleDt * 1000.0);

        telemetry.addLine("--- JUNIOR ---");
        telemetry.addData("Speed (m/s)", "%.3f", s.juniorSpeedMps);
        telemetry.addData("Target (m/s)", "%.3f", s.targetJuniorSpeedMps);
        telemetry.addData("Error (m/s)", "%.3f", s.juniorErrorMps);
        telemetry.addData("Power", "%.3f", s.juniorPower);
        telemetry.addData("Integral", "%.4f", s.integralJuniorError);

        telemetry.addLine("--- RATIO (DIAGNOSTIC ONLY) ---");
        telemetry.addData("Target ratio", "%.3f", c.ratio);
        telemetry.addData("Actual ratio", "%.3f", s.actualRatio);
        telemetry.addData("Ratio error (m/s)", "%.3f", s.ratioErrorMps);
    }

    public static double encoderTicksPerSecondToMps(double ticksPerSecond,
                                                    double ticksPerMotorRev, double motorToWheelRatio,
                                                    double wheelCircumferenceMeters) {
        double motorRps = Math.abs(ticksPerSecond) / ticksPerMotorRev;
        double wheelRps = motorRps / motorToWheelRatio;
        return wheelRps * wheelCircumferenceMeters;
    }

    private double getMainMaxWheelSpeedMps() {
        return (c.mainMotorFreeSpeedRpm / 60.0)
                / c.mainMotorToWheelRatio * c.mainWheelCircumferenceMeters;
    }

    private double getJuniorMaxWheelSpeedMps() {
        return (c.juniorMotorFreeSpeedRpm / 60.0)
                / c.juniorMotorToWheelRatio * c.juniorWheelCircumferenceMeters;
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
