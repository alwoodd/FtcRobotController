package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;

import org.lhssa.ftc.teamcode.pedroActions.PedroAction;
import org.lhssa.ftc.teamcode.pedroPathing.AllianceColor;

/**
 * Manages robot's intake functionality.
 * Turns off intake when balls in - balls out is >= 4.
 * Automatically reverses intake if a "foreign" nectar is detected.
 */
public class IntakeHardware implements PedroAction {
    private boolean isIntakeOn = false;
    private final DcMotorEx intakeMotor;
    private final BallDetector intakeBallDetector;
    private final BallDetector outtakeBallDetector;
    private boolean isComplete = false;
    private String description;

    public IntakeHardware(OpMode opMode, AllianceColor allianceColor) {
        HardwareMap hardwareMap = opMode.hardwareMap;

        this.intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        this.intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        this.intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);

        NormalizedColorSensor intakeColorSensor = hardwareMap.get(NormalizedColorSensor.class, "intakeColorSensor");
        //Outtake can also be shooter's intake sensor.
        NormalizedColorSensor outtakeColorSensor = hardwareMap.get(NormalizedColorSensor.class, "outtakeColorSensor");

        this.intakeBallDetector = new BallDetector(intakeColorSensor, allianceColor);
        this.outtakeBallDetector = new BallDetector(outtakeColorSensor, allianceColor);

        intakeOff();
    }

    /**
     * Call this continually.
     * If isIntakeOn, caller wants the intake to remain on unless:
     *   1) numBallsCollected >= 4
     *   2) isForeignNectarDetected
     * <p>
     *   For case 1, the intake remains off while numBallsCollected >= 4. Otherwise, the intake is on.
     *   For case 2, the intake reverses until !isForeignNectarDetected. Afterward, the intake is turned back on.
     * <p>
     *   If !isIntakeOn, the intake remains off unconditionally.
     */
    @Override
    public void update() {
        if (!isIntakeOn) return;

        intakeBallDetector.update();
        outtakeBallDetector.update();

        if (intakeBallDetector.isForeignNectarDetected()) {
            description = "Foreign Nectar Detected!";
            reverseIntake();
        }
        else {
            //intakeOn(); //turn intake back on
            intakeMotor.setPower(1);
            int numBallsCollected = intakeBallDetector.getBallCount() - outtakeBallDetector.getBallCount();
            description = intakeBallDetector.getBallCount() + " balls in - " + outtakeBallDetector.getBallCount() + " balls out = " + numBallsCollected + " balls collected";

            if (numBallsCollected >= 4) {
                //intakeOff();
                intakeMotor.setPower(0);
            }
        }
    }

    /**
     * @return true if intakeOff() is called, false if intakeOn() is called.
     */
    @Override
    public boolean isComplete() {
        return isComplete;
    }

    @Override
    public String getDescription() {
        return description;
    }

    /**
     * Calls intakeOff().
     */
    @Override
    public void reset() {
        intakeOff();
    }

    /**
     * Intake is on, contingent on the conditions during update().
     */
    public void intakeOn() {
        isIntakeOn = true;
        intakeMotor.setPower(1);
        isComplete = false;
        description = "Intake On";
    }

    /**
     * Intake is off, and remains off.
     */
    public void intakeOff() {
        isIntakeOn = false;
        intakeMotor.setPower(0);
        isComplete = true;
        description = "Intake Off";
    }

    /**
     * @return BallDetector for intake
     */
    public BallDetector getIntakeBallDetector() {
        return intakeBallDetector;
    }

    private void reverseIntake() {
        isIntakeOn = true;
        intakeMotor.setPower(-1);
        description = "Intake REVERSED";
    }

    /**
     * Uses a NormalizedColorSensor to detect a foreign nectar,
     * or to increment a ball counter if foreign nectar not detected.
     */
    public static class BallDetector {
        private final NormalizedColorSensor colorSensor;
        private final AllianceColor allianceColor;
        private boolean wasColorDetected = false;
        private boolean isForeignNectarDetected = false;
        private int ballCount = 0;

        public BallDetector(NormalizedColorSensor colorSensor, AllianceColor allianceColor) {
            this.colorSensor = colorSensor;
            this.allianceColor = allianceColor;
        }

        /**
         * Call this continually to update ball count and isForeignNectarDetected.
         */
        private void update() {
            BallColor currentBallColor = BallColor.INSTANCE.getBallColor(colorSensor);

            detectForeignNectarColor(currentBallColor);

            if (!isForeignNectarDetected) {
                if (currentBallColor != BallColor.UNKNOWN) {
                    //Only increment ballCount once per contiguous detections of any color.
                    if (!wasColorDetected) {
                        ballCount++;
                        wasColorDetected = true;
                    }
                }
                else {
                    wasColorDetected = false;
                }
            }
        }

        private void detectForeignNectarColor(BallColor ballColor) {
            isForeignNectarDetected = false;

            if (allianceColor == AllianceColor.BLUE) {
                if (ballColor == BallColor.RED) {
                    isForeignNectarDetected = true;
                }
            }
            else if (ballColor == BallColor.BLUE) {
                isForeignNectarDetected = true;
            }
        }

        private boolean isForeignNectarDetected() {
            return isForeignNectarDetected;
        }

        public int getBallCount() {
            return ballCount;
        }
    }
}