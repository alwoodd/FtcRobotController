package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.lhssa.ftc.teamcode.pedroActions.PedroActionRunUntilComplete;
import org.lhssa.ftc.teamcode.pedroActions.PedroActionWithRunnable;
import org.lhssa.ftc.teamcode.pedroActions.PedroTimerAction;
import org.firstinspires.ftc.teamcode.teamPedroPathing.PedroPathConfiguration;
import org.firstinspires.ftc.teamcode.teamPedroPathing.TeamPoses;
import org.lhssa.ftc.teamcode.pedroActions.PedroAction;
import org.lhssa.ftc.teamcode.pedroActions.PedroActionManager;
import org.lhssa.ftc.teamcode.pedroActions.PedroActionPath;
import org.lhssa.ftc.teamcode.pedroPathing.AllianceColor;
import org.lhssa.ftc.teamcode.pedroPathing.HeadingInterpolationType;
import org.lhssa.ftc.teamcode.pedroPathing.PedroMotion;
import org.lhssa.ftc.teamcode.pedroPathing.PedroPathTelemetry;
import org.lhssa.ftc.teamcode.pedroPathing.PedroPather;
import org.lhssa.ftc.teamcode.pedroPathing.PedroTeleopData;

/*
 * This OpMode demonstrates how to use pedroActions and pedroPathing from the PedroLib module.
 */
@Autonomous
public class BioBuzzAutonomous extends OpMode {
    private AllianceColor allianceColor = AllianceColor.BLUE;
    private FrontBackLocation frontBackLocation = FrontBackLocation.BACK;
    private PedroActionManager actionManager;
    private PedroPather pedroPather;
    private PedroMotion pedroMotion;
    private PedroAction currentAction;
    private PedroPathTelemetry pedroTelemetry;
    private Follower follower;
    private LimelightHardware limelight;
    private IntakeHardware intakeHardware;
    private final int RED_LIMELIGHT_PIPELINE = 3;
    private final int BLUE_LIMELIGHT_PIPELINE = 2;
    private Timer shootTimer; //Emulates using a shooter
    private Timer intakeTimer; //Max time to wait for intake quota

    //All of these PedroActions are created once, then used in more than one place.
    private PedroActionRunUntilComplete shooterAction;
    private PedroActionRunUntilComplete waitForHiveUpAction;
    private PedroActionRunUntilComplete timedQuotaIntakeAction;
    private PedroTimerAction timeToParkAction;

    private final double MAX_SECONDS_BEFORE_PARK = 25;
    private Pose startPose;
    private PedroAction parkAction;

    private RobotHardware robot;

    @Override
    public void init() {
        follower = new PedroPathConfiguration(this).getFollower();
        actionManager = new PedroActionManager();
        pedroMotion = new PedroMotion(follower);
        shootTimer = new Timer();
        intakeTimer = new Timer();

        shooterAction = new PedroActionRunUntilComplete("Shooting...", this::shootUntilComplete);
        waitForHiveUpAction = new PedroActionRunUntilComplete("Waiting for Hive Up", this::waitUntilHiveUp);
        timeToParkAction = new PedroTimerAction("Time to park!", MAX_SECONDS_BEFORE_PARK);
        timedQuotaIntakeAction = new PedroActionRunUntilComplete("Timed Quota pickup",this::timedPickupQuota);

        robot = new RobotHardware(this);
    }

    public void init_loop() {
        initSetup();
    }

    public void start() {
        pedroPather = new PedroPather(TeamPoses.canonicalColor, allianceColor, PedroPather::FlipRoutineAlliancesOnOppositeSides);
        pedroTelemetry = new PedroPathTelemetry(telemetry, follower, allianceColor);
        limelight = new LimelightHardware(this, allianceColor == AllianceColor.BLUE ? BLUE_LIMELIGHT_PIPELINE : RED_LIMELIGHT_PIPELINE);
        intakeHardware = new IntakeHardware(this, allianceColor);

        actionSetup();
        follower.setPose(startPose);
        timeToParkAction.reset();

        //Prime currentAction
        currentAction = actionManager.next();
        pedroTelemetry.pathTelemetry(currentAction.getDescription());
    }

    @Override
    public void loop() {
        follower.update();
        /*
         * This PedroTimerAction is run on every loop.
         * Once it isComplete(), ignoreRemainingActions() and park.
         */
        timeToParkAction.update();
        if (timeToParkAction.isComplete()) {
            actionManager.ignoreRemainingActions();
            currentAction = parkAction;
            pedroTelemetry.pathTelemetry(currentAction.getDescription());
        }

        /*
         * Continually call intakeHardware update.
         * This allows the intake functionality to run independent of the currentAction.
         */
        intakeHardware.update();

        pedroTelemetry.pathTelemetry(currentAction.getDescription() + "\n" +
            intakeHardware.getDescription());

        currentAction.update();
        if (currentAction.isComplete()) {
            if (actionManager.hasNext()) {
                currentAction = actionManager.next();
            }
            else {
                requestOpModeStop(); //Stop when no more actions.
            }
        }
    }

    /**
     * Store the latest Pose and AllianceColor for use in the Teleop.
     */
    public void stop() {
        PedroTeleopData.allianceColor = allianceColor;
        PedroTeleopData.startingPose = follower.pose();
    }

    /**
     * This is called repeatedly by shooterAction until the shooter reports isComplete().
     * @return true when shooting is complete
     */
    private boolean shootUntilComplete() {
        boolean isComplete;

        if (!shooterAction.isStarted()) {
                //shoot motor on:
                shootTimer.reset();
                shooterAction.start();
        }

        //shoot motor off:
        isComplete = shootTimer.milliseconds() > 3000;

        return isComplete;
    }

    /**
     * This is called repeatedly by waitForHiveDownAction until the hive is down.
     * @return true when the limelight detects the hive is up
     */
    private boolean waitUntilHiveUp() {
        boolean isHiveUp = false;

        if (!waitForHiveUpAction.isStarted()) {
           limelight.beginSearch();
           waitForHiveUpAction.start();
        }

        limelight.update();
        if (limelight.isLastResultValid())//.getTagIds().length > 0)
        {
            limelight.endSearch();
            isHiveUp = true;
        }
        return isHiveUp;
    }

    /**
     * This is called repeatedly by timedQuotaIntakeAction until either
     * intakeTimer elapses or enough balls have been intake.
     * @return true when we're done intaking.
     */
    private boolean timedPickupQuota() {
        boolean isQuotaMet = false;

        if (!timedQuotaIntakeAction.isStarted()) {
            intakeTimer.reset();
            timedQuotaIntakeAction.start();
        }
        else if (intakeTimer.seconds() > 3 || intakeHardware.getIntakeBallDetector().getBallCount() >= 4) {
            isQuotaMet = true;
            intakeHardware.intakeOff();
        }

        return isQuotaMet;
    }

    /**
     * Configure OpMode for the match
     */
    private void initSetup() {
        telemetry.addLine("Press X to toggle Alliance");
        telemetry.addData("Current alliance", allianceColor.toString());
        telemetry.addLine("Press Y to toggle Side");
        telemetry.addData("Current side", frontBackLocation.toString());
        telemetry.update();

        allianceColor = AllianceColor.INSTANCE.toggleColor(gamepad1.xWasPressed(), allianceColor);
        frontBackLocation = FrontBackLocation.INSTANCE.toggleLocation(gamepad1.yWasPressed(), frontBackLocation);
    }

    /**
     * Add all the PedroActions in the order they should run to the PedroActionManager.
     */
    private void actionSetup() {
        //This is all from the BLUE PoV.
        if ((allianceColor == AllianceColor.BLUE && frontBackLocation == FrontBackLocation.BACK) ||
            (allianceColor == AllianceColor.RED && frontBackLocation == FrontBackLocation.FRONT)) {
            startPose = pedroPather.normalizePose(TeamPoses.shootBackBiobuzz);
            actionManager.add(this.shooterAction);
            actionManager.add(new PedroActionWithRunnable("Going to garden",
                pedroPather.pathBetween(TeamPoses.shootBackBiobuzz, TeamPoses.beginGardenPickup, HeadingInterpolationType.TANGENT),
                pedroMotion,
                intakeHardware::intakeOn));
            actionManager.add(new PedroActionPath("Picking up pollen from garden",
                    pedroPather.pathBetween(TeamPoses.beginGardenPickup, TeamPoses.endGardenPickup, HeadingInterpolationType.TANGENT),
                    pedroMotion,.1));
            actionManager.add(this.timedQuotaIntakeAction);
            actionManager.add(new PedroActionPath("Back to shoot position",
                pedroPather.pathBetween(TeamPoses.endGardenPickup, TeamPoses.shootBackBiobuzz, HeadingInterpolationType.LINEAR),
                pedroMotion));
            actionManager.add(this.waitForHiveUpAction);
            actionManager.add(this.shooterAction);
            parkAction = new PedroActionPath("Parking!",
                pedroPather.pathBetween(HeadingInterpolationType.TANGENT, TeamPoses.shootBackBiobuzz, TeamPoses.parkMidBiobuzz, TeamPoses.parkEndBiobuzz),
                pedroMotion);
            actionManager.add(parkAction);
        }
        else {
            startPose = pedroPather.normalizePose(TeamPoses.shootFrontBiobuzz);
            actionManager.add(this.waitForHiveUpAction);
            actionManager.add(this.shooterAction);
            parkAction = new PedroActionPath("Parking",
                pedroPather.pathBetween(TeamPoses.shootFrontBiobuzz, TeamPoses.parkEndBiobuzz), pedroMotion);
            actionManager.add(parkAction);
        }
    }
}