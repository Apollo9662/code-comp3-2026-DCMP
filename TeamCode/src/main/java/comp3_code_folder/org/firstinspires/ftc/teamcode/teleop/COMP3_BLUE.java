package comp3_code_folder.org.firstinspires.ftc.teamcode.teleop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.acmerobotics.roadrunner.util.Angle;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import comp3_code_folder.org.firstinspires.ftc.teamcode.drive.PoseStorage;
import comp3_code_folder.org.firstinspires.ftc.teamcode.drive.SampleMecanumDrive;

@Config
@TeleOp(name = "comp_BLUE", group = "drive")

public class COMP3_BLUE extends LinearOpMode {

    // Hardware
    private DcMotor intakeMotor;
    private DcMotorEx shootU;
    private DcMotorEx shootD;
    private DcMotorEx transferMotor;
    private Servo sBlock;
    private SampleMecanumDrive drive;
    private Limelight3A limelight;

    // Target Pose
    public static Pose2d targetPoseBlue = new Pose2d(-17.05, -16.78, Math.toRadians(-135));

    public static final double M_TO_IN = 39.37;

    // PID Drive
    public static double holdKp = 0.04;
    public static double holdKi = 0.003;
    public static double holdKd = 0.18;
    public static double holdKh = 1.2;

    private double xIntegral = 0;
    private double yIntegral = 0;
    private IMU imuClean;

    // PID Shooter
    public static double p = 100;
    public static double i = 1.2;
    public static double d = 3;
    public static double f = 0;
    public static double shootTargetRpm = 2250;
    public static final double TICKS_PER_REV = 28.0;
    public static final double RPM_TOLERANCE = 130;

    // Drive
    public static double drivePower = 0.9;
    public static double rotationPower = 0.9;

    // Servo
    public static double bOpen = 0.556; // 0.556
    public static double bClose = 0.49; // 0.501 // 0.51
    public static double hoodOpen = 0.47;


    enum ShootState {
        IDLE, OPEN_BLOCK, RUN_TRANSFER
    }

    private ShootState currentShootState = ShootState.IDLE;
    private final ElapsedTime shootTimer = new ElapsedTime();

    private boolean limelightAlign = false;
    private boolean readyToShoot = false;
    private boolean lastGamepad1B = false;
    private boolean lastGamepad1back = false;
    private boolean lastGamepad1Y = false;

    @Override
    public void runOpMode() throws InterruptedException {

        FtcDashboard dashboard = FtcDashboard.getInstance();
        telemetry = new MultipleTelemetry(telemetry, dashboard.getTelemetry());

        drive = new SampleMecanumDrive(hardwareMap);
        drive.setPoseEstimate(PoseStorage.currentPose);

        intakeMotor = hardwareMap.get(DcMotor.class, "intake");
        shootU = hardwareMap.get(DcMotorEx.class, "shoot_u");
        shootD = hardwareMap.get(DcMotorEx.class, "shoot_d");
        transferMotor = hardwareMap.get(DcMotorEx.class, "transfer_motor");
        sBlock = hardwareMap.get(Servo.class, "s_block");

        Servo sHood = hardwareMap.get(Servo.class, "s_hood");

        imuClean = hardwareMap.get(IMU.class, "imu");
        imuClean.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.FORWARD,
                        RevHubOrientationOnRobot.UsbFacingDirection.UP)));

        telemetry.addData("Clean IMU",  Math.toDegrees(imuClean.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS)));
        telemetry.addData("Drive IMU",  Math.toDegrees(drive.getRawExternalHeading()));
        telemetry.update();

        setupMotors();
        waitForStart();

        Pose2d startPose = drive.getPoseEstimate();
        resetPos(new Pose2d(startPose.getX(), startPose.getY(), Math.toRadians(90)));

        while (opModeIsActive() && !isStopRequested()) {
            drive.update();
            Pose2d currentPose = drive.getPoseEstimate();

            sHood.setPosition(hoodOpen);

            boolean tagVisible = checkLimelightVisibility();
            handleGamepadInputs(currentPose);

            if (limelightAlign) {
                handleLimelightAlignment(currentPose, tagVisible);
            } else {
                driveManual(currentPose);
            }

            handleIntake();
            handleShooter();
            sendTelemetry(currentPose, tagVisible);
        }

        if (limelight != null) {
            limelight.stop();
        }
    }

    private void setupMotors() {
        shootU.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shootD.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        transferMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        updatePidCoefficients();

        try {
            limelight = hardwareMap.get(Limelight3A.class, "limelight");
            if (limelight != null) {
                limelight.pipelineSwitch(0);
                limelight.start();
            }
        } catch (Exception e) {
            limelight = null;
        }
    }

    private boolean checkLimelightVisibility() {
        if (limelight != null) {
            LLResult result = limelight.getLatestResult();
            return result != null && result.isValid();
        }
        return false;
    }
    private void handleGamepadInputs(Pose2d currentPose) {
        if (gamepad1.back && !lastGamepad1back) {
            resetPos(new Pose2d(currentPose.getX(), currentPose.getY(), Math.toRadians(90)));
        }
        lastGamepad1back = gamepad1.back;

        if (gamepad1.y && !lastGamepad1Y) {
            limelightAlign = true;
            resetIntegrals();
        }
        lastGamepad1Y = gamepad1.y;

        if (Math.abs(gamepad1.left_stick_y) > 0.15 ||
                Math.abs(gamepad1.left_stick_x) > 0.15 ||
                Math.abs(gamepad1.right_stick_x) > 0.15) {
            limelightAlign = false;
        }
    }

    private void handleLimelightAlignment(Pose2d currentPose, boolean tagVisible) {
        if (!tagVisible) {
            limelightAlign = false;
            drive.setWeightedDrivePower(new Pose2d(0, 0, 0));
        } else {
            LLResult result = limelight.getLatestResult();
            if (result != null && result.isValid()) {
                updateBotPose(result);
                currentPose = drive.getPoseEstimate();
            }

            Pose2d poseVelocity = drive.getPoseVelocity();
            if (poseVelocity == null) {
                poseVelocity = new Pose2d();
            }
            executePid(currentPose, poseVelocity, targetPoseBlue);
        }
    }

    private void updateBotPose(LLResult result) {
        Pose3D botPose = result.getBotpose();
        if (botPose != null && botPose.getPosition() != null) {
            double x = botPose.getPosition().x * M_TO_IN;
            double y = botPose.getPosition().y * M_TO_IN;
            double yaw = Math.toRadians(botPose.getOrientation().getYaw());
            drive.setPoseEstimate(new Pose2d(x, y, yaw));
        }
    }

    private void resetIntegrals() {
        xIntegral = 0;
        yIntegral = 0;
    }

    private void updatePidCoefficients() {
        shootU.setVelocityPIDFCoefficients(p, i, d, f);
        shootD.setVelocityPIDFCoefficients(p, i, d, f);
    }

    private void executePid(Pose2d currentPose, Pose2d vel, Pose2d target) {
        double xErr = target.getX() - currentPose.getX();
        double yErr = target.getY() - currentPose.getY();
        double hErr = Angle.normDelta(target.getHeading() - currentPose.getHeading());

        telemetry.addData("xError", xErr);
        telemetry.addData("yError", yErr);
        telemetry.addData("hError", Math.toDegrees(hErr));

        double distance = Math.hypot(xErr, yErr);

        if (distance < 0.3 && Math.abs(hErr) < Math.toRadians(15)) {
            drive.setWeightedDrivePower(new Pose2d(0, 0, 0));
            limelightAlign = false;
            resetIntegrals();
            return;
        }


        xIntegral = (Math.abs(xErr) < 5) ? Math.max(-10, Math.min(10, xIntegral + xErr * 0.02)) : 0;
        yIntegral = (Math.abs(yErr) < 5) ? Math.max(-10, Math.min(10, yIntegral + yErr * 0.02)) : 0;

        double xCmd = xErr * holdKp + xIntegral * holdKi - vel.getX() * (holdKd * 0.5);
        double yCmd = yErr * holdKp + yIntegral * holdKi - vel.getY() * (holdKd * 0.5);

        double maxSpeed = Math.min(0.8, distance * 0.15 + 0.2);

        double heading = currentPose.getHeading();
        double rotX = Math.max(-maxSpeed, Math.min(maxSpeed, xCmd * Math.cos(-heading) - yCmd * Math.sin(-heading)));
        double rotY = Math.max(-maxSpeed, Math.min(maxSpeed, xCmd * Math.sin(-heading) + yCmd * Math.cos(-heading)));

        double rotPower = Math.max(-0.5, Math.min(0.5, hErr * holdKh));
        drive.setWeightedDrivePower(new Pose2d(rotX, rotY, rotPower));
    }


    /*
    private void driveManual(Pose2d pose) {
        double inputY = -gamepad1.left_stick_y * drivePower;
        double inputX = gamepad1.left_stick_x * drivePower;
        double rx = -gamepad1.right_stick_x * rotationPower;

        double rotX = inputX * Math.cos(-pose.getHeading()) - inputY * Math.sin(-pose.getHeading());
        double rotY = inputX * Math.sin(-pose.getHeading()) + inputY * Math.cos(-pose.getHeading());

        drive.setWeightedDrivePower(new Pose2d(rotX, rotY, rx));
    }

     */


    private void driveManual(Pose2d pose) {
        double inputY = -gamepad1.left_stick_y * drivePower; // קדימה/אחורה  gamepad1.left_stick_y
        double inputX = -gamepad1.left_stick_x * drivePower;  // gamepad1.left_stick_x מינה/שמאלה //
        double rx = -gamepad1.right_stick_x * rotationPower; // סיבוב

        drive.setWeightedDrivePower(new Pose2d(inputY, inputX, rx));
    }

    private void resetPos(Pose2d currentPos){
        drive.setPoseEstimate(currentPos);
    }

    private void handleIntake() {
        if (currentShootState == ShootState.IDLE) {
            if (gamepad1.left_trigger > 0.1) {
                sBlock.setPosition(bClose);
                intakeMotor.setPower(0.8);
                transferMotor.setPower(0.8);
            } else if (gamepad1.right_trigger > 0.1) {
                intakeMotor.setPower(-0.8);
                transferMotor.setPower(-0.8);
            } else {
                intakeMotor.setPower(0);
                transferMotor.setPower(0);
            }
        }
    }

    private void handleShooter() {
        if (gamepad1.b && !lastGamepad1B) {
            readyToShoot = !readyToShoot;
            if (readyToShoot) {
                updatePidCoefficients();
            }
        }
        lastGamepad1B = gamepad1.b;

        double targetVel = (shootTargetRpm * TICKS_PER_REV) / 60.0;
        shootU.setVelocity(readyToShoot ? -targetVel : 0);
        shootD.setVelocity(readyToShoot ? targetVel : 0);

        double rpmU = (Math.abs(shootU.getVelocity()) * 60.0) / TICKS_PER_REV;
        double rpmD = (Math.abs(shootD.getVelocity()) * 60.0) / TICKS_PER_REV;

        telemetry.addData("rpmTarget", shootTargetRpm);
        telemetry.addData("rpmU", rpmU);
        telemetry.addData("rpmD", rpmD);

        boolean shooterReady = readyToShoot &&
                (Math.abs(shootTargetRpm - rpmU) < RPM_TOLERANCE) &&
                (Math.abs(shootTargetRpm - rpmD) < RPM_TOLERANCE);

        executeShooterStateMachine(shooterReady);
    }

    private void executeShooterStateMachine(boolean shooterReady) {
        switch (currentShootState) {
            case IDLE:
                sBlock.setPosition(bClose); // start in close pos
                if (gamepad1.dpad_up && shooterReady) { // d pad touched
                    shootTimer.reset();
                    sBlock.setPosition(bOpen); // open the block servo
                    currentShootState = ShootState.OPEN_BLOCK; // change state
                }
                break;

            case OPEN_BLOCK:
                if (shootTimer.milliseconds() > 400) { // 400 mili working
                    transferMotor.setPower(- 0.8);
                    if (shootTimer.milliseconds() >= 500) {
                        shootTimer.reset();
                        currentShootState = ShootState.RUN_TRANSFER;
                    }
                    intakeMotor.setPower(-0.8); // work in all off case
                }
                break;

            case RUN_TRANSFER:
                if (shootTimer.milliseconds() > 1000) {
                    intakeMotor.setPower(0);
                    transferMotor.setPower(0);
                    sBlock.setPosition(bClose);
                    currentShootState = ShootState.IDLE;
                }
                break;
        }
    }

    private void sendTelemetry(Pose2d pose, boolean tagVisible) {
        double cleanImu = imuClean.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        double driveImu = drive.getRawExternalHeading();

        telemetry.addLine("=== IMU DEBUG ===");
        telemetry.addData("Clean IMU",  Math.toDegrees(cleanImu));
        telemetry.addData("Drive IMU",  Math.toDegrees(driveImu));

        telemetry.addLine("");
        telemetry.addData("Tag Visible", tagVisible ? "YES" : "NO");

        if (limelightAlign) {
            telemetry.addData("X Error", "%.1f", targetPoseBlue.getX() - pose.getX());
            telemetry.addData("Y Error", "%.1f", targetPoseBlue.getY() - pose.getY());
            telemetry.addData("H Error",
                    Math.toDegrees(Angle.normDelta(targetPoseBlue.getHeading() - pose.getHeading())));
        }
        telemetry.update();
    }
}
