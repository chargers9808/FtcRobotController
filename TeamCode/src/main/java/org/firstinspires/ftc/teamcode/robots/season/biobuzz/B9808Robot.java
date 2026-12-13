package org.firstinspires.ftc.teamcode.robots.season.biobuzz;

import static org.firstinspires.ftc.teamcode.robots.season.biobuzz.B9808Constants.*;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.pedropathing.math.Vector;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import static org.firstinspires.ftc.teamcode.robots.base.StaticData.allianceColor;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.hardware.controllers.motor.VelocityPIDFMotorController;
import org.firstinspires.ftc.teamcode.hardware.controllers.servo.ServoTimerController;
import org.firstinspires.ftc.teamcode.hardware.drivetrain.pedroPathing.B9808Constants;
import org.firstinspires.ftc.teamcode.robots.base.RobotBase;
import org.firstinspires.ftc.teamcode.robots.base.opmodes.OpModeBase;
import org.firstinspires.ftc.teamcode.util.TimerEx;
import org.firstinspires.ftc.teamcode.util.math.RollingAverage;

@Configurable
public class B9808Robot extends RobotBase {

    private DcMotorEx intake;
    private boolean intakeOn = false;
    private boolean reverseIntake = false;

    private ServoTimerController armServoController;

    private boolean isFiring = false;
    private boolean autoAim = false;

    private DcMotorEx feed;
    private boolean feedOn = false;
    private final TimerEx feedCooldownTimer = new TimerEx( FEED_COOLDOWN_MS );
    private final TimerEx feedRunTimer = new TimerEx( FEED_RUN_TIME_MS );

    private VelocityPIDFMotorController flywheelController;
    private DcMotorEx flywheelMotor;
    private boolean flywheelOn = false;
    private boolean flywheelReady = false;

    private double flywheelMotorTargetPower = .60;
    private static double flywheelTargetVelocity = 1112; //1040;

    private RollingAverage velocitySmoothing = new RollingAverage(7);

    @Override
    public void init(HardwareMap hardwareMap, Pose startPose, OpModeBase.AllianceColor allianceColor) {
        super.init(hardwareMap, startPose, allianceColor);
    }

    @Override
    public void initHardware(HardwareMap hardwareMap) {
        intake = hardwareMap.get(DcMotorEx.class, INTAKE_MOTOR_DEVICE_NAME);
        intake.setDirection(INTAKE_DIRECTION);
        intake.setCurrentAlert(INTAKE_CURRENT_THRESHOLD_AMPS, CurrentUnit.AMPS);

        feed = hardwareMap.get(DcMotorEx.class, FEED_MOTOR_DEVICE_NAME);
        feed.setDirection(FEED_DIRECTION);
        feed.setCurrentAlert(FEED_CURRENT_THRESHOLD_AMPS, CurrentUnit.AMPS);

        Servo armServo = hardwareMap.get(Servo.class, ARM_DEVICE_NAME);
        armServoController = new ServoTimerController(armServo, ARM_SERVO_UP);

        flywheelMotor = hardwareMap.get(DcMotorEx.class, FLYWHEEL_MOTOR_DEVICE_NAME);
        flywheelMotor.setDirection(FLYWHEEL_MOTOR_DIRECTION);

        if (USE_FLYWHEEL_PID) {
//            flywheelController = new VelocityPIDFMotorController(
//                    flywheelMotor,
//                    "flywheel",
//                    FLYWHEEL_PIDF_COEFFICIENTS,
//                    HardwareInfo.GOBILDA_5203_YELLOW_JACKET_MOTOR_6000_RPM.ENCODER_RESOLUTION_PPR,
//                    FLYWHEEL_GEAR_RATIO,
//                    FLYWHEEL_MAX_POWER
//            );

            flywheelController.setTargetVelocity(flywheelTargetVelocity);
        } else {
            if( USE_FLYWHEEL_VELOCITY_CONTROL) {
                //flywheelMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                flywheelMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, FLYWHEEL_PIDF_COEFFICIENTS);
            }
            flywheelReady = true;
        }
    }

    @Override
    public void startConfiguration() {

    }

    public void changeFeedRuntime(long delta) {
        this.feedRunTimer.changeThreshold( delta );
    }

    public void changeFeedCooldown(long delta) {
        this.feedCooldownTimer.changeThreshold(delta);
    }

    @Override
    protected FieldType instantiateFieldType() {
        return FieldType.SQUARE_INVERTED_ALLIANCE;
    }

    @Override
    public Follower instantiateFollower(HardwareMap hardwareMap) {
        return B9808Constants.createFollower(hardwareMap);
    }

    private double launchTargetHeading() {
        return this.getLaunchHeading( pose() );
    }

    public double getLaunchHeading( Pose p ) {
        return this.getLaunchHeading(p.getX(), p.getY());
    }

    public double getLaunchHeading(double x, double y) {
        double centerLine = allianceColor == OpModeBase.AllianceColor.RED ? -14 : 14;
        double yOffset = y - centerLine;
        double targetHeading = TARGET_ANGLE_BY_Y.interpolate(Math.abs(yOffset));
        if( y < centerLine ) {
            targetHeading *= -1;
        }
       if( x < 0 ) {
           targetHeading = 180 - targetHeading;
       }
        return targetHeading;
    }

    public Pose getShootingPose( double x, double y ) {
        return new Pose( x, y, this.getLaunchHeading(x,y));
    }

    public void armUp() {
        armServoController.setPosition(ARM_SERVO_UP, ARM_SERVO_TIME_MS, ARM_SERVO_UP);
    }

    public void armDown() {
        armServoController.setPosition(ARM_SERVO_DOWN, ARM_SERVO_TIME_MS, ARM_SERVO_UP);
    }

    public void aimRobot(boolean force) {
        if( this.autoAim || force ) {
            double targetHeading = launchTargetHeading();
            if (Math.abs(targetHeading - pose().getHeading()) > SHOOTING_HEADING_THRESHOLD) {
                this.follower.turnToDegrees(targetHeading);
            }
        }
    }

    public void toggleSubsystems(boolean status) {
        this.flywheelOn = status;
        this.intakeOn = status;
        setFeed(status);
    }

    public void toggleIntake() {
        this.intakeOn = !this.intakeOn;
    }

    public void setReverseIntake(boolean reverse) {
        this.reverseIntake = reverse;
    }

    public void setFeed(boolean on) {
        this.feedOn = on;
    }

    public void toggleFlywheel() {
        this.flywheelOn = !this.flywheelOn;
    }

    public void changeFlywheelTarget(double delta) {
        if( USE_FLYWHEEL_PID ) {
            this.flywheelController.setTargetVelocity(this.flywheelController.getTargetVelocity() + delta);
        } else {
            if( USE_FLYWHEEL_VELOCITY_CONTROL ) {
                this.flywheelTargetVelocity += (delta < 0 ? -10 : 10);
            } else {
                this.flywheelMotorTargetPower += delta;
            }
        }
    }

    public void humanReset() {
        this.follower.setPose( HUMAN_RESET_POSE );
    }

    public void subsystemReset(boolean state) {
        this.intakeOn = state;
        this.flywheelOn = state;
    }

    public boolean isReadyToShoot() {
        return !this.isFiring && ( !USE_FEED_COOLDOWN || this.feedCooldownTimer.expired() );
    }

    public boolean isFlywheelReady() {
        if( USE_FLYWHEEL_PID ) {
            return flywheelReady;
        } else {
            return Math.abs(flywheelMotor.getVelocity() - flywheelTargetVelocity) <= FLYWHEEL_VELOCITY_MARGIN_RPM;
        }
    }

    public void fire() {
        if (this.isReadyToShoot()) {
            this.setFeed(true);
            this.feedRunTimer.resetTimer();
            this.isFiring = true;
        }
    }

    private void updateTelemetry(TelemetryManager telemetry) {
        if( USE_FLYWHEEL_PID) {
            this.flywheelController.updateTelemetry(telemetry);
        } else {
            telemetry.addData("Flywheel Velocity (RPM)", flywheelMotor.getVelocity());
            telemetry.addData("Flywheel Power (%)", flywheelMotor.getPower());
        }

        telemetry.addData("Shooting Heading", this.launchTargetHeading());
        telemetry.addData("AutoAim", this.autoAim);
        telemetry.addData("Arm", this.armServoController.getServo().getPosition());
    }

    @Override
    public void update(long deltaTimeMs, TelemetryManager telemetry) {
        Vector velocity = follower.getVelocity();
        double velocityMagnitude = follower.getVelocity().getMagnitude();
        double angularVelocity = follower.getAngularVelocity();

        velocitySmoothing.update(velocityMagnitude);
        velocity = velocity.times(velocityMagnitude / velocitySmoothing.getAverage());

        if( USE_FLYWHEEL_PID ) {
            double flywheelError = flywheelController.getError();
            flywheelReady = Math.abs(flywheelError) <= FLYWHEEL_VELOCITY_MARGIN_RPM && flywheelOn;
        } else {
            flywheelMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, FLYWHEEL_PIDF_COEFFICIENTS);
        }

        double intakePower = 0.0;
        if (this.intakeOn && !intake.isOverCurrent()) {
            intakePower = reverseIntake ? INTAKE_REVERSE_POWER : INTAKE_POWER;
        }
        intake.setPower(intakePower);

        double feedPower = 0.0;
        if( this.feedOn &&
                !this.feedRunTimer.expired() &&
                (!USE_FEED_COOLDOWN || this.feedCooldownTimer.expired()) &&
                !this.feed.isOverCurrent()
        ) {
            feedPower = reverseIntake ? FEED_REVERSE_POWER : FEED_POWER;
        }

        // Reset the cooldown timer when turning off the motor
        if( feedPower == 0 && feed.getPower() != 0) {
            this.isFiring = false;
            this.feedCooldownTimer.resetTimer();
        }

        feed.setPower(feedPower);

        if( ! USE_FLYWHEEL_PID ) {
            if( reverseIntake ) {
                flywheelMotor.setPower( -1.0 );
            } else {
                if (USE_FLYWHEEL_VELOCITY_CONTROL) {
                    flywheelMotor.setVelocity(flywheelOn ? flywheelTargetVelocity : 0);
                } else {
                    flywheelMotor.setPower(flywheelOn ? flywheelMotorTargetPower : 0);
                }
            }
        }

        super.update(deltaTimeMs, telemetry);

        if( USE_FLYWHEEL_PID ) {
            flywheelController.setMotorEngaged(flywheelOn);

            flywheelController.update();
        }

        updateTelemetry(telemetry);
    }
}
