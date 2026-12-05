package virtual_robot.robots.classes;

import com.qualcomm.hardware.CommonOdometry;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriverInternal;
import com.qualcomm.robotcore.hardware.*;
import com.qualcomm.robotcore.hardware.configuration.MotorType;
import org.dyn4j.geometry.Transform;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import virtual_robot.controller.BotConfig;
import virtual_robot.controller.VirtualField;
import virtual_robot.util.Vel2D;

/**
 * Simulated version of the Raybotics robot (rayboticsrhs-collab/FtcRobotController).
 *
 * It is the stock MecDynamic Bot (the chassis virtual_robot recommends and tunes Pedro for) with:
 *  - the team's hardware names added as aliases for the drive motors and Pinpoint, so the
 *    team's OpModes and Pedro Constants run unmodified;
 *  - the team's mechanism hardware (intake, catapult retract motor, clutch servo, ramp servo,
 *    limit switch), which have no graphics but behave well enough for the code to run.
 *
 * Catapult model: when the clutch servo ("blastOff") is at the RELEASED position the arm springs
 * up (fires). When it is ENGAGED, the retract motor winds the arm down; after
 * CATAPULT_TRAVEL_TICKS of motor travel the arm reaches the bottom. The limit switch is wired
 * normally-closed on the real robot, so isPressed() is TRUE while the arm is up and FALSE once it
 * is down at the bottom, which is how RaybotRatchet/AutoZephyr read it.
 */
@BotConfig(name = "Raybot (Raybotics)", filename = "raybot")
public class RaybotSim extends MecDynamicBot {

    // Values copied from the team's RaybotRatchet.java
    private static final double CLUTCH_ENGAGED_POSITION = 0.05;
    private static final double CLUTCH_RELEASED_POSITION = 0.2;
    // Must be below the team's MAX_FULL_RETRACT_TICKS failsafe (1300) so the switch, not the failsafe, stops it
    private static final double CATAPULT_TRAVEL_TICKS = 1000;

    private final DcMotorControllerImpl mechanismController = new DcMotorControllerImpl();

    private DcMotorExImpl intakeMotor;
    private DcMotorExImpl retractMotor;
    private ServoImpl blastOff;
    private ServoImpl rampServo;
    private TouchSensorImpl limitSwitch;

    private double armTicks = 0;              // 0 = arm up (fired), CATAPULT_TRAVEL_TICKS = loaded
    private double lastRetractPosition = 0;

    public RaybotSim() {
        super();
    }

    @Override
    protected void createHardwareMap() {
        super.createHardwareMap();

        // Team names -> same simulated devices as the stock names
        hardwareMap.setActive(true);
        hardwareMap.put("frontLeftDrive", hardwareMap.get(DcMotorEx.class, "front_left_motor"));
        hardwareMap.put("frontRightDrive", hardwareMap.get(DcMotorEx.class, "front_right_motor"));
        hardwareMap.put("backLeftDrive", hardwareMap.get(DcMotorEx.class, "back_left_motor"));
        hardwareMap.put("backRightDrive", hardwareMap.get(DcMotorEx.class, "back_right_motor"));
        // Swap the stock Pinpoint for one that also moves the simulated robot when the code sets the pose
        GoBildaPinpointDriverInternal stockPinpoint = hardwareMap.get(GoBildaPinpointDriverInternal.class, "pinpoint");
        hardwareMap.remove("pinpoint", stockPinpoint);
        PlacingPinpoint pinpoint = new PlacingPinpoint();
        hardwareMap.put("pinpoint", pinpoint);
        hardwareMap.put("pinPoint", pinpoint);
        hardwareMap.setActive(false);

        // Team mechanisms
        hardwareMap.put("intakeMotor", new DcMotorExImpl(MotorType.Neverest40, mechanismController, 0));
        hardwareMap.put("retractMotor", new DcMotorExImpl(MotorType.Neverest40, mechanismController, 1));
        hardwareMap.put("blastOff", new ServoImpl());
        hardwareMap.put("rampServo", new ServoImpl());
        hardwareMap.put("limitSwitch", new TouchSensorImpl());
    }

    /**
     * Pinpoint that, when the OpMode sets the pose (e.g. follower.setPose(start)), also moves the
     * simulated robot to that spot on the field, so you don't have to click it into place.
     * Pedro uses 0-144 inch field coordinates (origin in a corner, heading 0 = +x);
     * virtual_robot uses inches from field center with heading 0 = facing up the screen.
     */
    private class PlacingPinpoint extends GoBildaPinpointDriverInternal {
        @Override
        public void setPosition(Pose2D pose) {   // deliberately not synchronized: placeAt() takes the bot lock
            placeAt(pose);
            super.setPosition(pose);
        }
    }

    private synchronized void placeAt(Pose2D pedroPose) {
        double xInches = pedroPose.getX(DistanceUnit.INCH) - VirtualField.HALF_FIELD_WIDTH_INCHES;
        double yInches = pedroPose.getY(DistanceUnit.INCH) - VirtualField.HALF_FIELD_WIDTH_INCHES;
        x = xInches * VirtualField.PIXELS_PER_INCH;
        y = yInches * VirtualField.PIXELS_PER_INCH;
        headingRadians = AngleUnit.normalizeRadians(pedroPose.getHeading(AngleUnit.RADIANS) - Math.PI / 2.0);
        constrainToBoundaries();

        if (chassisBody != null) {
            Transform t = new Transform();
            t.rotate(headingRadians);
            t.translate(x / VirtualField.PIXELS_PER_METER, y / VirtualField.PIXELS_PER_METER);
            chassisBody.setTransform(t);
            chassisBody.setLinearVelocity(0, 0);
            chassisBody.setAngularVelocity(0);
            chassisBody.clearAccumulatedForce();
            chassisBody.clearAccumulatedTorque();
        }

        // Tell the shared odometry the robot's true pose moved, so the Pinpoint's next reading is consistent
        CommonOdometry.getInstance().update(
                new Pose2D(DistanceUnit.METER, x / VirtualField.PIXELS_PER_METER, y / VirtualField.PIXELS_PER_METER,
                        AngleUnit.RADIANS, headingRadians),
                new Vel2D(DistanceUnit.METER, 0, 0, UnnormalizedAngleUnit.RADIANS, 0),
                new Vel2D(DistanceUnit.METER, 0, 0, UnnormalizedAngleUnit.RADIANS, 0));

        System.out.printf("RaybotSim: placed robot at Pedro (%.1f, %.1f, %.0f deg)%n",
                pedroPose.getX(DistanceUnit.INCH), pedroPose.getY(DistanceUnit.INCH),
                pedroPose.getHeading(AngleUnit.DEGREES));
    }

    @Override
    public void initialize() {
        super.initialize();
        hardwareMap.setActive(true);
        intakeMotor = (DcMotorExImpl) hardwareMap.get(DcMotorEx.class, "intakeMotor");
        retractMotor = (DcMotorExImpl) hardwareMap.get(DcMotorEx.class, "retractMotor");
        blastOff = (ServoImpl) hardwareMap.get(Servo.class, "blastOff");
        rampServo = (ServoImpl) hardwareMap.get(Servo.class, "rampServo");
        limitSwitch = (TouchSensorImpl) hardwareMap.get(TouchSensor.class, "limitSwitch");
        hardwareMap.setActive(false);
        limitSwitch.update(true); // arm starts up
    }

    @Override
    public synchronized void updateStateAndSensors(double millis) {
        super.updateStateAndSensors(millis);

        intakeMotor.update(millis);
        retractMotor.update(millis);

        double retractPosition = retractMotor.getActualPosition();
        double delta = Math.abs(retractPosition - lastRetractPosition);
        lastRetractPosition = retractPosition;

        double clutch = blastOff.getInternalPosition();
        boolean clutchEngaged = Math.abs(clutch - CLUTCH_ENGAGED_POSITION) < Math.abs(clutch - CLUTCH_RELEASED_POSITION);

        if (!clutchEngaged) {
            armTicks = 0;                                                   // released: arm springs up
        } else {
            armTicks = Math.min(CATAPULT_TRAVEL_TICKS, armTicks + delta);   // engaged: motor winds it down
        }

        // Normally-closed switch: "pressed" until the arm reaches the bottom
        limitSwitch.update(armTicks < CATAPULT_TRAVEL_TICKS);
    }

    @Override
    public void powerDownAndReset() {
        super.powerDownAndReset();
        intakeMotor.stopAndReset();
        retractMotor.stopAndReset();
        armTicks = 0;
        lastRetractPosition = 0;
        limitSwitch.update(true);
    }
}
