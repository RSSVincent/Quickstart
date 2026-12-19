package org.firstinspires.ftc.teamcode.AutonomousOpMode;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow ;

import org.firstinspires.ftc.teamcode.PositStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;


/**
 * WELCOME TO THE AUTONOMOUS EXERCISE!! o(╹ڡ╹ )
 * Much of this code is written for you! The parts that need completion are underlined in yellow. Dotted lines are optional.
 * Please reach out if there's any questions.
 * @Author m-miha on GitHub.
 * @Email mjm2442@colubmia.edu
 */


// Path methods

@Autonomous (name = "The Green, Mean, Fighting Machine")
public class AutoCodeStrat1 extends OpMode {
    private Follower follower;
    private DcMotor flywheel;
    private DcMotor transfer;
    private DcMotor intake;
    /**
     * This poseFactory object specifies that our poses will use degrees instead of radians.
     */
    private final PoseFactory poseFactory = PoseFactory.degrees();
    public static final double i_power = 0.666666666666666666667;
    public static final double t_power = 0.666666666666666666667;
    public static final double f_power = -1.0;

    public static final double waitS = 2500;
    public static final double waitL = 5000;

    public Command shoot1(){
        return sequential(
                instant(() -> flywheel.setPower(f_power)),

                waitUntil(() -> System.currentTimeMillis() >= shootStart + 1000),

                instant(() -> transfer.setPower(t_power)),

                waitUntil(() -> System.currentTimeMillis() >= shootStart + waitS),

                instant(() -> {
                    transfer.setPower(0);
                    flywheel.setPower(0);
                })
        );
    }

    private long shootStart;

    public Command collectPollen(){
        return sequential(
                instant(() -> {
                    intake.setPower(i_power);
                    transfer.setPower(t_power);
                }),

                waitUntil(() -> System.currentTimeMillis() >= cStart + waitL

                ),

                instant(()-> {
                    intake.setPower(0);
                    transfer.setPower(0);
                })

        );
    }

    private long cStart;


    /**
     * Construct the following method to return a command for our autonomous routine. Commands string together path following with other arbitrary code you'd want executed in the middle of your
     * paths. In this case, we want to drive to our score pose, set the flywheel power to 1, wait 500ms, turn the flywheel off (power 0), then drive to our
     * park position.
     * <p>
     * See Ivy's Utility Commands: https://pedropathing.com/docs/ivy/utilities-and-decorators
     */

  // Primative AutoShot routine
    /* private Command autoShot() {
        return sequential(
                follow(follower, Paths.path1()),
                instant(() -> flywheel.setPower(1)),
                waitUntil(() -> flywheel.getCurrentPosition() > 1000),
                instant(() -> flywheel.setPower(0)),
                follow(follower, Paths.path5())
        );
    } */

    private Command autoBot(){
        return sequential(
                follow(follower, Paths.path1()),

                instant(() -> {
                    shootStart = System.currentTimeMillis();

                }),
                shoot1(),

                instant(() -> {
                    cStart = System.currentTimeMillis();
                }),


                follow(follower, Paths.path2()),
                collectPollen(),
                follow(follower, Paths.path3()),
                follow(follower, Paths.path4()),
                instant(() -> {
                    shootStart = System.currentTimeMillis();
                }),
                shoot1(),
                follow(follower, Paths.path5()),
                instant(() -> {
                    intake.setPower(0);
                    transfer.setPower(0);
                    flywheel.setPower(0);
                })


        );
    }

    @Override
    public void init() {
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        /**
         * Instantiate the flywheel object with configuration name "flywheel"
         */
        Scheduler.reset();
        flywheel = hardwareMap.get(DcMotor.class, "flywheel");
        intake = hardwareMap.get(DcMotor.class, "transfer");
        transfer = hardwareMap.get(DcMotor.class, "transfer");

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        intake.setPower(0);
        transfer.setPower(0);
        flywheel.setPower(0);

        follower.setPose(Paths.start);
        follower.update();
    }

    @Override
    public void start() {
        /**
         * Use the "schedule()" method to prepare our autonomous command.
         */
        schedule(autoBot());
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.update();
    }


    @Override
    public void stop() {
        PositStorage.autonomousEndPose = follower.pose();
        PositStorage.autonomousIsRed = true;   // this auto is for the RED alliance
        PositStorage.hasAutonomousAlliance = true;
        // (ASSUMED RED: this auto starts on the low-x side like the red autos. Change to false if it is for BLUE.)
        //saves your position in that file
        intake.setPower(0);
        transfer.setPower(0);
        flywheel.setPower(0);
        Scheduler.reset();
    }

}

