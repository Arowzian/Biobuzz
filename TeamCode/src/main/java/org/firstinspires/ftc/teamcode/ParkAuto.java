package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.acmerobotics.dashboard.FtcDashboard;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Utility.HardwareMapsies;
import org.firstinspires.ftc.teamcode.Utility.PIDFController;
import org.firstinspires.ftc.teamcode.PedroPathing.Constants;

@Autonomous(name="Park Auto", group="Auto")
public class ParkAuto extends OpMode {

    // PedroPathing follower
    private Follower follower;

    // PedroPathing object for creating poses
    private final PoseFactory poseFactory = PoseFactory.degrees();

    /////////////////
    /// POSITIONS ///
    /////////////////
    private final Pose startPose = poseFactory.of(0, 0, 90);
    private final Pose parkPose = poseFactory.of(4, 2, 90);

    ///////////////////////////////////////
    /// MISCELLANEOUS CONTROL VARIABLES ///
    ///////////////////////////////////////
    boolean timeStart = false;
    private VoltageSensor voltageSensor;

    /////////////
    /// PATHS ///
    /////////////
    private Path shootingPose(){
        return line(startPose, parkPose).linear(startPose, parkPose);
    }

    private Command autoRoutine(){
        return sequential(
                follow(follower, shootingPose())
        );
    }


    /// ROBOT
    HardwareMapsies robot = new HardwareMapsies();

    /// Feedforward value
    double fValue = 0.9;
    ///  PIDF
    PIDFController launchingPIDF = new PIDFController(0,0,0, fValue);
    /// Stores previous velocities
    double[] prevVelocity = new double[30];
    /// FTC Dashboard
//    FtcDashboard dashboard;
//    Telemetry dashboardTelemetry;

    @Override
    public void init() {
        Scheduler.reset(); // IVY scheduler

        // FTC Dashboard
//        dashboard = FtcDashboard.getInstance();
//        dashboardTelemetry = dashboard.getTelemetry();

        // Pedropathing Follower
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();

        // Initialize the hardware map
        robot.init(hardwareMap);

        // Reset all powers/servo positions

        // Time start for certain
        timeStart = false;

        // Fetch the voltageSensor
        voltageSensor = hardwareMap.get(VoltageSensor.class, "Control Hub");
    }
    double voltage; // Stored voltage

    @Override
    public void start() {
        voltage = voltageSensor.getVoltage(); // Store initial voltage value
        // TODO: tune this PIDF loop!
        launchingPIDF.setFeedforward(2 - voltage / 12.8); // Simple equation to properly adjust feedforward value to taste
        schedule(autoRoutine()); // Schedule the full routine
    }

    @Override
    public void loop() {

        // Pedropathing and Ivy
        follower.update();
        Scheduler.execute();

        // Set all powers

        // Dashboard telemetry
//        dashboardTelemetry.addData("X", follower.pose().x());
//        dashboardTelemetry.addData("Y", follower.pose().y());
//        dashboardTelemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
//        dashboardTelemetry.addData("State", follower.mode());
//        dashboardTelemetry.addData("", follower.closestPose());
//        dashboardTelemetry.addData("Completion", follower.completion());
//        dashboardTelemetry.addData("voltage", voltage);
//
//        dashboardTelemetry.addData("state", Scheduler.isScheduled(shootingRoutine));

//        dashboardTelemetry.update();

    }

}
