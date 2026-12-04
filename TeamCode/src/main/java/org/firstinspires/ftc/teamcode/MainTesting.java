package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Utility.HardwareMapsies;
import org.firstinspires.ftc.teamcode.Utility.PIDController;
import org.firstinspires.ftc.teamcode.Utility.PIDFController;

import java.util.List;

@TeleOp(name="Main Testing", group="Testing")
public class MainTesting extends OpMode {

    // Hardware Map
    HardwareMapsies robot = new HardwareMapsies();

    // FTC Dashboard
    FtcDashboard dashboard;
    Telemetry dashboardTelemetry;

    // Bulk Reads
    List<LynxModule> allHubs;

    PIDController rotationPID = new PIDController(1.3, 0, 0.05);


    @Override
    public void init() {

        robot.init(hardwareMap);
        robot.initIMU();

        dashboard = FtcDashboard.getInstance();
        dashboardTelemetry = dashboard.getTelemetry();

        configurePinpoint();

        allHubs = hardwareMap.getAll(LynxModule.class); // See GM0 for information on bulk reads: https://gm0.org/en/latest/docs/software/tutorials/bulk-reads.html
        for(LynxModule hub : allHubs){
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO); // NEVER EVER EVER CALL getPosition ON A MOTOR MORE THAN ONCE
        }
    }


    @Override
    public void loop() {

        robot.pinpoint.update();

        double stickY = -gamepad1.left_stick_y;
        double stickX = gamepad1.left_stick_x;

        double rstickY = -gamepad1.right_stick_y;
        double rstickX = gamepad1.right_stick_x;


        dashboardTelemetry.addData("CIRCLE", Math.sqrt(stickX * stickX + stickY * stickY));

        dashboardTelemetry.addData("Stick Y", stickY);
        dashboardTelemetry.addData("Stick X", stickX);

        double rotStickX = Math.cos(-Math.PI / 2) * rstickX  - Math.sin(-Math.PI / 2) * rstickY;
        double rotStickY = Math.cos(-Math.PI / 2) * rstickY + Math.sin(-Math.PI / 2) * rstickX;

        dashboardTelemetry.addData("Stick Y, rot", rotStickY);
        dashboardTelemetry.addData("Stick X, rot", rotStickX);

        dashboardTelemetry.addData("Angle, Raw", Math.toDegrees(Math.atan2(stickY, stickX)));
        double target = Math.toDegrees(Math.atan2(rotStickY, rotStickX));
        dashboardTelemetry.addData("Angle, Rotated", target);

        double heading = robot.pinpoint.getHeading(AngleUnit.RADIANS);
        dashboardTelemetry.addData("Heading", heading);



        if(Math.sqrt(rstickX * rstickX + rstickY * rstickY) >= 1){
            rotationPID.setTarget(Math.toRadians(target));
        }

        double lx = -stickX * Math.cos(heading) - stickY * Math.sin(heading);
        double ly = stickY * Math.cos(heading) - stickX * Math.sin(heading);

        double pidPower = rotationPID.rotationCalculate(heading);

        robot.FL.setPower(ly - lx - pidPower);
        robot.FR.setPower(ly + lx + pidPower);
        robot.BL.setPower(ly + lx - pidPower);
        robot.BR.setPower(ly - lx + pidPower);
//        robot.FL.setPower(-pidPower);
//        robot.FR.setPower(pidPower);
//        robot.BL.setPower(-pidPower);
//        robot.BR.setPower(pidPower);

        dashboardTelemetry.update();
    }

    public void configurePinpoint(){ // TODO: Determine the quality difference between pinpoint and built in IMU to save latency
        robot.pinpoint.setOffsets(0, 6, DistanceUnit.INCH); // TODO: Change these to the actual ones?
        robot.pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        robot.pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        robot.pinpoint.resetPosAndIMU();
    }
}
