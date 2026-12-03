package org.firstinspires.ftc.team25313.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.team25313.Constants;
import org.firstinspires.ftc.team25313.subsystems.Drivetrain;

/**
 * Main TeleOp điều khiển Robot-Centric trực tiếp cho 4 bánh Mecanum.
 */
@TeleOp(name = "Main TeleOp", group = "TeleOp")
public class MainTeleOp extends LinearOpMode {
    Drivetrain drivetrain;

    @Override
    public void runOpMode() throws InterruptedException {
        drivetrain = new Drivetrain(hardwareMap);

        telemetry.addData("Status", "Main TeleOp (Robot-Centric) Initialized");
        telemetry.update();

        waitForStart();
        // hold nút R1 để chạy chậm
        while (opModeIsActive() && !isStopRequested()) {
            double speedMultiplier = gamepad1.right_bumper ? Constants.SLOW_MODE_MULTIPLIER : Constants.DEFAULT_SPEED_MULTIPLIER;


            double y = -gamepad1.left_stick_y * speedMultiplier; // Tiến / Lùi
            double x = gamepad1.left_stick_x * speedMultiplier;   // Strafe sang phải / trái
            double rx = -gamepad1.right_stick_x * speedMultiplier; // Quay trái / phải

            drivetrain.drive(y, x, rx, true);

            telemetry.addData("Drive Mode", "Robot-Centric");
            telemetry.addData("Speed Multiplier", "%.0f%%", speedMultiplier * 100);
            telemetry.update();
        }
    }
}
