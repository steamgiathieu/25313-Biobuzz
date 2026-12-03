package org.firstinspires.ftc.team25313.subsystems;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.team25313.pedro.Constants;

/**
 * Subsystem Drivetrain điều khiển hệ khung bánh Mecanum thông qua Pedro Pathing Follower.
 */

public class Drivetrain {
    private final Follower follower;
    private DcMotorEx leftFront, rightFront, leftBack, rightBack;
    public Drivetrain(HardwareMap hardwareMap) {

        this.follower = Constants.create(hardwareMap);
        leftFront = hardwareMap.get(DcMotorEx.class, org.firstinspires.ftc.team25313.Constants.FRONT_LEFT_MOTOR);
        rightFront = hardwareMap.get(DcMotorEx.class, org.firstinspires.ftc.team25313.Constants.FRONT_RIGHT_MOTOR);
        leftBack = hardwareMap.get(DcMotorEx.class, org.firstinspires.ftc.team25313.Constants.BACK_LEFT_MOTOR);
        rightBack = hardwareMap.get(DcMotorEx.class, org.firstinspires.ftc.team25313.Constants.BACK_RIGHT_MOTOR);


        leftFront.setDirection(DcMotorEx.Direction.REVERSE);
        leftBack.setDirection(DcMotorEx.Direction.REVERSE);
        rightFront.setDirection(DcMotorEx.Direction.FORWARD);
        rightBack.setDirection(DcMotorEx.Direction.FORWARD);

        // Đặt phanh hãm (BRAKE) khi nhả cần điều khiển
        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    /**
     * Khai báo Pose ban đầu của Robot.
     */
    public void setPose(Pose startPose) {
        follower.setPose(startPose);
    }

    /**
     * Lấy vị trí (Pose) hiện tại của Robot trên sân (X, Y, Heading).
     */
    public Pose getPose() {
        return follower.pose();
    }

    /**
     * Cập nhật vòng lặp của Pedro Pathing (Cần gọi liên tục trong khi OpMode active).
     */
    public void update() {
        follower.update();
    }

    /**
     * Bắt đầu chế độ TeleOp (Chuyển sang điều khiển thủ công bằng tay).
     */
    public void startTeleOp() {
        follower.manual(0, 0, 0);
    }

    /**
     * Điều khiển Robot bằng tín hiệu joystick (TeleOp Drive).
     * @param forward Tiến / Lùi (-1.0 -> 1.0)
     * @param strafe Sang trái / Sang phải (-1.0 -> 1.0)
     * @param turn Quay trái / Quay phải (-1.0 -> 1.0)
     * @param robotCentric true cho robot-centric, false cho field-centric
     */
    public void drive(double forward, double strafe, double turn, boolean robotCentric) {
        double denominator = denominator(forward, strafe, turn);
        double frontLeftPower = (forward + strafe + turn) / denominator;
        double backLeftPower = (forward - strafe + turn) / denominator;
        double frontRightPower = (forward - strafe - turn) / denominator;
        double backRightPower = (forward + strafe - turn) / denominator;

        if (robotCentric) {
            follower.manual(forward, strafe, turn);
        } else {
            double heading = follower.pose().heading();
            double rotatedForward = forward * Math.cos(-heading) - strafe * Math.sin(-heading);
            double rotatedStrafe = forward * Math.sin(-heading) + strafe * Math.cos(-heading);
            follower.manual(rotatedForward, rotatedStrafe, turn);
        }

        leftFront.setPower(frontLeftPower);
        leftBack.setPower(backLeftPower);
        rightFront.setPower(frontRightPower);
        rightBack.setPower(backRightPower);

    }

    /**
     * Đặt lại góc Heading hiện tại về góc mong muốn (thường dùng khi reset góc Field-Centric).
     */
    public void resetHeading(double headingRadians) {
        Pose currentPose = follower.pose();
        follower.setPose(new Pose(currentPose.x(), currentPose.y(), headingRadians));
    }

    /**
     * Cho Robot di chuyển theo một đường (Path).
     */
    public void follow(Path path) {
        follower.follow(path);
    }

    /**
     * Giữ vị trí tại Pose chỉ định.
     */
    public void hold(Pose pose) {
        follower.hold(pose);
    }

    /**
     * Kiểm tra xem Robot có đang di chuyển theo Path hay không.
     */
    public boolean isBusy() {
        return follower.isBusy();
    }

    /**
     * Trả về đối tượng Follower trực tiếp nếu cần tùy chỉnh nâng cao.
     */
    public Follower getFollower() {
        return follower;
    }

    public double denominator(double y, double x, double rx) {
        return Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);
    }
}
