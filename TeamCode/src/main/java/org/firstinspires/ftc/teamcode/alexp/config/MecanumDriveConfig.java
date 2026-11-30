package org.firstinspires.ftc.teamcode.alexp.config;

//import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

//@Config
@Deprecated
public class MecanumDriveConfig {

    // Non-Tunable constants
    public final static DcMotorSimple.Direction FRONT_LEFT_DRIVE_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public final static DcMotorSimple.Direction BACK_LEFT_DRIVE_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public final static DcMotorSimple.Direction FRONT_RIGHT_DRIVE_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public final static DcMotorSimple.Direction BACK_RIGHT_DRIVE_DIRECTION = DcMotorSimple.Direction.FORWARD;

    public final static DcMotor.ZeroPowerBehavior MOTOR_ZERO_POWER_BEHAVIOR = DcMotor.ZeroPowerBehavior.BRAKE;
    public final static RevHubOrientationOnRobot.LogoFacingDirection CONTROL_HUB_LOGO_DIRECTION =
            RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD;
    public final static RevHubOrientationOnRobot.UsbFacingDirection CONTROL_HUB_USB_PORT_DIRECTION =
            RevHubOrientationOnRobot.UsbFacingDirection.LEFT;
}