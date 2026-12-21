package org.firstinspires.ftc.teamcode.controls;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.subsystems.Drive;

public class DriverControls {
    private final Gamepad gamepad;

    public DriverControls(Gamepad gamepad) {
        this.gamepad = gamepad;
    }

    public void update(Drive drive) {
        if (gamepad.y) {drive.setMode(Drive.Mode.AIM);} else {drive.setMode(Drive.Mode.FREE);}
        if (gamepad.bWasPressed()) drive.toggleMode(Drive.Mode.HOLD);
        if (gamepad.backWasPressed()) drive.resetForward();

        drive.driveFieldCentric(-gamepad.left_stick_y, -gamepad.left_stick_x, -gamepad.right_stick_x);
    }
}
