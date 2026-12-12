package org.firstinspires.ftc.teamcode.alexp;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.alexp.subsystems.Intake;
import org.firstinspires.ftc.teamcode.alexp.subsystems.Outtake;
import org.firstinspires.ftc.teamcode.alexp.subsystems.Transfer;

/**
 * Intake + transfer + shooter TeleOp (no driving), all on gamepad1.
 *
 *   Left bumper   intake collect (press to toggle)
 *   Right bumper  intake reverse / drop (press to toggle)
 *   X             transfer motor on/off (press to toggle)
 *   A             shooter on/off (press to toggle)
 *   D-pad up/down shooter speed +/- 0.05
 *
 * Same intake/shooter buttons as PedroPathingTeleOp and TrackingTeleOp.
 */
@TeleOp(name = "ConceptTransfer", group = "TECH IT")
public class ConceptTransfer extends OpMode {
    private Intake intake;
    private Transfer transfer;
    private Outtake outtake;

    @Override
    public void init() {
        intake = new Intake();
        transfer = new Transfer();
        outtake = new Outtake();

        intake.init(hardwareMap, telemetry);
        transfer.init(hardwareMap, telemetry);
        outtake.init(hardwareMap, telemetry);

        telemetry.addLine("LB/RB: intake   X: transfer   A: shooter   D-pad: shooter speed");
        telemetry.update();
    }

    @Override
    public void loop() {
        // Intake: LB collects, RB drops (toggles)
        intake.drive(gamepad1.left_bumper, gamepad1.right_bumper);

        // Transfer: X toggles on/off (once per press, holding does not flicker)
        transfer.drive(gamepad1.x, false);

        // Shooter: A toggles, D-pad adjusts speed
        outtake.drive(gamepad1.aWasPressed(), gamepad1.dpad_up, gamepad1.dpad_down);

        telemetry.addData("Intake", intake.intakeState);
        transfer.logTelemetry();
        telemetry.addData("Shooter", outtake.outtakeState);
        telemetry.addData("Shooter speed", "%.2f", outtake.get_speed());
        telemetry.update();
    }

    @Override
    public void stop() {
        intake.stop();
        transfer.stop();
        outtake.stop();
    }
}
