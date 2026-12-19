package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.PowerConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Drive;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.PowerMonitor;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Subsystem;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

import java.util.ArrayList;
import java.util.List;

/**
 * The whole robot. Every competition OpMode builds one in init and calls {@link #periodic()}
 * once per loop.
 *
 * <p>The hubs read all motor encoders in one bulk read per loop. An OpMode that builds a Robot
 * and does not call periodic() every loop gets stale encoder values.
 *
 * <p>When the battery sags, {@link PowerMonitor} switches on low-power mode and periodic() scales
 * down TeleOp driving and the intake until it recovers (see PowerConfig).
 */
public final class Robot {
    public final Follower follower;
    public final Drive drive;
    public final Intake intake;
    public final Transfer transfer;
    public final Shooter shooter;
    public final PowerMonitor power;

    private final List<LynxModule> hubs;
    private final List<Subsystem> subsystems = new ArrayList<>();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double loopMs;

    public Robot(HardwareMap hardwareMap, Pose startPose) {
        this(hardwareMap, Constants.create(hardwareMap), startPose);
    }

    /** With a given follower, so tests can run without a Pinpoint or drive motors. */
    public Robot(HardwareMap hardwareMap, Follower follower, Pose startPose) {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        this.follower = follower;
        power = new PowerMonitor(hardwareMap);
        // periodic() runs subsystems in this order: drive first, so the pose is fresh.
        drive = register(new Drive(follower, startPose));
        intake = register(new Intake(hardwareMap));
        transfer = register(new Transfer(hardwareMap));
        shooter = register(new Shooter(hardwareMap));
    }

    /** Adds a subsystem, such as BallVision, to periodic(), addTelemetry() and stop(). */
    public <T extends Subsystem> T register(T subsystem) {
        subsystems.add(subsystem);
        return subsystem;
    }

    /** Call once per loop, after telling the subsystems what to do. */
    public void periodic() {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
        power.update();
        boolean lowPower = power.isLowPower();
        drive.setPowerScale(lowPower ? PowerConfig.DRIVE_SCALE_LOW_POWER : 1.0);
        intake.setPowerScale(lowPower ? PowerConfig.INTAKE_SCALE_LOW_POWER : 1.0);
        for (Subsystem subsystem : subsystems) {
            subsystem.periodic();
        }
        loopMs = loopTimer.milliseconds();
        loopTimer.reset();
    }

    public void addTelemetry(Telemetry telemetry) {
        power.addTelemetry(telemetry);
        for (Subsystem subsystem : subsystems) {
            subsystem.addTelemetry(telemetry);
        }
        telemetry.addData("Loop", "%.0f ms", loopMs);
    }

    /** Stops every subsystem. */
    public void stop() {
        for (Subsystem subsystem : subsystems) {
            subsystem.stop();
        }
    }
}
