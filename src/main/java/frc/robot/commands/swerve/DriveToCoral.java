package frc.robot.commands.swerve;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotContainer;
import frc.robot.subsystems.swerve.Swerve;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

public class DriveToCoral extends Command {
    private final Swerve swerve;
    private final Supplier<Pose2d> notePose;

    // Tunables
    private static final double kP_POS = 2.0; // m/s per meter
    private static final double kP_ANG = 3.0; // rad/s per radian
    private static final double APPROACH_DISTANCE = 0.45; // m away from note (intake to note)
    private static final double POS_TOL = 0.05; // m
    private static final double ANG_TOL = 0.08; // rad (~4.5°)

    // If intake is offset from robot center, specify here (robot-relative, forward is +x)
    private static final Translation2d intakeOffset = new Translation2d(0.3, 0.0);

    public DriveToCoral(RobotContainer robot, Supplier<Pose2d> notePose) {
        this.swerve = robot.getSwerve();
        this.notePose = notePose;
        addRequirements(swerve);
    }

    @Override
    public void initialize() {
        // Nothing needed here
    }

    @Override
    public void execute() {
        Pose2d curPose = swerve.getPose(); // robot pose in field frame
        Translation2d curT = curPose.getTranslation();
        Translation2d noteT = notePose.get().getTranslation();

        // Vector from note to robot
        Translation2d noteToRobot = curT.minus(noteT);
        double distNoteToRobot = noteToRobot.getNorm();

        Translation2d approachDir;
        if (distNoteToRobot < 1e-6) {
            approachDir = new Translation2d(1.0, 0.0);
        } else {
            approachDir = noteToRobot.div(distNoteToRobot);
        }

        // Desired intake position = note + approachDir * distance
        Translation2d desiredIntakePos = noteT.plus(approachDir.times(APPROACH_DISTANCE));

        // Desired yaw: intake faces the note
        // Desired yaw: back faces the note
        double angleToNote = Math.atan2(noteT.getY() - curT.getY(), noteT.getX() - curT.getX());
        Rotation2d desiredYaw = new Rotation2d(angleToNote + Math.PI); // flip 180°

        // Adjust desired robot center so intake ends up at desiredIntakePos
        Translation2d intakeOffsetField = intakeOffset.rotateBy(desiredYaw);
        Translation2d desiredRobotCenter = desiredIntakePos.minus(intakeOffsetField);

        // Errors
        Translation2d posError = desiredRobotCenter.minus(curT);
        double orientError =
                clampAngle(desiredYaw.getRadians() - curPose.getRotation().getRadians());

        // Simple proportional control
        double vx = kP_POS * posError.getX();
        double vy = kP_POS * posError.getY();
        double omega = kP_ANG * orientError;

        // Clamp
        double maxV = 3.0; // m/s
        double maxOmega = 6.0; // rad/s
        vx = clamp(vx, -maxV, maxV);
        vy = clamp(vy, -maxV, maxV);
        omega = clamp(omega, -maxOmega, maxOmega);

        // Stop and intake if close enough
        if (posError.getNorm() < POS_TOL && Math.abs(orientError) < ANG_TOL) {
            vx = 0.0;
            vy = 0.0;
            omega = 0.0;
            // TODO: trigger intake subsystem here
        }

        // Drive (field-relative)
        swerve.runVelocity(ChassisSpeeds.fromFieldRelativeSpeeds(vx, vy, omega, curPose.getRotation()));
        Logger.recordOutput("Coral/Target", notePose.get());
        Logger.recordOutput("Coral/Is Running in Auto", DriverStation.isAutonomous());
    }

    @Override
    public void end(boolean interrupted) {
        // Stop drive when command finishes
        swerve.stop();
    }

    @Override
    public boolean isFinished() {
        Pose2d curPose = swerve.getPose();
        Translation2d curT = curPose.getTranslation();
        Translation2d noteT = notePose.get().getTranslation();

        Translation2d noteToRobot = curT.minus(noteT);
        Translation2d approachDir =
                noteToRobot.getNorm() > 1e-6 ? noteToRobot.div(noteToRobot.getNorm()) : new Translation2d(1.0, 0.0);

        Translation2d desiredIntakePos = noteT.plus(approachDir.times(APPROACH_DISTANCE));
        double angleToNote = Math.atan2(noteT.getY() - curT.getY(), noteT.getX() - curT.getX());
        Rotation2d desiredYaw = new Rotation2d(angleToNote + Math.PI); // back faces note
        Translation2d intakeOffsetField = intakeOffset.rotateBy(desiredYaw);
        Translation2d desiredRobotCenter = desiredIntakePos.minus(intakeOffsetField);

        Translation2d posError = desiredRobotCenter.minus(curT);
        double orientError =
                clampAngle(desiredYaw.getRadians() - curPose.getRotation().getRadians());

        return posError.getNorm() < POS_TOL && Math.abs(orientError) < ANG_TOL;
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    private static double clampAngle(double ang) {
        while (ang >= Math.PI) ang -= 2 * Math.PI;
        while (ang < -Math.PI) ang += 2 * Math.PI;
        return ang;
    }
}
