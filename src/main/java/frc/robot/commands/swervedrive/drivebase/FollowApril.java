package frc.robot.commands.swervedrive.drivebase;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.SwerveDrive.SwerveSubsystem;
import frc.robot.subsystems.SwerveDrive.Vision;
import swervelib.SwerveDrive;

public class FollowApril extends Command{

    private final SwerveSubsystem swerveSubsystem;
    private final SwerveDrive         swerveDrive;

    private final Vision vision;
    Pose2d poseFinal;
    Pose2d SwePose;

    public FollowApril (SwerveSubsystem swerveSubsystem, Vision vision) {
        this.swerveSubsystem = swerveSubsystem;
        this.vision = vision;
        swerveDrive = swerveSubsystem.getSwerveDrive();
        addRequirements(swerveSubsystem);
        addRequirements(vision);
    }

    @Override
    public void initialize() {
        poseFinal = vision.finalpose();
        SwePose = swerveDrive.getPose();
    }

    @Override
     public void execute() {
        swerveSubsystem.driveToPose(poseFinal).schedule();
     }

    @Override
    public void end(boolean interrupted)
    {

    }

    @Override
    public boolean isFinished()
    {
    return false;
    }
    
    
    
}
