package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.ShooterSubsystem;

public class ShootFuel extends Command {
    private final ShooterSubsystem launcher;
    private final double speed;


    public ShootFuel(ShooterSubsystem launcher, double speed){
        this.launcher = launcher;
        this.speed = speed;
        addRequirements(launcher);
    }

    public void initialize(){
        launcher.setRPM(speed);
        System.out.println("Shooter has started :)");
    }

    public void execute(){
        // Run kicker once at target RPM
         if (launcher.atTargetRPM()){
            launcher.runQueuer();
            System.out.println("Shooter at target RPM, Queuer activated.");
        } else {
            launcher.stopQueuer();
            System.out.println("Waiting for shooter to reach target RPM.");
            System.out.println("Current RPM: " + launcher.getRPM());
        }
        
        System.out.println("Shooter is running at: " + launcher.getRPM());
    }

    public void end(boolean interrupted){
        launcher.stop();
        System.out.println("Shooter has stopped :(");
    }

    public boolean isFinished(){
        return false;
    }
}
