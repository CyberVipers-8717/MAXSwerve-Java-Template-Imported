package frc.robot.subsystems;

import frc.robot.Constants;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class ShooterSubsystem extends SubsystemBase{
    //Inialize motors, format: private final SparkMax shooter_name = new SparkMax(canID_number, MotorType.kBrushless);
    private final SparkMax m_shooter;
    private final SparkMax m_queuer;

    //Initialize relative encoders
    private final RelativeEncoder shooterEncoder;
    private final RelativeEncoder qeuerEncoder;

    //SparkMax Config objects (to be able to do PID control)
    private final SparkMaxConfig shooterConfig;
    private final SparkMaxConfig queuerConfig;

    //PID variables (kP, kI, kD, FF) (can use 0 for kI, kD, and low values for kI and FF to start out)
    private static final double kP = 0.0001;
    private static final double kI = 0.0;
    private static final double kD = 0.00001;
    private static final double FF = 0.000175;

    private double targetRPM;
    //private double rpmRatio;

    //Shooter Subsystem constructor
    public ShooterSubsystem(){
        m_shooter = new SparkMax(10, MotorType.kBrushless);
        m_queuer = new SparkMax(9, MotorType.kBrushless);

        shooterEncoder = m_shooter.getEncoder();
        qeuerEncoder = m_queuer.getEncoder();

        shooterConfig = new SparkMaxConfig();
        queuerConfig = new SparkMaxConfig();

        //Set up configurations
        //Using config objects from earlier, set the idle mode and current limit
        shooterConfig.idleMode(IdleMode.kCoast); //Choosing kCoast b/c we don't want motors to brake when not controlling them
        shooterConfig.smartCurrentLimit(50);

        queuerConfig.idleMode(IdleMode.kCoast);
        queuerConfig.smartCurrentLimit(50);

        //Set up configurations for encoder and closedLoop controls
        shooterConfig.closedLoop.
            feedbackSensor(FeedbackSensor.kPrimaryEncoder)
            .pid(kP, kI, kD)
            .velocityFF(FF)
            .outputRange(-1,1);

        //Apply config to shooter and invert direction if needed
        shooterConfig.inverted(true);
        m_shooter.configure(shooterConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        m_queuer.configure(queuerConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    //Set shooter to a specific RPM
    public void setRPM(double rpm){
        targetRPM = rpm;
        m_shooter.getClosedLoopController().setReference(targetRPM, SparkMax.ControlType.kVelocity);
    }

    public void stop(){
        //stop the shooter by using stopMotor()
        targetRPM = 0.0;
        m_shooter.stopMotor();
        m_queuer.stopMotor();
    }

    public double getRPM(){
        //return the rpm of the shooter by using getVelocity() from encoder
        return shooterEncoder.getVelocity();
    }

    public double getTargetRPM(){
        return targetRPM;
    }

    public boolean atTargetRPM(){
        //Temp comment: Make the value lower cus that seemed to work a lil better
        return Math.abs(getRPM() - targetRPM) < 200;
    }

    public void setQueuerSpeed(double queuerSpeed){
        m_queuer.set(queuerSpeed);
    }

    public void runQueuer(){
        m_queuer.set(-1);
    }

    public void stopQueuer(){
        m_queuer.stopMotor();
    }

    public void periodic(){
        SmartDashboard.putNumber("Shooter RPM: ", getRPM());
        SmartDashboard.putNumber("Encoder ", getRPM());
        SmartDashboard.putNumber("RPM Error", getRPM() - targetRPM);

    }

}
