package frc.robot.subsystems.Swerve;

import com.ctre.phoenix6.hardware.TalonFX;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Swerve extends SubsystemBase {
  private static Swerve m_instance = new Swerve();
  private final double KP_Wheel = 1 / 100.0, KP_Drive = 1 / 50.0, KP_Turn = 1 / 50.0;
  private AHRS m_gyro = new AHRS(NavXComType.kMXP_SPI);
  private TalonFX m_forwR;
  private TalonFX m_forwL;
  private TalonFX m_backR;
  private TalonFX m_backL;
  private SparkMax m_forwRs;
  private SparkMax m_forwLs;
  private SparkMax m_backRs;
  private SparkMax m_backLs;

  @Override
  public void periodic() {
    double[] Angle_Distance_PosOrNeg_Turn = calc_Angle_Distance_PosOrNeg_Turn((m_forwLs.getEncoder().getPosition() + m_forwRs.getEncoder().getPosition()) / 2);
    turnWheelsTo(Angle_Distance_PosOrNeg_Turn[0]);
    drive(Angle_Distance_PosOrNeg_Turn);
  }

  private Swerve() {
    m_backR = new TalonFX(0);
    m_forwR = new TalonFX(1);
    m_backL = new TalonFX(2);
    m_forwL = new TalonFX(3);

    m_forwRs = new SparkMax(10, MotorType.kBrushless);
    m_forwLs = new SparkMax(11, MotorType.kBrushless);
    m_backLs = new SparkMax(12, MotorType.kBrushless);
    m_backRs = new SparkMax(13, MotorType.kBrushless);
  }

  public Swerve m_instance() {
    if (m_instance == null) {
      m_instance = new Swerve();
    }
    return m_instance;
  }

  private double[] calc_Angle_Distance_PosOrNeg_Turn(double currentMotorRotations) {
    double Left_X = 0.2, Left_Y = 0.5, Right_X = 0.7, currentMotorAngle = currentMotorRotations * 360, vectorTangent;
    if (Left_Y == 0) {
      vectorTangent = 90 * Math.signum(Left_X);
    } else {
      vectorTangent = Left_X / Left_Y;
    }
    double[] Angle_Distance_PosOrNeg_Turn = { Math.atan(vectorTangent), Math.sqrt(Left_X * Left_X + Left_Y * Left_Y), Math.signum(Left_Y), Right_X };
    double diff = MathUtil.inputModulus(currentMotorAngle, -90, 90) - Angle_Distance_PosOrNeg_Turn[0];
    if (Math.abs(diff) > 90) {
      Angle_Distance_PosOrNeg_Turn[0] = currentMotorAngle - diff + 180 * Math.signum(diff);
    } else {
      Angle_Distance_PosOrNeg_Turn[0] = currentMotorAngle - diff;
    }
    double absCurrentMotorRotations = Math.abs(currentMotorRotations);
    if (absCurrentMotorRotations % 1 > 0.75 || absCurrentMotorRotations % 1 < 0.25) {
      Angle_Distance_PosOrNeg_Turn[2] *= -1;
    }
    return Angle_Distance_PosOrNeg_Turn;
  }

  private void setSteer(SparkMax motor, double target) {
    double error = target - motor.getEncoder().getPosition();
    motor.setVoltage(error * KP_Wheel);
  }

  private void turnWheelsTo(double targetAngle) {
    setSteer(m_forwRs, targetAngle);
    setSteer(m_backRs, targetAngle);
    setSteer(m_backLs, targetAngle);
    setSteer(m_forwLs, targetAngle);
  }

  private void drive(double[] Angle_Distance_PosOrNeg_Turn) {
    double speed = Angle_Distance_PosOrNeg_Turn[1] * KP_Drive * Angle_Distance_PosOrNeg_Turn[2], turn = Angle_Distance_PosOrNeg_Turn[3] * KP_Turn;
    m_forwR.setVoltage(speed - turn);
    m_forwL.setVoltage(speed + turn);
    m_backR.setVoltage(speed - turn);
    m_backL.setVoltage(speed - turn);
  }
}
