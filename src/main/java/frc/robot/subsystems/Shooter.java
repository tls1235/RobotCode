package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Shooter extends SubsystemBase {
  private double currentSpeed, previousState, error, derivative, integral, kIntegralZone, target_RPS = 0;
  // These gains were tuned for the SparkMax (velocity in RPM). TalonFX.getVelocity() is in
  // rotations per second (RPS), so they are scaled x60 to behave the same as before.
  private final double Kp = 60.0/750, Ki = 0.008 * 60, Kd = 0;

  private static Shooter instance;

  private TalonFX m_motor;

  @Override
  public void periodic() {
    kIntegralZone = target_RPS / 5;
    currentSpeed = m_motor.getVelocity().getValueAsDouble();

    // Speed monitoring (SmartDashboard / Shuffleboard / Glass / AdvantageScope)
    SmartDashboard.putNumber("Shooter/Speed (RPS)", currentSpeed);
    SmartDashboard.putNumber("Shooter/Speed (RPM)", currentSpeed * 60.0);
    SmartDashboard.putNumber("Shooter/Target (RPS)", target_RPS);
    SmartDashboard.putNumber("Shooter/Target (RPM)", target_RPS * 60.0);
    SmartDashboard.putNumber("Shooter/Error (RPS)", target_RPS - currentSpeed);

    // Not shooting: coast and clear the integral so the next spin-up starts clean
    if (target_RPS == 0) {
      integral = 0;
      previousState = currentSpeed;
      m_motor.set(0);
      return;
    }

    error = target_RPS - currentSpeed;
    derivative = currentSpeed - previousState;
    // Integral zone: no windup during the big spin-up, only fine-corrects near target
    if (Math.abs(error) < kIntegralZone) {
      integral += error;
    } else {
      integral = 0;
    }

    previousState = currentSpeed;

    m_motor.set(MathUtil.clamp(error * Kp + integral * Ki - derivative * Kd, -1.0, 1.0));
  }

  public void shootAt(double target_RPS) {
    this.target_RPS = target_RPS;
  }

  public Shooter() {
    m_motor = new TalonFX(5);
  }

  public static Shooter getInstance() {
    if (instance == null) {
      instance = new Shooter();
    }
    return instance;
  }
}
