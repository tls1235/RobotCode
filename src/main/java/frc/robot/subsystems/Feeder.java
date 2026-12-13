package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Feeder extends SubsystemBase {
  private double currentSpeedReciever, previousStateReciever, errorReciever, derivativeReciever, integralReciever, kIntegralZone, target_RPS = 0;
  private double currentSpeedEater, previousStateEater, errorFeeder, derivativeEater, integralEater;
  // These gains were tuned for the SparkMax (velocity in RPM). TalonFX.getVelocity() is in
  // rotations per second (RPS), so they are scaled x60 to behave the same as before.
  private final double Kp = 1 / 750, Ki = 1 / 10000, Kd = 0, K_RecieverTorque = 0.01, Kv = 0.125, dt = 0.02;

  private static Feeder instance;

  private TalonFX m_feeder;
  private TalonFX m_reciever;

  @Override
  public void periodic() {
    kIntegralZone = target_RPS / 5.0;
    currentSpeedReciever = m_reciever.getVelocity().getValueAsDouble();
    currentSpeedEater = m_feeder.getVelocity().getValueAsDouble();

    if (target_RPS == 0) {
      integralReciever = 0;
      integralEater = 0;
      previousStateReciever = currentSpeedReciever;
      previousStateEater = currentSpeedEater;
      m_feeder.set(0);
      m_reciever.set(0);
      return;
    }

    errorReciever = target_RPS - currentSpeedReciever;
    errorFeeder = target_RPS - currentSpeedEater;
    derivativeReciever = (currentSpeedReciever - previousStateReciever) / dt;
    derivativeEater = (currentSpeedEater - previousStateEater) / dt;

    if (Math.abs(errorReciever) < kIntegralZone) {
      integralReciever += errorReciever * dt;
    } else {
      integralReciever = 0;
    }

    if (Math.abs(errorFeeder) < kIntegralZone) {
      integralEater += errorFeeder * dt;
    } else {
      integralEater = 0;
    }

    previousStateReciever = currentSpeedReciever;
    previousStateEater = currentSpeedEater;

    // Feedforward holds the target speed; PID corrects disturbances
    double ff = target_RPS * Kv;

    double recieverVolts = ff + (errorReciever * Kp) + (integralReciever * Ki) - (derivativeReciever * Kd);

    // Change '-' to '+' before torqueComp if you want eater to push HARDER when reciever hits a game piece
    double torqueComp = Math.abs(m_reciever.getTorqueCurrent().getValueAsDouble() * K_RecieverTorque / 8.0);
    double eaterVolts = ff + (errorFeeder * Kp) + (integralEater * Ki) - (derivativeEater * Kd) + torqueComp;

    m_reciever.setVoltage(MathUtil.clamp(recieverVolts, -11.0, 11.0));
    m_feeder.setVoltage(MathUtil.clamp(eaterVolts, -11.0, 11.0));
  }

  public void startEating(double speed_RPS) {
    target_RPS = speed_RPS;
  }

  public void stopEating() {
    target_RPS = 0;
    m_feeder.setVoltage(0);
    m_reciever.setVoltage(0);
  }

  public Feeder() {
    m_feeder = new TalonFX(5);
    m_reciever = new TalonFX(4);
  }

  public static Feeder getInstance() {
    if (instance == null) {
      instance = new Feeder();
    }
    return instance;
  }
}
