package frc.robot.subsystems;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Feeder extends SubsystemBase {
  private double target_RPS = 0;

  // Onboard TalonFX Slot 0 gains (units are Volts and Rotations Per Second)
  // Note: With kV doing the heavy lifting at 1000Hz, start with lower kP/kI than roboRIO gains
  private static final double kP = 0.12;
  private static final double kI = 0.0;
  private static final double kD = 0.0;
  private static final double kV = 0.125;
  private static final double kS = 0.15; // Small static friction feedforward (optional, helps at low speeds)

  private static final double K_RecieverTorque = 0.01;

  private static Feeder instance;

  private final TalonFX m_feeder;
  private final TalonFX m_reciever;

  // Reuse control requests to avoid garbage collection overhead in periodic()
  private final VelocityVoltage m_recieverRequest = new VelocityVoltage(0).withSlot(0);
  private final VelocityVoltage m_feederRequest = new VelocityVoltage(0).withSlot(0);
  private final NeutralOut m_neutralRequest = new NeutralOut();

  private Feeder() {
    m_feeder = new TalonFX(5);
    m_reciever = new TalonFX(4);

    TalonFXConfiguration baseConfig = new TalonFXConfiguration();

    // PID + Feedforward gains on the TalonFX
    baseConfig.Slot0.kP = kP;
    baseConfig.Slot0.kI = kI;
    baseConfig.Slot0.kD = kD;
    baseConfig.Slot0.kV = kV;
    baseConfig.Slot0.kS = kS;

    // Voltage cap (replaces MathUtil.clamp(..., -11.0, 11.0))
    baseConfig.Voltage.PeakForwardVoltage = 11.0;
    baseConfig.Voltage.PeakReverseVoltage = -11.0;

    // Coast when stopped
    baseConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;

    // Apply to receiver
    baseConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
    m_reciever.getConfigurator().apply(baseConfig);

    // Apply to feeder (change to Clockwise_Positive if it needs to spin opposite to receiver)
    baseConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
    m_feeder.getConfigurator().apply(baseConfig);
  }

  @Override
  public void periodic() {
    if (target_RPS == 0) {
      m_reciever.setControl(m_neutralRequest);
      m_feeder.setControl(m_neutralRequest);
      return;
    }

    // Extra voltage boost for the feeder based on receiver torque current
    double torqueCompVolts = Math.abs(m_reciever.getTorqueCurrent().getValueAsDouble() * K_RecieverTorque / 8.0);

    // TalonFX automatically computes: (target_RPS * kV) + kS + PID + FeedForward
    m_reciever.setControl(m_recieverRequest.withVelocity(target_RPS));
    m_feeder.setControl(m_feederRequest.withVelocity(target_RPS).withFeedForward(torqueCompVolts));
  }

  public void startEating(double speed_RPS) {
    target_RPS = speed_RPS;
  }

  public void stopEating() {
    target_RPS = 0;
    m_reciever.setControl(m_neutralRequest);
    m_feeder.setControl(m_neutralRequest);
  }

  public static Feeder getInstance() {
    if (instance == null) {
      instance = new Feeder();
    }
    return instance;
  }
}
