package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.configs.TalonFXConfiguration;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ShooterConstants;

public class ShooterSubsystem extends SubsystemBase {
  private final TalonFX m_krakenMotor;

  // Velocity kontrol nesnesi (TalonFX dahili PID)
  private final VelocityVoltage m_velocityRequest = new VelocityVoltage(0)
      .withSlot(0)
      .withEnableFOC(false);

  public ShooterSubsystem() {
    m_krakenMotor = new TalonFX(ShooterConstants.kShooterKrakenID);
    configureMotors();
  }

  private void configureMotors() {
    TalonFXConfiguration config = new TalonFXConfiguration();

    // Neutral mod
    config.MotorOutput.NeutralMode = NeutralModeValue.Coast;

    // Slot 0: Velocity PID + Feedforward
    config.Slot0.kP = ShooterConstants.kShooterP;
    config.Slot0.kI = ShooterConstants.kShooterI;
    config.Slot0.kD = ShooterConstants.kShooterD;
    config.Slot0.kV = ShooterConstants.kShooterV; // feedforward

    m_krakenMotor.getConfigurator().apply(config);
  }

  /**
   * Sabit RPM'de çalıştırır (PID ile stabil).
   * @param rps Hedef hız (rotations/second). Negatif = ters yön.
   */
  public void runShooterRPS(double rps) {
    m_krakenMotor.setControl(m_velocityRequest.withVelocity(rps));
  }

  /**
   * Eski duty cycle modu (0-1 arası). PID kullanılmaz.
   */
  public void runShooter(double speed) {
    m_krakenMotor.set(speed);
  }

  public void stopShooter() {
    m_krakenMotor.set(0);
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("Shooter RPS", m_krakenMotor.getVelocity().getValueAsDouble());
    SmartDashboard.putNumber("Shooter RPM", m_krakenMotor.getVelocity().getValueAsDouble() * 60.0);
  }

  // ── Komutlar ──────────────────────────────────────────────────────────────

  /**
   * PID ile sabit RPS'de çalışır. Buton basılı kaldığı sürece devam eder.
   */
  public Command runShooterRPSCommand(double rps) {
    return this.startEnd(
        () -> runShooterRPS(rps),
        () -> stopShooter()
    );
  }

  /**
   * Eski duty cycle komutu (geriye dönük uyumluluk).
   */
  public Command runShooterCommand(double speed) {
    return this.startEnd(
        () -> runShooter(speed),
        () -> stopShooter()
    );
  }

  /**
   * PID ile anlık aç (otonom için).
   */
  public Command runShooterRPSInstant(double rps) {
    return this.runOnce(() -> runShooterRPS(rps));
  }

  /**
   * Duty cycle anlık aç (otonom için).
   */
  public Command runShooterInstant(double speed) {
    return this.runOnce(() -> runShooter(speed));
  }
}
