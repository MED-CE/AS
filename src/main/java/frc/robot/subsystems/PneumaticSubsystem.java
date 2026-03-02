package frc.robot.subsystems;

import edu.wpi.first.wpilibj.Compressor;
import edu.wpi.first.wpilibj.Solenoid;
import edu.wpi.first.wpilibj.PneumaticsModuleType;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.PneumaticConstants;

public class PneumaticSubsystem extends SubsystemBase {

    // Kompresör
    private final Compressor m_compressor = new Compressor(
            PneumaticConstants.kPCMCanID,
            PneumaticsModuleType.CTREPCM);

    // İki ayrı solenoid — her biri bağımsız port
    private final Solenoid m_solenoid6 = new Solenoid(
            PneumaticConstants.kPCMCanID,
            PneumaticsModuleType.CTREPCM,
            PneumaticConstants.kSolenoidForwardPort);  // port 6

    private final Solenoid m_solenoid7 = new Solenoid(
            PneumaticConstants.kPCMCanID,
            PneumaticsModuleType.CTREPCM,
            PneumaticConstants.kSolenoidReversePort);  // port 7

    // Kompresör toggle durumu
    private boolean m_compressorRunning = false;

    public PneumaticSubsystem() {
        m_compressor.disable();
        closeAll();
    }

    /** İkisini de kapat */
    public void closeAll() {
        m_solenoid6.set(false);
        m_solenoid7.set(false);
    }

    /** Port 6'yı aç, port 7'yi kapat */
    public void openPort6() {
        m_solenoid6.set(true);
        m_solenoid7.set(false);
    }

    /** Port 7'yi aç, port 6'yı kapat */
    public void openPort7() {
        m_solenoid7.set(true);
        m_solenoid6.set(false);
    }

    /** Kompresörü aç */
    public void startCompressor() {
        m_compressor.enableDigital();
        m_compressorRunning = true;
    }

    /** Kompresörü durdur */
    public void stopCompressor() {
        m_compressor.disable();
        m_compressorRunning = false;
    }

    /** Kompresör toggle */
    public void toggleCompressor() {
        if (m_compressorRunning) {
            stopCompressor();
        } else {
            startCompressor();
        }
    }

    @Override
    public void periodic() {
        SmartDashboard.putBoolean("Compressor Running", m_compressorRunning);
        SmartDashboard.putNumber("Compressor Pressure (PSI)", m_compressor.getPressure());
        SmartDashboard.putBoolean("Solenoid Port6", m_solenoid6.get());
        SmartDashboard.putBoolean("Solenoid Port7", m_solenoid7.get());
    }

    // ── Komutlar ─────────────────────────────────────────────────────────────

    /** Buton 1: Kompresör toggle */
    public Command toggleCompressorCommand() {
        return this.runOnce(() -> toggleCompressor());
    }

    /**
     * Buton 8 (whileTrue):
     * Basılı → port 6 açık, port 7 kapalı
     * Bırakınca → ikisi de kapanır
     */
    public Command port6Command() {
        return this.startEnd(
            () -> openPort6(),
            () -> closeAll()
        );
    }

    /**
     * Buton 7 (whileTrue):
     * Basılı → port 7 açık, port 6 kapalı
     * Bırakınca → ikisi de kapanır
     */
    public Command port7Command() {
        return this.startEnd(
            () -> openPort7(),
            () -> closeAll()
        );
    }
}

