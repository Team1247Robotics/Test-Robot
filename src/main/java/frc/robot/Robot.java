package frc.robot;

import com.revrobotics.ResetMode;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkFlexConfig;

import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class Robot extends TimedRobot {

  private SparkFlex motor;
  private SparkClosedLoopController controller;
  private RelativeEncoder encoder;

  // Track last values so we only reconfigure when needed
  private double lastP = -1;
  private double lastI = -1;
  private double lastD = -1;
  private double lastFF = -1;
  private double lastMin = -1;
  private double lastMax = -1;
  private double targetRPM = 460;

  @Override
  public void robotInit() {

    motor = new SparkFlex(9, MotorType.kBrushless);
    controller = motor.getClosedLoopController();
    encoder = motor.getEncoder();

    // Default values
    double defaultFF = 12.0 / 6200.0;

    // Dashboard Inputs
    SmartDashboard.putNumber("Target RPM", targetRPM);
    SmartDashboard.putNumber("kP", 0.0001);
    SmartDashboard.putNumber("kI", 0.0);
    SmartDashboard.putNumber("kD", 0.0);
    SmartDashboard.putNumber("kFF", defaultFF);
    SmartDashboard.putNumber("Min Output", -0.25);
    SmartDashboard.putNumber("Max Output", 0.25);

    SmartDashboard.putBoolean("Enable Velocity Control", true);
    SmartDashboard.putNumber("Actual RPM", encoder.getVelocity());
    SmartDashboard.putNumber("Applied Output", motor.getAppliedOutput());
    SmartDashboard.putNumber("Bus Voltage", motor.getBusVoltage());
    SmartDashboard.putNumber("Error RPM", targetRPM - encoder.getVelocity());
  }

  @Override
  public void teleopPeriodic() {

    // --- Read dashboard ---
    if ( targetRPM != SmartDashboard.getNumber("Target RPM", 0)) {
      System.out.println("RPM Changed");
      double targetRPM = SmartDashboard.getNumber("Target RPM", 0);

    }

    double kP = SmartDashboard.getNumber("kP", 0);
    double kI = SmartDashboard.getNumber("kI", 0);
    double kD = SmartDashboard.getNumber("kD", 0);
    double kFF = SmartDashboard.getNumber("kFF", 0);

    double min = SmartDashboard.getNumber("Min Output", -1);
    double max = SmartDashboard.getNumber("Max Output", 1);

    SmartDashboard.putNumber("Actual RPM", encoder.getVelocity());
    SmartDashboard.putNumber("Applied Output", motor.getAppliedOutput());
    SmartDashboard.putNumber("Bus Voltage", motor.getBusVoltage());
    SmartDashboard.putNumber("Error RPM", targetRPM - encoder.getVelocity());

    boolean enabled = SmartDashboard.getBoolean("Enable Velocity Control", true);

    // --- Only reconfigure if values changed ---
    if (kP != lastP || kI != lastI || kD != lastD || kFF != lastFF || min != lastMin || max != lastMax) {

      SparkFlexConfig config = new SparkFlexConfig();

      config.closedLoop
          .p(kP)
          .i(kI)
          .d(kD)
          .velocityFF(kFF)
          .outputRange(min, max);

      motor.configure(
          config,
          ResetMode.kNoResetSafeParameters,
          PersistMode.kNoPersistParameters);

      lastP = kP;
      lastI = kI;
      lastD = kD;
      lastFF = kFF;
      lastMin = min;
      lastMax = max;
    }

    // --- Control ---
    if (enabled) {
      controller.setSetpoint(targetRPM, ControlType.kVelocity);
    } else {
      motor.set(0);
    }

    // --- Telemetry ---
    SmartDashboard.putNumber("Actual RPM", encoder.getVelocity());
    SmartDashboard.putNumber("Applied Output", motor.getAppliedOutput());
    SmartDashboard.putNumber("Bus Voltage", motor.getBusVoltage());
    SmartDashboard.putNumber("Error RPM", targetRPM - encoder.getVelocity());
  }
}