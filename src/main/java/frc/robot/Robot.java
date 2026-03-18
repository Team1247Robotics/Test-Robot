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

  double defaultFF = 12.0 / 6200.0;

  SmartDashboard.putNumber("Target RPM", targetRPM);
  SmartDashboard.putNumber("kP", 0.0001);
  SmartDashboard.putNumber("kI", 0.0);
  SmartDashboard.putNumber("kD", 0.0);
  SmartDashboard.putNumber("kFF", defaultFF);
  SmartDashboard.putNumber("Min Output", -0.25);
  SmartDashboard.putNumber("Max Output", 0.25);
  SmartDashboard.putBoolean("Enable Velocity Control", true);

  // Initial controller config
  SparkFlexConfig config = new SparkFlexConfig();
  config.closedLoop
      .p(0.0001)
      .i(0.0)
      .d(0.0)
      .velocityFF(defaultFF)
      .outputRange(-0.25, 0.25);

  motor.configure(
      config,
      ResetMode.kResetSafeParameters,
      PersistMode.kNoPersistParameters);

  lastP = 0.0001;
  lastI = 0.0;
  lastD = 0.0;
  lastFF = defaultFF;
  lastMin = -0.25;
  lastMax = 0.25;
}

@Override
public void teleopPeriodic() {
  // Read dashboard values
  double newTargetRPM = SmartDashboard.getNumber("Target RPM", targetRPM);
  if (targetRPM != newTargetRPM) {
    targetRPM = newTargetRPM;
    System.out.println("RPM Changed: " + targetRPM);
  }

  double kP = SmartDashboard.getNumber("kP", 0.0001);
  double kI = SmartDashboard.getNumber("kI", 0.0);
  double kD = SmartDashboard.getNumber("kD", 0.0);
  double kFF = SmartDashboard.getNumber("kFF", 12.0 / 6200.0);
  double min = SmartDashboard.getNumber("Min Output", -0.25);
  double max = SmartDashboard.getNumber("Max Output", 0.25);
  boolean enabled = SmartDashboard.getBoolean("Enable Velocity Control", true);

  // Reconfigure only if tuning values changed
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

  // Control
  if (enabled) {
    System.out.println("Commanding RPM: " + targetRPM);
    controller.setSetpoint(targetRPM, ControlType.kVelocity);
  } else {
    motor.set(0.0);
  }

  // Telemetry
  SmartDashboard.putNumber("Actual RPM", encoder.getVelocity());
  SmartDashboard.putNumber("Applied Output", motor.getAppliedOutput());
  SmartDashboard.putNumber("Bus Voltage", motor.getBusVoltage());
  SmartDashboard.putNumber("Error RPM", targetRPM - encoder.getVelocity());
}
}