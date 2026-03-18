package frc.robot;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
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

  private double lastP = -1;
  private double lastI = -1;
  private double lastD = -1;
  private double lastFF = -1;
  private double lastMin = -2;
  private double lastMax = -2;

  @Override
  public void robotInit() {
    motor = new SparkFlex(9, MotorType.kBrushless);
    controller = motor.getClosedLoopController();
    encoder = motor.getEncoder();

    double defaultFF = 12.0 / 6200.0;

    SmartDashboard.putBoolean("Enable Velocity Control", true);
    SmartDashboard.putNumber("Target RPM", 460.0);
    SmartDashboard.putNumber("Manual Percent", 0.10);

    SmartDashboard.putNumber("kP", 0.0001);
    SmartDashboard.putNumber("kI", 0.0);
    SmartDashboard.putNumber("kD", 0.0);
    SmartDashboard.putNumber("kFF", defaultFF);
    SmartDashboard.putNumber("Min Output", -0.25);
    SmartDashboard.putNumber("Max Output", 0.25);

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
  double time = edu.wpi.first.wpilibj.Timer.getFPGATimestamp();

  if (time % 6.0 < 3.0) {
    controller.setSetpoint(500.0, ControlType.kVelocity);
  } else {
    controller.setSetpoint(2000.0, ControlType.kVelocity);
  }

  SmartDashboard.putNumber("Actual RPM", encoder.getVelocity());
  SmartDashboard.putNumber("Applied Output", motor.getAppliedOutput());
  SmartDashboard.putNumber("Bus Voltage", motor.getBusVoltage());

  System.out.println("Actual RPM = " + encoder.getVelocity());
  System.out.println("Applied Output = " + motor.getAppliedOutput());
}
  /*@Override
  public void teleopPeriodic() {
    boolean velocityEnabled = SmartDashboard.getBoolean("Enable Velocity Control", true);

    double targetRPM = SmartDashboard.getNumber("Target RPM", 460.0);
    double manualPercent = SmartDashboard.getNumber("Manual Percent", 0.10);

    double kP = SmartDashboard.getNumber("kP", 0.0001);
    double kI = SmartDashboard.getNumber("kI", 0.0);
    double kD = SmartDashboard.getNumber("kD", 0.0);
    double kFF = SmartDashboard.getNumber("kFF", 12.0 / 6200.0);
    double min = SmartDashboard.getNumber("Min Output", -0.25);
    double max = SmartDashboard.getNumber("Max Output", 0.25);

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

    if (velocityEnabled) {
      controller.setSetpoint(targetRPM, ControlType.kVelocity);
    } else {
      motor.set(manualPercent);
    }

    double actualRPM = encoder.getVelocity();
    double appliedOutput = motor.getAppliedOutput();
    double busVoltage = motor.getBusVoltage();

    SmartDashboard.putNumber("Actual RPM", actualRPM);
    SmartDashboard.putNumber("Applied Output", appliedOutput);
    SmartDashboard.putNumber("Bus Voltage", busVoltage);
    SmartDashboard.putNumber("Error RPM", targetRPM - actualRPM);

    System.out.println(
        "Mode=" + (velocityEnabled ? "Velocity" : "Percent")
        + " TargetRPM=" + targetRPM
        + " ManualPercent=" + manualPercent
        + " ActualRPM=" + actualRPM
        + " AppliedOutput=" + appliedOutput
        + " BusVoltage=" + busVoltage
    );
  } */
}