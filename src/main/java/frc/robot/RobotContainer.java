package frc.robot;

import com.ctre.phoenix6.SignalLogger;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.powerlib.PowerRobotContainer;
import frc.powerlib.auto.AutoBuilder;
import frc.powerlib.controls.ButtonBindings;
import frc.robot.commands.SwerveDriveCommand;
import frc.robot.autos.RobotAutos;
import frc.robot.demo.DemoConstants;
import frc.robot.demo.DemoGuard;
import frc.robot.subsystems.PowerDashboard;
import frc.robot.subsystems.StateMachine;
import frc.robot.subsystems.StateMachine.RobotState;

public class RobotContainer implements PowerRobotContainer {
  private final StateMachine stateMachine = new StateMachine();
  private final PowerDashboard powerDashboard = new PowerDashboard(stateMachine);
  private final CommandXboxController driverController = new CommandXboxController(Constants.OI.DRIVER_CONTROLLER_PORT);
  private final AutoBuilder autoBuilder = new AutoBuilder();
  // Stops everything if the phone's heartbeat stops (demo mode only)
  private final DemoGuard demoGuard = new DemoGuard(this::stopForDemoGuard);

  public RobotContainer() {
    configureBindings();
    stateMachine.drivetrain.setDefaultCommand(new SwerveDriveCommand(
        stateMachine.drivetrain, driverController, stateMachine::getCurrentState, stateMachine::getShotSolution,
        demoGuard::motionAllowed, demoGuard::speedCapped));
    configureAutos();
  }

  private void configureBindings() {
    ButtonBindings.bindStates(driverController.leftTrigger(0.5).and(DriverStation::isTeleopEnabled)
        .and(() -> mechanismAllowed(DemoConstants.INTAKE_LOCKED)),
        RobotState.INTAKING, RobotState.IDLE, stateMachine::requestState);
    ButtonBindings.bindStates(driverController.b().and(DriverStation::isTeleopEnabled)
        .and(() -> mechanismAllowed(DemoConstants.EJECT_LOCKED)),
        RobotState.EJECTING, RobotState.IDLE, stateMachine::requestState);
    ButtonBindings.bindStates(driverController.rightTrigger(0.5).and(DriverStation::isTeleopEnabled)
        .and(() -> mechanismAllowed(DemoConstants.SHOOTER_LOCKED)),
        RobotState.SHOOTING, RobotState.IDLE, stateMachine::requestState);
    ButtonBindings.bindFunctions(driverController.back(), this::seedVisionPose, true);
    ButtonBindings.bindFunctions(driverController.start(), this::zeroHeading, true);
  }

  // In demo mode, locked mechanisms never run and the rest need a live phone heartbeat
  private boolean mechanismAllowed(boolean lockedInDemo) {
    if (!DemoConstants.DEMO_MODE) return true;
    return !lockedInDemo && demoGuard.motionAllowed();
  }

  // Call every robot loop before the command scheduler runs
  public void updateDemoGuard() {
    if (DemoConstants.DEMO_MODE) demoGuard.update();
  }

  private void stopForDemoGuard() {
    CommandScheduler.getInstance().cancelAll();
    stateMachine.stopAll();
  }

  private void seedVisionPose() {
    boolean seeded = stateMachine.vision.seedFromFreshVision();
    SignalLogger.writeString("Robot/Control/Action", seeded
        ? stateMachine.vision.hasFreshHeading() ? "Vision position and independent heading seeded"
            : "Vision position seeded; heading preserved (no fresh multi-tag heading)"
        : "Pose seed requires disabled robot and fresh vision");
  }

  private void zeroHeading() {
    if (!DriverStation.isDisabled()) return;
    // Robot must physically face blue-field +X; preserve X/Y while zeroing heading.
    stateMachine.vision.zeroHeading();
    SignalLogger.writeString("Robot/Control/Action", "Heading zeroed; X/Y preserved");
  }

  private void configureAutos() {
    RobotAutos.register(autoBuilder, stateMachine);
    autoBuilder.publish();
  }

  public void resetForMode() { stateMachine.stopAll(); }
  // No autonomous in demo mode: autos ignore the speed cap
  public Command getAutonomousCommand() {
    return DemoConstants.DEMO_MODE ? null : autoBuilder.getAutonomousCommand();
  }
  public StateMachine getStateMachine() { return stateMachine; }
}
