// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.powerlib.subsystems.PowerSubsystem;
import frc.robot.sim.FuelBumpSim;
import frc.robot.sim.FuelPathSim;
import frc.robot.sim.HopperSim;
import frc.robot.sim.IntakeSim;
import frc.robot.sim.MechanismSimConstants;
import frc.robot.sim.MechanismSimManager;
import frc.robot.sim.SimShot;
import frc.robot.subsystems.StateMachine;
import java.util.ArrayList;
import java.util.Optional;
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.Arena2026Rebuilt;

public class Robot extends TimedRobot {
  private Command m_autonomousCommand;

  private final RobotContainer m_robotContainer;

  // Everything below is sim-only. It stays null on the real robot; simulationInit() builds it.

  // Picks fuel up off the field and hands it to fuelPathSim.
  private IntakeSim intakeSim = null;

  // Fuel inside the robot: hopper -> spindexer -> feeder -> flywheel.
  private FuelPathSim fuelPathSim = null;

  // Physics for the flywheel, feeder, spindexer, intake roller, intake wrist, and hood.
  private MechanismSimManager mechanismSim = null;

  // Hopper extension: slides out on first enable and becomes part of the robot's collision.
  private HopperSim hopperSim = null;

  // Alliance whose spawn the sim robot was last placed at (null until the DS reports one).
  private Alliance spawnedAlliance = null;

  // Fuel piece poses for live AdvantageScope field rendering (NT struct arrays).
  private StructArrayPublisher<Pose3d> simFuelPoses3dPublisher = null;
  private StructArrayPublisher<Pose2d> simFuelPoses2dPublisher = null;
  // Ground-truth 3D robot pose including bump height/tilt, for the AdvantageScope 3D field.
  private StructPublisher<Pose3d> simRobotPose3dPublisher = null;

  public Robot() {
    if (RobotBase.isSimulation()) {
      // Build real TalonFX/CANcoder devices so MechanismSimManager's physics drives the same
      // Phoenix closed loops the real robot runs. Must happen before any subsystem exists.
      PowerSubsystem.usePhysicsSimulation(true);
      // Override the arena before RobotContainer (which constructs Swerve and registers
      // the drivetrain with the arena). false = no ramp colliders so the robot can drive
      // over the field bumps instead of being stopped by them.
      Arena2026Rebuilt arena = new Arena2026Rebuilt(false);
      // Efficiency mode (MapleSim's default) cuts the neutral zone to a third of its fuel and
      // drops the other alliance's depot. Turn it off for a full match load: 360 neutral + both
      // depots.
      arena.setEfficiencyMode(false);
      SimulatedArena.overrideInstance(arena);
      // The Sim GUI starts "Disconnected" and reports no alliance until a mode is picked, so the
      // auto chooser (filtered by alliance) only offered "None" until the robot had been enabled.
      // A real DS connects disabled with its station set. Default to Blue 1 (the side the sim
      // spawns on); the GUI copies it into its Alliance Station box, where it can be changed.
      if (DriverStation.getAlliance().isEmpty()) {
        DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
        DriverStationSim.notifyNewData();
        DriverStation.refreshData();
      }
    }
    m_robotContainer = new RobotContainer();
  }

  @Override
  public void robotPeriodic() {
    m_robotContainer.updateDemoGuard();
    CommandScheduler.getInstance().run();
  }

  @Override
  public void disabledInit() {
    m_robotContainer.resetForMode();
  }

  @Override
  public void disabledPeriodic() {}

  @Override
  public void disabledExit() {}

  @Override
  public void autonomousInit() {
    m_robotContainer.resetForMode();
    m_autonomousCommand = m_robotContainer.getAutonomousCommand();

    if (m_autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(m_autonomousCommand);
    }
  }

  @Override
  public void autonomousPeriodic() {}

  @Override
  public void autonomousExit() {}

  @Override
  public void teleopInit() {
    m_robotContainer.resetForMode();
    if (m_autonomousCommand != null) {
      m_autonomousCommand.cancel();
    }
  }

  @Override
  public void teleopPeriodic() {}

  @Override
  public void teleopExit() {}

  @Override
  public void testInit() {
    CommandScheduler.getInstance().cancelAll();
    m_robotContainer.resetForMode();
  }

  @Override
  public void testPeriodic() {}

  @Override
  public void testExit() {}

  @Override
  public void simulationInit() {
    // Populate the Arena2026Rebuilt field with fuel balls and scoring targets.
    SimulatedArena.getInstance().resetFieldForAuto();

    NetworkTableInstance nt = NetworkTableInstance.getDefault();
    simFuelPoses3dPublisher = nt.getStructArrayTopic("MapleSim/Fuel3d", Pose3d.struct).publish();
    simFuelPoses2dPublisher = nt.getStructArrayTopic("MapleSim/Fuel2d", Pose2d.struct).publish();
    simRobotPose3dPublisher = nt.getStructTopic("MapleSim/RobotPose3d", Pose3d.struct).publish();

    var sm = m_robotContainer.getStateMachine();
    hopperSim = new HopperSim(sm.drivetrain.getDriveSimulation());
    mechanismSim = new MechanismSimManager(sm, hopperSim);
    fuelPathSim = new FuelPathSim();
    // The robot can collect while INTAKING or while spinning up/shooting with intake held, so
    // gate on the physical state: arm actually swung down and rollers spinning inward.
    intakeSim = new IntakeSim(
        sm.drivetrain.getDriveSimulation(),
        fuelPathSim,
        () -> mechanismSim.isIntakeDeployed()
            && mechanismSim.getIntakeRollerVelocityRps()
                > MechanismSimConstants.INTAKE_ROLLER_INTAKING_RPS);
  }

  @Override
  public void simulationPeriodic() {
    StateMachine sm = m_robotContainer.getStateMachine();

    // Start on our own alliance's side: whenever the alliance changes while disabled (including
    // the first time the DS reports one), move the robot to that alliance's spawn. Never while
    // enabled, so it can't teleport mid-match.
    Optional<Alliance> alliance = DriverStation.getAlliance();
    if (DriverStation.isDisabled() && alliance.isPresent() && alliance.get() != spawnedAlliance) {
      sm.drivetrain.resetPose(MechanismSimConstants.spawnPose(alliance.get()));
      spawnedAlliance = alliance.get();
    }

    // Slides the hopper out on first enable and adds/removes its collision box before the arena
    // steps.
    hopperSim.update();

    // Step mechanism physics first so the intake-deployed check below sees this loop's arm angle.
    mechanismSim.update();

    // Toggle the intake zone before the arena ticks so contact detection runs with
    // the correct extended/retracted state for this frame.
    intakeSim.update();

    // Fuel rolls up and back down the bumps instead of passing through them at floor height.
    FuelBumpSim.update();

    // Advance MapleSim physics. Inside this call, each module's SimulatedMotorController
    // pushes encoder positions into the TalonFX/CANcoder sim states so CTRE's odometry
    // sees fresh sensor values.
    SimulatedArena.getInstance().simulationPeriodic();

    // Bump physics: Z/pitch/roll over the field bumps, and slide back off ones the robot
    // is too slow to crest. Must run before the odometry sync so CTRE sees the corrected X.
    sm.drivetrain.updateBumpSim();
    simRobotPose3dPublisher.set(sm.drivetrain.getSimPose3d());
    SmartDashboard.putBoolean("simOnBump", sm.drivetrain.isSimOnBump());

    // Push MapleSim's gyro reading into the Pigeon2 sim state.
    sm.drivetrain.updateSimState();

    // Sync CTRE odometry to MapleSim's ground-truth pose so AdvantageScope shows
    // the robot at the same position where MapleSim runs collision/intake physics.
    sm.drivetrain.syncOdometryFromSim();

    runFuelPath(sm);
    publishSimGamePieces(sm);
  }

  // Publishes all simulated fuel poses so AdvantageScope can render moving game pieces live.
  private void publishSimGamePieces(StateMachine sm) {
    Pose3d[] arenaFuel = SimulatedArena.getInstance().getGamePiecesArrayByType("Fuel");
    ArrayList<Pose3d> allFuelPoses = new ArrayList<>(arenaFuel.length + 1);
    for (Pose3d fuel : arenaFuel) {
      // Balls on the floor (not in flight) ride on top of the bumps.
      boolean grounded = fuel.getZ() < MechanismSimConstants.FUEL_RADIUS_M + 0.05;
      allFuelPoses.add(grounded ? FuelBumpSim.onSurface(fuel) : fuel);
    }

    // Fuel inside the robot: flying in from the rollers, piled in the hopper, riding the
    // spindexer, and climbing the feeder.
    allFuelPoses.addAll(fuelPathSim.getPoses(sm.drivetrain.getSimPose3d()));

    Pose3d[] fuel3d = allFuelPoses.toArray(Pose3d[]::new);
    simFuelPoses3dPublisher.set(fuel3d);

    Pose2d[] fuel2d = new Pose2d[fuel3d.length];
    for (int i = 0; i < fuel3d.length; i++) {
      fuel2d[i] = fuel3d[i].toPose2d();
    }
    simFuelPoses2dPublisher.set(fuel2d);

    SmartDashboard.putNumber("simHeldFuelCount", fuelPathSim.getCount());
    SmartDashboard.putNumber("simFuelVisibleCount", fuel3d.length);
  }

  // Moves fuel through the spindexer and feeder at their simulated speeds, and launches a shot for
  // every ball that reaches the flywheel. The real robot only runs the feeder and spindexer when
  // it's ready to fire, so that gates the shots; the fire rate comes from the mechanisms.
  //
  // Each ball launches from where the simulated flywheel and hood actually ARE (not their
  // setpoints), so shots taken while they're still moving miss like they would for real. See the
  // "Shots" section of MechanismSimConstants for how the launch model was calibrated.
  private void runFuelPath(StateMachine sm) {
    int shots =
        fuelPathSim.update(
            mechanismSim.getSpindexerVelocityRps(), mechanismSim.getFeederVelocityRps());
    if (shots == 0) return;

    Pose2d pose = sm.drivetrain.getState().Pose;
    ChassisSpeeds fieldRelativeSpeeds =
        ChassisSpeeds.fromRobotRelativeSpeeds(sm.drivetrain.getState().Speeds, pose.getRotation());
    for (int i = 0; i < shots; i++) {
      SimulatedArena.getInstance()
          .addGamePieceProjectile(
              SimShot.launch(
                  pose,
                  fieldRelativeSpeeds,
                  mechanismSim.getFlywheelVelocityRps(),
                  mechanismSim.getHoodPositionRotations()));
    }
  }
}
