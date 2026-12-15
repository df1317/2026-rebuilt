package frc.robot;

import dev.doglog.DogLog;
import dev.doglog.DogLogOptions;
import edu.wpi.first.net.WebServer;
import edu.wpi.first.wpilibj.*;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.util.DevMode;
import frc.robot.util.HubTracker;

public class Robot extends TimedRobot {

	private final double[] loopTimesMs = new double[50];
	private RobotContainer m_robotContainer;
	private Timer disabledTimer;
	// Loop timing (dev mode only)
	private long lastLoopTimeMicros = 0;
	private int loopIndex = 0;

	@Override
	public void robotInit() {
		DogLog.setOptions(new DogLogOptions().withCaptureDs(true).withLogExtras(true));
		m_robotContainer = new RobotContainer();
		WebServer.start(5800, Filesystem.getDeployDirectory().getPath());
		SmartDashboard.putData("Robot/PDH", new PowerDistribution());
		SmartDashboard.putData("Robot/Scheduler", CommandScheduler.getInstance());
		disabledTimer = new Timer();
    Commands.waitSeconds(2).andThen(
      Commands.runOnce(
        () -> {
          m_robotContainer.robo_choir.play();
        }, m_robotContainer.drivebase).andThen(Commands.waitSeconds(1)).andThen(Commands.idle(m_robotContainer.drivebase)).until(()->!m_robotContainer.robo_choir.isPlaying()).withTimeout(6.5).finallyDo(
        () -> m_robotContainer.robo_choir.stop())).ignoringDisable(true).schedule();

		if (isSimulation()) {
			DriverStation.silenceJoystickConnectionWarning(true);
		}
	}

	@Override
	public void robotPeriodic() {
		if (DevMode.isEnabled()) {
			long nowMicros = RobotController.getFPGATime();

			if (lastLoopTimeMicros != 0) {
				double loopMs = (nowMicros - lastLoopTimeMicros) / 1000.0;
				loopTimesMs[loopIndex % loopTimesMs.length] = loopMs;
				DogLog.log("Robot/LoopTimeMs", loopMs);

				if (loopIndex > 0 && loopIndex % loopTimesMs.length == 0) {
					double sum = 0;
					for (double time : loopTimesMs) {
						sum += time;
					}
					DogLog.log("Robot/AvgLoopTimeMs", sum / loopTimesMs.length);
				}
				loopIndex++;
			}
			lastLoopTimeMicros = nowMicros;
		}

		HubTracker.periodic();

		// Update Repulsor path planner state before CommandScheduler
		m_robotContainer.updateRepulsor();

		long schedulerStartMicros = RobotController.getFPGATime();
		CommandScheduler.getInstance().run();
		long schedulerEndMicros = RobotController.getFPGATime();

		if (DevMode.isEnabled()) {
			DogLog.log("Robot/SchedulerTimeMs", (schedulerEndMicros - schedulerStartMicros) / 1000.0);
		}

		// Elastic dashboard essentials (always published even at competition)
		DogLog.forceNt.log("Dash/MatchTime", DriverStation.getMatchTime());
		DogLog.forceNt.log("Dash/RobotRelative", m_robotContainer.robotRelative);
		DogLog.forceNt.log("Dash/HubStatusColor", HubTracker.getHubStatusColor().toHexString());
	}

	@Override
	public void disabledInit() {
		m_robotContainer.setMotorBrake(true);
		disabledTimer.reset();
		disabledTimer.start();
		HubTracker.reset();
	}

	@Override
	public void disabledPeriodic() {
		if (disabledTimer.hasElapsed(Constants.DrivebaseConstants.WHEEL_LOCK_TIME)) {
			m_robotContainer.setMotorBrake(false);
			disabledTimer.stop();
			disabledTimer.reset();
		}
	}

	@Override
	public void autonomousInit() {
		m_robotContainer.setMotorBrake(true);
		HubTracker.start();
	}

	@Override
	public void teleopInit() {
		CommandScheduler.getInstance().cancelAll();
	}

	@Override
	public void testInit() {
		CommandScheduler.getInstance().cancelAll();
	}

	@Override
	public void autonomousPeriodic() {
	}

	@Override
	public void teleopPeriodic() {
	}

	@Override
	public void testPeriodic() {
	}
}
