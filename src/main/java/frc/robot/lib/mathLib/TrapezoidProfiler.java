package frc.robot.lib.mathLib;

public class TrapezoidProfiler implements Profiler {
  private double maxVelocity;
  private double maxAcceleration;

  private double goalVelocity = 0.0;
  private double goalPosition = 0.0;

  public TrapezoidProfiler(double maxVelocity, double maxAcceleration) {
    this.maxVelocity = maxVelocity;
    this.maxAcceleration = maxAcceleration;
  }

  @Override
  public void setGoal(double goalPosition, double goalVelocity) {
    this.goalPosition = goalPosition;
    this.goalVelocity = goalVelocity;
  }

  public static double clamp(double val, double min, double max) {
    return Math.max(Math.min(val, max), min);
  }

  @Override
  public double calculate(double currentPosition, double currentVelocity, double deltaSeconds) {

    // get goal direction
    double goalDirection = Math.signum(goalPosition - currentPosition);

    double stoppingDistance = ((Math.pow(currentVelocity, 2) - Math.pow(goalVelocity, 2)) / (2 * maxAcceleration));
    boolean startDeceleration = stoppingDistance >= Math.abs(goalPosition - currentPosition);
    System.out.println("startDeceleration: " + startDeceleration + " currentVelocity: " + currentVelocity);

    double nextVelocity;
    if (startDeceleration) {
      // we need to decelerate
      nextVelocity = currentVelocity - maxAcceleration * deltaSeconds * goalDirection;
    } else {
      // we can accelerate
      nextVelocity = currentVelocity + maxAcceleration * deltaSeconds * goalDirection;
    }
    nextVelocity = clamp(nextVelocity, -maxVelocity, maxVelocity);
    return nextVelocity;
  }

  // maybe useful:
  // double accelerationTime = maxVelocity / maxAcceleration;
  // double accelerationDistance = 0.5 * maxAcceleration * Math.pow(accelerationTime, 2);
  // double totalDistance = Math.abs(goalPosition - currentPosition);
  // double cruiseDistance = totalDistance - 2 * accelerationDistance;
  // double cruiseTime = cruiseDistance / maxVelocity;
  // double totalTime = accelerationTime * 2+ cruiseTime;

}
