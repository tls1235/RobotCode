package frc.robot;

import edu.wpi.first.math.MathUtil;
import org.junit.jupiter.api.Test;

class OutputTest {
  @Test
  void printWrap() {
    for (double f : calc_Angle_Distance_PosOrNeg_Turn(2.5)) {
      System.out.println(f);
    }
    System.out.println(MathUtil.inputModulus(855, -180, 180));
  }
  private double[] calc_Angle_Distance_PosOrNeg_Turn(double currentMotorRotations) {
    double leftX = 0.5, leftY = -0.5, rightX = 0.7;
    double currentAngle = currentMotorRotations * 360;
    double speed = Math.min(Math.hypot(leftX, leftY), 1.0);
    double direction = 1;
    double error = 0;

    if (speed > 0.05) {
      double target = Math.toDegrees(Math.atan2(leftX, leftY));
      error = MathUtil.inputModulus(target - currentAngle, -180, 180);
      if (Math.abs(error) > 90) {
        error -= 180 * Math.signum(error);
        direction = -1;
      }
    } else {
      speed = 0;
    }

    return new double[] { currentAngle + error, speed, direction, rightX };
  }
}
