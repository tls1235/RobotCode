package frc.robot;

import edu.wpi.first.math.MathUtil;
import org.junit.jupiter.api.Test;

class OutputTest {
  @Test
  void printWrap() {
    System.out.println(MathUtil.inputModulus(480, -90, 90));
  }
}
