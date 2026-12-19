package org.firstinspires.ftc.teamcode.TeleOpMode;

// =====================================================================
// VincentLightTest.java  -- finds the PWM number for each color on your
// goBILDA RGB Indicator Lights. It only touches the two lights.
//
// HOW TO USE
//   1. Plug the lights into servo ports and add TWO "Servo" devices to the
//      Robot Configuration named exactly:  aimLightL  and  aimLightR
//      (if both lights share one port with a Y-cable, name it aimLightL and
//       leave aimLightR unconfigured -- see USE_RIGHT_LIGHT below).
//   2. Run "Vincent Light Test". Open Panels (http://192.168.43.1:8001).
//   3. Change POSITION (0.0 to 1.0) or press D-pad up/down (nudges by NUDGE).
//   4. Watch the light. Write down the POSITION for each color you want
//      (off, and a color for "aligned").
//   5. Put those numbers into LIGHT_OFF / LIGHT_ALIGNED in VincentAutoAimTeleOp.
// =====================================================================

import com.bylazar.configurables.annotations.Configurable;   // Panels live-tuning tag
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;                // the light is driven like a servo

@Configurable
@TeleOp(name = "Vincent Light Test", group = "Tuning")
public class VincentLightTest extends LinearOpMode {

    // 0.0 .. 1.0 (this is a servo "position"; the light turns it into a color)
    public static double POSITION = 0.0;
    // How much one D-pad press changes POSITION.
    public static double NUDGE = 0.005;
    // Set false if you only have ONE light configured.
    public static boolean USE_RIGHT_LIGHT = true;

    @Override
    public void runOpMode() {
        Servo left = hardwareMap.get(Servo.class, "aimLightL");
        Servo right = USE_RIGHT_LIGHT ? hardwareMap.get(Servo.class, "aimLightR") : null;

        boolean prevUp = false, prevDown = false;   // so one press counts once

        telemetry.addLine("D-pad up/down nudges POSITION. Or edit POSITION in Panels.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
            if (up && !prevUp) POSITION += NUDGE;
            if (down && !prevDown) POSITION -= NUDGE;
            prevUp = up; prevDown = down;
            POSITION = Math.max(0.0, Math.min(1.0, POSITION));   // keep inside 0..1

            left.setPosition(POSITION);
            if (right != null) right.setPosition(POSITION);

            telemetry.addData("POSITION", "%.3f", POSITION);
            telemetry.update();
        }
    }
}
