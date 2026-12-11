package org.firstinspires.ftc.robotcore.internal.system;

import java.io.File;

/**
 * Stand-in for the FTC SDK's AppUtil. On the robot, FIRST_FOLDER is /sdcard/FIRST.
 * Here it is a FIRST folder in the virtual_robot project (git-ignored), so you can try
 * "pushed to the robot" files by putting them in FIRST/autos/.
 */
public class AppUtil {
    public static final File FIRST_FOLDER = new File("FIRST");
}
