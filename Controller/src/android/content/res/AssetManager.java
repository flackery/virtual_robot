package android.content.res;

import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;
import java.io.InputStream;

/**
 * Stand-in for Android's AssetManager. On the robot, assets are files built into the app
 * (TeamCode/src/main/assets). Here they are read from the ASSETS_FOLDER folder, which
 * sync_raybotics.sh fills from the team repo.
 */
public class AssetManager {
    public static final File ASSETS_FOLDER = new File("TeamCode/assets");

    public InputStream open(String fileName) throws IOException {
        File file = new File(ASSETS_FOLDER, fileName);
        if (!file.isFile()) {
            throw new IOException("Asset not found: " + file.getAbsolutePath());
        }
        return new FileInputStream(file);
    }
}
