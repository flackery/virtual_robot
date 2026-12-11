package android.content;

import android.content.res.AssetManager;

public class Context {
    Resources none;
    private final AssetManager assets = new AssetManager();

    public AssetManager getAssets() {
        return assets;
    }

    public Resources getResources(){
        return none;
    }
    public String getPackageName(){
        return "virtual_robot";
    }
}
